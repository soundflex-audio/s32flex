//! Host integration tests for `s32-core` driving `soundflex_protocol::node::NodeCore`.

use s32_core::app::{Board, MuteState, S32App};
use s32_core::fpga::{
    BeaconCfg, FpgaPort, HwRxStream, HwTxStream, LinkStatus, Port, PortMode, RegFpga, RxMeta,
    SpiBus, TxDesc, HW_RX_STREAMS, HW_TX_STREAMS, METER_SLOTS, NO_CHANNEL,
};
use s32_core::gain::{self, GainCurve};
use s32_core::identity::DsproS32;
use s32_core::lag::{self, LagSupervisor};
use s32_core::phantom::PhantomRamp;
use s32_core::preamp::{self, PREAMP_PHANTOM};
use s32_core::regs::*;
use s32_core::sched::{self, Assign, RejectReason};
use s32_core::servo::{BeaconOutcome, ClockServo, ServoMode, STEPS_PER_PPM_Q16};
use s32_core::timebase::{TickClock, TICKS_PER_100MS};
use soundflex_protocol::control::{TxStreamCfg, ROUTED_RX_FLAGS};
use soundflex_protocol::eth::{encode_eth_frame, parse_eth_frame, Mac, ETH_HEADER_LEN};
use soundflex_protocol::header::{
    CommonHeader, DEV_PORT_BASE, HEADER_LEN, OP_CLOCK_GET_STATUS, OP_CLOCK_PROPERTY,
    OP_CLOCK_ANNOUNCE_MASTER, OP_DEV_CLAIM, OP_STREAM_ACTIVATE_CONFIG, OP_STREAM_SET_CONFIG, OP_SYNC_03,
    OP_SYNC_UNICAST, PROTO_VERSION, STATUS_OK, SVC_CLOCK, SVC_DEV, SVC_STREAM, SVC_SYNC,
    SVC_VER_CLOCK, SVC_VER_DEV, SVC_VER_STREAM, SVC_VER_SYNC,
};
use soundflex_protocol::tunnel::TUNNEL_FLAG_METER;

const OUR_MAC: Mac = Mac([0x02, 0x67, 0xAA, 0xBB, 0xCC, 0xDD]);
const CTRL_MAC: Mac = Mac([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
const SGS_MAC: Mac = Mac([0x00, 0x22, 0x33, 0x44, 0x55, 0x66]);
const HOST_MAC: Mac = Mac([0x00, 0x33, 0x44, 0x55, 0x66, 0x77]);

struct MockBoard {
    ms: u32,
    mute: MuteState,
    preamp_writes: u32,
    identify: bool,
    wd_feeds: u32,
}

impl MockBoard {
    fn new() -> Self {
        Self { ms: 0, mute: MuteState::MutedNoClock, preamp_writes: 0, identify: false, wd_feeds: 0 }
    }
}

impl Board for MockBoard {
    fn millis(&mut self) -> u32 { self.ms }
    fn preamp_write(&mut self, _bank: u8, _image: &[u8; preamp::IMAGE_BYTES]) { self.preamp_writes += 1; }
    fn set_mute(&mut self, state: MuteState) { self.mute = state; }
    fn set_identify(&mut self, on: bool) { self.identify = on; }
    fn feed_watchdog(&mut self) { self.wd_feeds += 1; }
}

struct MockFpga {
    tick: u64,
    st: u32,
    nco: u32,
    mac: [u8; 6],
    mode: PortMode,
    links: LinkStatus,
    beacon: BeaconCfg,
    shadow_token: u32,
    active_token: u32,
    swaps: u32,
    last_act_st: Option<u32>,
    tx_streams: [HwTxStream; HW_TX_STREAMS],
    rx_streams: [HwRxStream; HW_RX_STREAMS],
    gains: [(u32, u32); 32],
    meters: [u32; METER_SLOTS],
    rx_queue: Vec<(RxMeta, Vec<u8>)>,
    tx_sent: Vec<(TxDesc, Vec<u8>)>,
    st_loads: Vec<(u64, u32)>,
}

impl MockFpga {
    fn new() -> Self {
        Self {
            tick: 1_000_000,
            st: 100,
            nco: NCO_STEP_NOMINAL,
            mac: [0; 6],
            mode: PortMode::SingleA,
            links: LinkStatus { a_up: true, b_up: false },
            beacon: BeaconCfg::OFF,
            shadow_token: 0,
            active_token: 0,
            swaps: 0,
            last_act_st: None,
            tx_streams: [HwTxStream::DISABLED; HW_TX_STREAMS],
            rx_streams: [HwRxStream::DISABLED; HW_RX_STREAMS],
            gains: [(1 << 20, 0); 32],
            meters: [0; METER_SLOTS],
            rx_queue: Vec::new(),
            tx_sent: Vec::new(),
            st_loads: Vec::new(),
        }
    }

    fn push_rx(&mut self, port: Port, frame: Vec<u8>) {
        self.rx_queue.push((RxMeta { len: frame.len(), port, ts_tick: self.tick }, frame));
    }
}

impl FpgaPort for MockFpga {
    fn ticks(&mut self) -> u64 { self.tick }
    fn sample_time(&mut self) -> u32 { self.st }
    fn load_sample_time(&mut self, at_tick: u64, st: u32) {
        self.st = st;
        self.st_loads.push((at_tick, st));
    }
    fn rx_pop(&mut self, buf: &mut [u8]) -> Option<RxMeta> {
        if self.rx_queue.is_empty() { return None; }
        let (meta, data) = self.rx_queue.remove(0);
        let n = data.len().min(buf.len());
        buf[..n].copy_from_slice(&data[..n]);
        Some(RxMeta { len: n, ..meta })
    }
    fn tx_send(&mut self, frame: &[u8], desc: TxDesc) -> bool {
        self.tx_sent.push((desc, frame.to_vec()));
        true
    }
    fn set_beacon(&mut self, cfg: BeaconCfg) { self.beacon = cfg; }
    fn set_nco_step(&mut self, step: u32) { self.nco = step; }
    fn read_meters(&mut self, out: &mut [u32; METER_SLOTS]) { out.copy_from_slice(&self.meters); }
    fn rx_fill_error(&mut self) -> Option<i32> { None }
    fn link_status(&mut self) -> LinkStatus { self.links }
    fn set_port_mode(&mut self, mode: PortMode) { self.mode = mode; }
    fn set_mac(&mut self, mac: [u8; 6]) { self.mac = mac; }
    fn set_shadow_token(&mut self, token: u32) { self.shadow_token = token; }
    fn write_tx_stream(&mut self, idx: usize, s: &HwTxStream) { self.tx_streams[idx] = *s; }
    fn write_rx_stream(&mut self, idx: usize, s: &HwRxStream) { self.rx_streams[idx] = *s; }
    fn arm_stream_swap(&mut self, at_st: Option<u32>) {
        self.last_act_st = at_st;
        self.active_token = self.shadow_token;
        self.swaps += 1;
    }
    fn commit_gain(&mut self, ch: usize, target_q420: u32, delta_q420: u32) {
        self.gains[ch] = (target_q420, delta_q420);
    }
}

fn make_frame(src: Mac, dst: Mac, hdr: CommonHeader, body: &[u8]) -> Vec<u8> {
    let mut payload = vec![0u8; HEADER_LEN + body.len()];
    hdr.encode(&mut payload[..HEADER_LEN]).unwrap();
    payload[HEADER_LEN..].copy_from_slice(body);
    let mut eth = vec![0u8; 1536];
    let n = encode_eth_frame(src, dst, None, &payload, &mut eth).unwrap();
    eth.truncate(n);
    eth
}

fn ctrl_hdr(svc: u16, svc_ver: u16, opcode: u8, cookie: u32) -> CommonHeader {
    CommonHeader {
        proto_version: PROTO_VERSION,
        context_id: 1,
        service_version: svc_ver,
        src_port: svc,
        dst_port: DEV_PORT_BASE + svc,
        opcode,
        msg_class: 0x01,
        reserved: 0,
        cookie_a: cookie,
        cookie_b: 2,
    }
}

fn find_reply<'a>(fpga: &'a MockFpga, cookie: u32) -> &'a [u8] {
    for (_, frame) in &fpga.tx_sent {
        let Some(eth) = parse_eth_frame(frame) else { continue };
        let Some(h) = CommonHeader::decode(eth.payload) else { continue };
        if h.is_reply() && h.cookie_a == cookie {
            return &eth.payload[HEADER_LEN..];
        }
    }
    panic!("no reply for cookie {cookie}");
}

fn build_set_config_body(token: u32) -> Vec<u8> {
    let mut b = Vec::new();
    b.extend_from_slice(&1u32.to_le_bytes()); // version
    b.extend_from_slice(&token.to_le_bytes());
    b.extend_from_slice(&48_000u32.to_le_bytes());
    b.extend_from_slice(&OUR_MAC.0);
    b.extend_from_slice(&0u16.to_le_bytes()); // cm port
    b.extend_from_slice(&[0x22u8; 16]); // controller GUID
    b.extend_from_slice(&1u32.to_le_bytes()); // param_1
    b.extend_from_slice(&1u16.to_le_bytes()); // tx_count
    b.extend_from_slice(&2u16.to_le_bytes()); // rx_count

    // TX[0]: non-contiguous channels [3, 35] -> phys [3, NO_CHANNEL]
    b.extend_from_slice(&SGS_MAC.0);
    b.extend_from_slice(&0u16.to_le_bytes()); // index
    b.extend_from_slice(&7u16.to_le_bytes()); // dst_stream_id
    b.extend_from_slice(&4u16.to_le_bytes()); // flags
    b.extend_from_slice(&16u16.to_le_bytes()); // fpp
    b.extend_from_slice(&32u16.to_le_bytes()); // latency
    b.extend_from_slice(&0u16.to_le_bytes()); // reserved
    b.extend_from_slice(&2u16.to_le_bytes()); // n
    b.extend_from_slice(&3u16.to_le_bytes());
    b.extend_from_slice(&35u16.to_le_bytes());

    // RX[0]: DSP stream mapping SG4000 local_ch 0 (XLR 0), 32 (ADAT 16), 48 (Phones 24)
    b.extend_from_slice(&SGS_MAC.0);
    b.extend_from_slice(&5u16.to_le_bytes()); // stream_id
    b.extend_from_slice(&4u16.to_le_bytes()); // flags
    b.extend_from_slice(&16u16.to_le_bytes()); // fpp
    b.extend_from_slice(&48u16.to_le_bytes()); // latency_samples
    b.extend_from_slice(&3u16.to_le_bytes()); // n
    for (stream_ch, local_ch) in [(0x0F00u16, 0u16), (0x0F01, 32), (0x0F02, 48)] {
        b.extend_from_slice(&stream_ch.to_le_bytes());
        b.extend_from_slice(&local_ch.to_le_bytes());
    }

    // RX[1]: routed host stream (ROUTED_RX_FLAGS = 0x0380) must be filtered out of FPGA RX table
    b.extend_from_slice(&HOST_MAC.0);
    b.extend_from_slice(&9u16.to_le_bytes());
    b.extend_from_slice(&4u16.to_le_bytes());
    b.extend_from_slice(&32u16.to_le_bytes());
    b.extend_from_slice(&ROUTED_RX_FLAGS.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b
}

#[test]
fn app_stream_config_swap_meters_and_sync03_t3_patch() {
    let mut app = S32App::new_const();
    let mut fpga = MockFpga::new();
    let mut board = MockBoard::new();
    app.init(DsproS32::new(OUR_MAC), OUR_MAC, &mut fpga, &mut board);

    fpga.push_rx(Port::A, make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_DEV, SVC_VER_DEV, OP_DEV_CLAIM, 10), &[]));
    app.poll(&mut fpga, &mut board);
    assert_eq!(&find_reply(&fpga, 10)[..4], &STATUS_OK.to_le_bytes());

    // FPGA meter snapshot is triggered on prop_id=60 flags=4 before NodeCore dispatches
    fpga.meters[0] = 0x0040_0000;
    fpga.meters[40] = 0x0020_0000;
    let mut mbody = Vec::new();
    mbody.extend_from_slice(&60u32.to_le_bytes());
    mbody.extend_from_slice(&16u16.to_le_bytes());
    mbody.extend_from_slice(&TUNNEL_FLAG_METER.to_le_bytes());
    for v in [0u32, 40, 0, 28] { mbody.extend_from_slice(&v.to_le_bytes()); }
    fpga.push_rx(Port::A, make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_PROPERTY, 11), &mbody));
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.stats.meter_snapshots, 1);
    let mreply = find_reply(&fpga, 11);
    assert_eq!(u32::from_le_bytes(mreply[28..32].try_into().unwrap()), 0x0040_0000);
    assert_eq!(u32::from_le_bytes(mreply[188..192].try_into().unwrap()), 0x0020_0000);

    // clock.get_status routes through DsproS32::clock_status_ex -> 116-byte reply
    fpga.push_rx(Port::A, make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_GET_STATUS, 12), &[]));
    app.poll(&mut fpga, &mut board);
    assert_eq!(find_reply(&fpga, 12).len(), 116);

    // Promote to clock master so sync.unicast elicits sync.03 with hardware t3 SFD patch offset
    let mut cm_body = Vec::new();
    cm_body.extend_from_slice(&OUR_MAC.0);
    cm_body.extend_from_slice(&[1, 1]); // class, prio
    cm_body.extend_from_slice(&48_000u32.to_le_bytes());
    cm_body.extend_from_slice(&0u32.to_le_bytes()); // start_st
    fpga.push_rx(Port::A, make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 13), &cm_body));
    app.poll(&mut fpga, &mut board);
    assert_eq!(&find_reply(&fpga, 13)[..4], &STATUS_OK.to_le_bytes());
    assert!(app.node().is_clock_master());

    // Send stream.set_config + stream.activate_config and verify FPGA stream table, channel map, and shadow_token
    let cfg_token = 0x1357_2468;
    let cfg_body = build_set_config_body(cfg_token);
    fpga.push_rx(Port::A, make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 14), &cfg_body));
    app.poll(&mut fpga, &mut board);
    assert_eq!(&find_reply(&fpga, 14)[..4], &STATUS_OK.to_le_bytes());
    assert_eq!(fpga.shadow_token, cfg_token);
    assert!(fpga.tx_streams[0].enable);
    assert_eq!(fpga.tx_streams[0].dst_stream_id, 7);
    assert_eq!(fpga.tx_streams[0].fpp, 16);
    assert_eq!(&fpga.tx_streams[0].ch_map[..2], &[3, NO_CHANNEL]);
    assert!(fpga.rx_streams[0].enable);
    assert_eq!(fpga.rx_streams[0].stream_id, 5);
    assert_eq!(fpga.rx_streams[0].ch_map[0], 0);
    assert_eq!(fpga.rx_streams[0].ch_map[1], 16);
    assert_eq!(fpga.rx_streams[0].ch_map[2], 24);
    assert!(!fpga.rx_streams[1].enable, "ROUTED_RX_FLAGS stream must not be programmed into FPGA");

    let mut act_body = Vec::new();
    act_body.extend_from_slice(&cfg_token.to_le_bytes());
    act_body.extend_from_slice(&0u32.to_le_bytes());
    fpga.push_rx(Port::A, make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 15), &act_body));
    app.poll(&mut fpga, &mut board);
    assert_eq!(&find_reply(&fpga, 15)[..4], &STATUS_OK.to_le_bytes());
    assert!(fpga.last_act_st.is_some());
    assert_eq!(fpga.active_token, cfg_token);

    // Master answers sync.unicast with sync.03 requesting FPGA SFD sample_time patch at byte offset 14 + 22 + 20 = 56
    let sync_hdr = CommonHeader {
        proto_version: PROTO_VERSION,
        context_id: 3,
        service_version: SVC_VER_SYNC,
        src_port: SVC_SYNC,
        dst_port: SVC_SYNC,
        opcode: OP_SYNC_UNICAST,
        msg_class: 0x09,
        reserved: 0,
        cookie_a: 0,
        cookie_b: 0,
    };
    let mut sync_body = [0u8; 20];
    sync_body[0..4].copy_from_slice(&0x1122_3344u32.to_le_bytes());
    fpga.tx_sent.clear();
    fpga.push_rx(Port::A, make_frame(SGS_MAC, OUR_MAC, sync_hdr, &sync_body));
    app.poll(&mut fpga, &mut board);
    let sync03 = fpga.tx_sent.iter().find(|(_, f)| {
        parse_eth_frame(f)
            .and_then(|e| CommonHeader::decode(e.payload))
            .is_some_and(|h| h.src_port == SVC_SYNC && h.opcode == OP_SYNC_03)
    });
    let (desc, _) = sync03.expect("sync.03 reply emitted");
    assert_eq!(desc.patch_st_at, Some((ETH_HEADER_LEN + HEADER_LEN + 20) as u16));

    // Backwards tick jump (e.g. FPGA reload) must re-anchor cleanly without spinning in the 100 ms loop.
    fpga.tick = 1u64 << 32;
    app.poll(&mut fpga, &mut board);
    fpga.tick = 42;
    app.poll(&mut fpga, &mut board);
}

#[test]
fn q420_gain_table_and_48v_ramp() {
    for curve in [GainCurve::LiveSafe, GainCurve::LowNoise] {
        for g in gain::GAIN_MIN_DB..=gain::GAIN_MAX_DB {
            let p = gain::resolve(curve, g, 0);
            let total_half = gain::ANALOG_BASE_HALF_DB + gain::ANALOG_STEP_HALF_DB * i16::from(p.step) + i16::from(p.trim_half_db);
            assert_eq!(total_half, 2 * i16::from(g));
            assert!(p.q420 > 0 && p.q420 <= 0x00FF_FFFF);
        }
    }
    let delta = gain::ramp_delta(gain::UNITY_Q420, 1_398_299);
    assert_eq!(delta, 3_643);
    assert_eq!(gain::ramp_delta_samples(gain::UNITY_Q420, 1_398_299, gain::ANALOG_CANCEL_RAMP_SAMPLES), 87_431);

    let mut ramp = PhantomRamp::new(100, 1);
    for ch in 0..32 { ramp.request(ch, true); }
    let mut opened = 0;
    for step in 0..40 {
        if ramp.poll(step * 100).is_some() { opened += 1; }
    }
    assert_eq!(opened, 32);
    assert_eq!(ramp.applied(), u32::MAX);
    ramp.request(0, false);
    assert_eq!(ramp.poll(4000), Some(u32::MAX ^ 1));
}

#[test]
fn stateless_scheduler_and_lag_supervisor() {
    let make_tx = |id: u16, ch: u16, fpp: u16| TxStreamCfg {
        dst_mac: CTRL_MAC,
        dst_stream_id: id,
        fpp,
        channel_count: ch,
        ..TxStreamCfg::EMPTY
    };
    let streams = [make_tx(1, 32, 8), make_tx(2, 32, 8), make_tx(3, 0, 8)];
    let p = sched::plan(&streams, 48_000, PortMode::Dual);
    assert_eq!(p.rejected(), 0);
    assert!(matches!(p.assign[2], Assign::Port { port: Port::A, .. }));
    assert!(matches!(p.assign[0], Assign::Port { port: Port::A, .. }));
    assert!(matches!(p.assign[1], Assign::Port { port: Port::B, .. }));

    let p_single = sched::plan(&streams, 48_000, PortMode::SingleA);
    assert_eq!(p_single.rejected(), 1);
    assert_eq!(p_single.assign[1], Assign::Rejected(RejectReason::OverBudget));

    let mut sup = LagSupervisor::new();
    let mut probe_nonce = None;
    let mode = sup.poll(0, LinkStatus { a_up: true, b_up: true }, &mut |n| probe_nonce = Some(n));
    assert_eq!(mode, PortMode::ProbeA);
    let mut pkt = [0u8; 60];
    lag::encode_probe(OUR_MAC.0, probe_nonce.unwrap(), &mut pkt).unwrap();
    assert!(sup.on_probe(10, OUR_MAC.0, Port::B, &pkt));
    assert_eq!(sup.mode(), PortMode::SingleA);
}

#[test]
fn servo_single_rejam_and_internal_slew() {
    let mut s = ClockServo::new();
    s.enter_soe();
    assert_eq!(s.on_master_beacon(1_000_000, 1000), BeaconOutcome::Referenced);
    // A large master jump triggers Rejam and resets the reference in one step.
    assert_eq!(s.on_master_beacon(5_915_200, 999_999), BeaconOutcome::Rejam);
    assert_eq!(s.on_master_beacon(10_830_400, 1_004_799), BeaconOutcome::Accumulated);

    // Feed +100 ppm faster master over 5 beacons to pull servo away from nominal step.
    let mut tk = 10_830_400u64;
    let mut st = 1_004_799u32;
    let mut pulled = false;
    for _ in 0..5 {
        tk += 4_915_200 - 492;
        st = st.wrapping_add(4800);
        if let BeaconOutcome::Step(step) = s.on_master_beacon(tk, st) {
            assert_ne!(step, NCO_STEP_NOMINAL);
            pulled = true;
        }
    }
    assert!(pulled);
    let offset_before = s.offset_q16();
    assert_ne!(offset_before, 0);

    // Promote to Internal: holds current offset, then slews back to nominal at <= 0.5 ppm/s (0.05 ppm per 100 ms).
    s.enter_internal();
    assert_eq!(s.mode(), ServoMode::Internal);
    assert_eq!(s.offset_q16(), offset_before);
    let max_delta_per_100ms = STEPS_PER_PPM_Q16 / 20 + 1;
    let mut prev_q16 = s.offset_q16();
    for _ in 0..4000 {
        let _ = s.on_100ms();
        let cur = s.offset_q16();
        assert!((cur - prev_q16).abs() <= max_delta_per_100ms);
        assert!(cur.abs() <= prev_q16.abs());
        prev_q16 = cur;
        if cur == 0 {
            break;
        }
    }
    assert_eq!(s.offset_q16(), 0);
    assert_eq!(s.step(), NCO_STEP_NOMINAL);
}

#[test]
fn timebase_advance_wrap_and_past_sfd_us_at() {
    let mut clk = TickClock::new();
    clk.reset(0);
    // 49,152,000 ticks at 49.152 MHz is exactly 1,000,000 us with zero cumulative drift across 10 steps.
    let mut tk = 0u64;
    for i in 1..=10u64 {
        tk += TICKS_PER_100MS;
        assert_eq!(clk.advance(tk), i * 100_000);
    }

    // Advance across u32::MAX boundary cleanly (u64 counter continuity).
    let base = (u32::MAX as u64) - 2_000_000;
    clk.reset(base);
    let u0 = clk.advance(base);
    let u1 = clk.advance(base + TICKS_PER_100MS);
    assert_eq!(u1 - u0, 100_000);

    // Past SFD timestamp (1 ms earlier = 49,152 ticks earlier) resolves exactly without moving anchor.
    let sfd_past = base + TICKS_PER_100MS - 49_152;
    assert_eq!(clk.us_at(sfd_past), u1 - 1_000);
    assert_eq!(clk.advance(base + TICKS_PER_100MS), u1);

    // Multi-2^32 jumps fold in O(1) and stay exact against 128-bit floor(ticks * 125 / 6144).
    clk.reset(0);
    for mult in [1u64, 2, 3, 100] {
        let target = (mult << 32) + 123_456;
        let expected = ((u128::from(target) * 125) / 6144) as u64;
        assert_eq!(clk.advance(target), expected);
    }
}

#[test]
fn reg_fpga_register_serialization_mdio_and_preamp_bitmap() {
    struct RecBus {
        writes: Vec<(u16, Vec<u32>)>,
        mdio_shift_reg: u16,
        mdio_clocks: u32,
        last_mdc: bool,
    }
    impl SpiBus for RecBus {
        fn read32(&mut self, addr: u16) -> u32 {
            match addr {
                REG_ID => REG_ID_MAGIC,
                REG_CTRL => CTRL_STAT_CS2000_DONE | CTRL_STAT_PLL_LOCK,
                REG_PHY_MDIO => {
                    // Clause 22 read: 32 preamble + 14 cmd + 2 turnaround = 48 clocks before 16 data bits
                    let bit = if self.mdio_clocks >= 48 && self.mdio_clocks < 64 {
                        (self.mdio_shift_reg >> (63 - self.mdio_clocks)) & 1
                    } else {
                        1
                    };
                    u32::from(bit) << 4
                }
                _ => 0,
            }
        }
        fn write32(&mut self, addr: u16, val: u32) {
            if addr == REG_PHY_MDIO {
                let mdc = (val & 1) != 0;
                if mdc && !self.last_mdc {
                    self.mdio_clocks += 1;
                }
                self.last_mdc = mdc;
            }
            self.writes.push((addr, vec![val]));
        }
        fn read_words(&mut self, _a: u16, out: &mut [u32]) { out.fill(0); }
        fn write_words(&mut self, addr: u16, data: &[u32]) { self.writes.push((addr, data.to_vec())); }
        fn read_bytes(&mut self, _a: u16, out: &mut [u8]) { out.fill(0); }
        fn write_bytes(&mut self, _a: u16, _data: &[u8]) {}
    }

    let mut fpga = RegFpga::new(RecBus {
        writes: Vec::new(),
        mdio_shift_reg: 0x782D,
        mdio_clocks: 0,
        last_mdc: false,
    });
    assert!(fpga.probe());
    assert!(fpga.cs2000_ready());
    assert_eq!(fpga.mdio_read(0, 1), 0x782D);

    // Verify stream table bit packing (enable, port=B, fpp=16 -> code 1, ch_count=6, packed ch_map)
    let mut tx = HwTxStream::DISABLED;
    tx.enable = true;
    tx.port = Port::B;
    tx.dst_mac = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF];
    tx.dst_stream_id = 0x1234;
    tx.fpp = 16;
    tx.ch_count = 6;
    tx.ch_map[0] = 3;
    tx.ch_map[5] = 17;
    fpga.write_tx_stream(2, &tx);
    let (_, tx_words) = fpga.bus.writes.iter().rev().find(|(a, _)| *a == REG_TX_TABLE_BASE + 32).unwrap();
    assert_eq!(tx_words[0], 1 | (1 << 1) | (1 << 2) | (6 << 4));
    assert_eq!(tx_words[1], 0xAABB_CCDD);
    assert_eq!(tx_words[2], 0xEEFF_1234);
    assert_eq!(tx_words[4] & 0xFF, 3);
    assert_eq!((tx_words[5] >> 8) & 0xFF, 17);

    let mut rx = HwRxStream::DISABLED;
    rx.enable = true;
    rx.src_mac = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
    rx.stream_id = 0x0009;
    rx.fpp = 32;
    rx.latency = 64;
    rx.ch_count = 4;
    rx.ch_map[1] = 24;
    fpga.write_rx_stream(1, &rx);
    let (_, rx_words) = fpga.bus.writes.iter().rev().find(|(a, _)| *a == REG_RX_TABLE_BASE + 16).unwrap();
    assert_eq!(rx_words[0], 1 | (2 << 2) | (4 << 4) | (64 << 10));
    assert_eq!((rx_words[4] >> 8) & 0xFF, 24);

    // Driver D2D streams can request latency > 128; clamp to 112 - fpp/2 so 128-sample ring stays centered.
    rx.latency = 160;
    fpga.write_rx_stream(1, &rx);
    let (_, rx_clamped) = fpga.bus.writes.iter().rev().find(|(a, _)| *a == REG_RX_TABLE_BASE + 16).unwrap();
    assert_eq!((rx_clamped[0] >> 10) & 0x7F, 96);

    fpga.set_shadow_token(0xDEAD_BEEF);
    fpga.arm_stream_swap(Some(0x1234));
    assert!(fpga.bus.writes.iter().any(|(a, d)| *a == REG_SHADOW_TOKEN && d == &[0xDEAD_BEEF]));
    assert!(fpga.bus.writes.iter().any(|(a, d)| *a == REG_ACT_ST && d == &[0x1234, 1]));

    fpga.set_beacon(BeaconCfg { enable: true, vlan: false, port: Port::B, transition_state: 0, transition_value: 0 });
    let last_ctrl = fpga.bus.writes.iter().rev().find(|(a, _)| *a == REG_CTRL).unwrap().1[0];
    assert_ne!(last_ctrl & CTRL_BEACON_EN, 0);
    assert_ne!(last_ctrl & CTRL_BEACON_PORT_B, 0);

    // Preamp bitmap encoding: channel 0 maps to row 15; PREAMP_MAP[15][8] = 0x01 -> byte 1, bit 0.
    let img_off = preamp::build_image(&[0; 16]);
    let mut settings = [0u8; 16];
    settings[0] = 10 | PREAMP_PHANTOM;
    let img_on = preamp::build_image(&settings);
    assert_ne!(img_on, img_off);
    assert_eq!(img_off[1] & 1, 0);
    assert_ne!(img_on[1] & 1, 0);
}

#[test]
fn multi_io_clock_hw_anchor_tx_gate_and_bcorr() {
    use soundflex_protocol::clock::{
        decode_sync_03_body, encode_sync_03_payload, encode_sync_beacon_payload,
    };
    use soundflex_protocol::control::SyncBeacon;
    use soundflex_protocol::eth::encode_eth_frame;

    let mut app = S32App::new_const();
    let mut fpga = MockFpga::new();
    let mut board = MockBoard::new();
    app.init(DsproS32::new(OUR_MAC), OUR_MAC, &mut fpga, &mut board);

    // 1. Unlocked slave gates SoundGrid TX streams.
    let mut cm_body = Vec::new();
    cm_body.extend_from_slice(&SGS_MAC.0);
    cm_body.extend_from_slice(&[1, 3]);
    cm_body.extend_from_slice(&48_000u32.to_le_bytes());
    cm_body.extend_from_slice(&0u32.to_le_bytes());
    fpga.push_rx(
        Port::A,
        make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 20), &cm_body),
    );
    app.poll(&mut fpga, &mut board);
    assert!(!app.node().is_clock_master());
    assert!(!app.node().is_clock_locked());

    let tok = 0x55AA_1234u32;
    let cfg_body = build_set_config_body(tok);
    fpga.push_rx(
        Port::A,
        make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 21), &cfg_body),
    );
    app.poll(&mut fpga, &mut board);
    assert!(
        !fpga.tx_streams[0].enable,
        "Slave SoundGrid TX streams must be gated off while unlocked"
    );

    // 2. Beacon phase jam re-anchors ClockEngine to the master's sample_time.
    let master_beacon_st: u32 = 2_581_990_000;
    let mut bbuf = [0u8; 96];
    let blen = encode_sync_beacon_payload(
        &SyncBeacon {
            sample_time: master_beacon_st,
            sample_rate: 48_000,
            config_token: tok,
            ..SyncBeacon::default()
        },
        &mut bbuf,
    )
    .unwrap();
    let mut eth_b = vec![0u8; 256];
    let elen = encode_eth_frame(SGS_MAC, Mac::BROADCAST, None, &bbuf[..blen], &mut eth_b).unwrap();
    eth_b.truncate(elen);
    fpga.push_rx(Port::A, eth_b);
    app.poll(&mut fpga, &mut board);
    assert_eq!(fpga.st, master_beacon_st);

    fpga.tx_sent.clear();
    fpga.push_rx(
        Port::A,
        make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_GET_STATUS, 22), &[]),
    );
    app.poll(&mut fpga, &mut board);
    let st_rep = find_reply(&fpga, 22);
    let reported_st = u32::from_le_bytes(st_rep[36..40].try_into().unwrap());
    assert!(
        (reported_st.wrapping_sub(master_beacon_st) as i32).abs() <= 4,
        "reported_st={reported_st} diverged from jammed master_beacon_st={master_beacon_st}"
    );

    // 3. 10-round sync.unicast/sync.03 with a +12 sample master beacon lag: recovers offset,
    //    enables TX on lock, and keeps the next master beacon phase-aligned with zero extra jam.
    let beacon_lag: i32 = 12;
    let base_tick = fpga.tick;
    for round in 1..=10u64 {
        fpga.tick = base_tick + round * TICKS_PER_100MS;
        fpga.st = master_beacon_st.wrapping_add((round * 4800) as u32);
        fpga.tx_sent.clear();
        app.poll(&mut fpga, &mut board);

        let uni = fpga.tx_sent.iter().find_map(|(_, f)| {
            let e = parse_eth_frame(f)?;
            let h = CommonHeader::decode(e.payload)?;
            (h.src_port == SVC_SYNC && h.opcode == OP_SYNC_UNICAST)
                .then(|| u32::from_le_bytes(e.payload[HEADER_LEN..HEADER_LEN + 4].try_into().unwrap()))
        });
        let t1 = uni.expect("slave emits sync.unicast");
        assert!(
            (t1.wrapping_sub(fpga.st) as i32).abs() <= 2,
            "sync.unicast t1={t1} must track jammed hardware st={}",
            fpga.st
        );

        // Simulated link: 2-sample one-way delay + 1-sample master turnaround (d14=5, d23=1 => rtt=4).
        let t2 = t1.wrapping_add((beacon_lag + 2) as u32);
        let t3 = t2.wrapping_add(1);
        let mut s03 = [0u8; 96];
        let slen = encode_sync_03_payload(t1, t2, t3, &mut s03).unwrap();
        let mut eth_s03 = vec![0u8; 256];
        let elen = encode_eth_frame(SGS_MAC, OUR_MAC, None, &s03[..slen], &mut eth_s03).unwrap();
        eth_s03.truncate(elen);
        fpga.tick += 5 * 1024;
        fpga.st = fpga.st.wrapping_add(5);
        fpga.push_rx(Port::A, eth_s03);
        app.poll(&mut fpga, &mut board);
    }

    assert!(app.node().is_clock_locked());
    assert_eq!(
        app.beacon_corr_samples(),
        beacon_lag,
        "RTT calibration must recover +12 sample beacon lag"
    );
    assert!(
        fpga.tx_streams[0].enable,
        "Slave SoundGrid TX stream must enable once clock locks"
    );

    let jams_after_lock = app.stats.phase_jams;
    fpga.tick = base_tick + 11 * TICKS_PER_100MS;
    let blen = encode_sync_beacon_payload(
        &SyncBeacon {
            sample_time: master_beacon_st.wrapping_add(11 * 4800),
            sample_rate: 48_000,
            config_token: tok,
            ..SyncBeacon::default()
        },
        &mut bbuf,
    )
    .unwrap();
    let mut eth_b2 = vec![0u8; 256];
    let elen = encode_eth_frame(SGS_MAC, Mac::BROADCAST, None, &bbuf[..blen], &mut eth_b2).unwrap();
    eth_b2.truncate(elen);
    fpga.push_rx(Port::A, eth_b2);
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.stats.phase_jams, jams_after_lock);
    assert_eq!(app.servo.last_error_ticks(), 0);

    // 4. Master promotion clears bcorr; sync.03 anchors t2 to live fpga.st and echoes cookies.
    let mut self_cm = Vec::new();
    self_cm.extend_from_slice(&OUR_MAC.0);
    self_cm.extend_from_slice(&[1, 2]);
    self_cm.extend_from_slice(&48_000u32.to_le_bytes());
    self_cm.extend_from_slice(&1u32.to_le_bytes());
    fpga.st = 0x4455_6600;
    fpga.push_rx(
        Port::A,
        make_frame(CTRL_MAC, OUR_MAC, ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 23), &self_cm),
    );
    app.poll(&mut fpga, &mut board);
    assert!(app.node().is_clock_master());
    assert_eq!(app.beacon_corr_samples(), 0);

    fpga.st = 0x4455_9900;
    let sync_hdr = CommonHeader {
        proto_version: PROTO_VERSION,
        context_id: 3,
        service_version: SVC_VER_SYNC,
        src_port: SVC_SYNC,
        dst_port: SVC_SYNC,
        opcode: OP_SYNC_UNICAST,
        msg_class: 0x09,
        reserved: 0,
        cookie_a: 0xDEAD_BEEF,
        cookie_b: 0x1357_9BDF,
    };
    let mut s_body = [0u8; 20];
    s_body[0..4].copy_from_slice(&0x0001_0000u32.to_le_bytes());
    fpga.tx_sent.clear();
    fpga.push_rx(Port::A, make_frame(SGS_MAC, OUR_MAC, sync_hdr, &s_body));
    app.poll(&mut fpga, &mut board);
    let (_, raw_s03) = fpga
        .tx_sent
        .iter()
        .find(|(_, f)| {
            parse_eth_frame(f)
                .and_then(|e| CommonHeader::decode(e.payload))
                .is_some_and(|h| h.src_port == SVC_SYNC && h.opcode == OP_SYNC_03)
        })
        .expect("sync.03 reply emitted");
    let eth = parse_eth_frame(raw_s03).unwrap();
    let rhdr = CommonHeader::decode(eth.payload).unwrap();
    assert_eq!(rhdr.cookie_a, 0xDEAD_BEEF);
    assert_eq!(rhdr.cookie_b, 0x1357_9BDF);
    let rbody = decode_sync_03_body(&eth.payload[HEADER_LEN..]).unwrap();
    assert_eq!(rbody.t2, 0x4455_9900);
}

#[test]
fn routed_entries_do_not_consume_fpga_slots_or_block_new_tokens() {
    let mut app = S32App::new_const();
    let mut fpga = MockFpga::new();
    let mut board = MockBoard::new();
    app.init(DsproS32::new(OUR_MAC), OUR_MAC, &mut fpga, &mut board);

    for count in [12u16, 13, 32, 33] {
        let token = 1000 + u32::from(count);
        let mut body = build_set_config_body(token);
        // Retain one physical stream. Duplicate the final one-channel routed entry.
        let routed = body.split_off(body.len() - 20);
        body[42..44].copy_from_slice(&count.to_le_bytes());
        for id in 1..count {
            let mut entry = routed.clone();
            entry[6..8].copy_from_slice(&(100 + id).to_le_bytes());
            entry[18..20].copy_from_slice(&id.to_le_bytes());
            body.extend_from_slice(&entry);
        }
        let header = ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, token);
        fpga.push_rx(Port::A, make_frame(CTRL_MAC, OUR_MAC, header, &body));
        app.poll(&mut fpga, &mut board);

        let cfg = app.node().active_config().unwrap();
        let accepted = count.min(32);
        assert_eq!(cfg.token(), 1000 + u32::from(accepted));
        assert_eq!(cfg.rx_streams().len(), usize::from(accepted));
        assert_eq!(cfg.hw_listed_rx_count(), 1);
        assert_eq!(fpga.shadow_token, cfg.token());
        assert_eq!(fpga.rx_streams.iter().filter(|s| s.enable).count(), 1);
        if count <= 32 {
            let reply = find_reply(&fpga, token);
            assert_eq!(&reply[8..12], &token.to_le_bytes());
        }
    }
}
