//! Regression tests for immediate Beacon transition/value synchronization on `ACTIVATE`.

use s32_core::app::{Board, MuteState, S32App};
use s32_core::config::PrimaryProto;
use s32_core::fpga::{
    BeaconCfg, FpgaPort, HwRxStream, HwTxStream, LinkStatus, Port, PortMode, RxMeta, TxDesc,
    HW_RX_STREAMS, HW_TX_STREAMS, METER_SLOTS,
};
use s32_core::identity::DsproS32;
use s32_core::preamp;
use s32_core::regs::*;
use soundflex_protocol::eth::{encode_eth_frame, parse_eth_frame, Mac};
use soundflex_protocol::header::{
    CommonHeader, DEV_PORT_BASE, HEADER_LEN, OP_CLOCK_ANNOUNCE_MASTER, OP_CLOCK_SET_MASTER,
    OP_DEV_CLAIM, OP_STREAM_ACTIVATE_CONFIG, OP_STREAM_SET_CONFIG, PROTO_VERSION, SVC_CLOCK,
    SVC_DEV, SVC_STREAM, SVC_VER_CLOCK, SVC_VER_DEV, SVC_VER_STREAM,
};

const MAC_M: Mac = Mac([0x02, 0x53, 0x11, 0x22, 0x33, 0x44]);
const CTRL_MAC: Mac = Mac([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
const SGS_MAC: Mac = Mac([0x00, 0x22, 0x33, 0x44, 0x55, 0x66]);
const OTHER_MAC: Mac = Mac([0x02, 0x53, 0x99, 0x88, 0x77, 0x66]);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Op {
    SetBeacon(BeaconCfg),
    ArmSwap { shadow_token: u32, at_st: u32 },
}

struct MockBoard {
    ms: u32,
}

impl MockBoard {
    fn new() -> Self {
        Self { ms: 0 }
    }
}

impl Board for MockBoard {
    fn millis(&mut self) -> u32 {
        self.ms
    }
    fn preamp_write(&mut self, _bank: u8, _image: &[u8; preamp::IMAGE_BYTES]) {}
    fn set_mute(&mut self, _state: MuteState) {}
    fn set_identify(&mut self, _on: bool) {}
    fn feed_watchdog(&mut self) {}
}

struct FakeFpga {
    tri: bool,
    tick: u64,
    st: u32,
    mac: [u8; 6],
    links: LinkStatus,
    smart_stat: u32,
    smart_bcast: u32,
    active_bank: usize,
    tx_banks: [[HwTxStream; HW_TX_STREAMS]; 2],
    rx_banks: [[HwRxStream; HW_RX_STREAMS]; 2],
    shadow_token: u32,
    active_token: u32,
    armed_at_st: Option<u32>,
    swap_count: u32,
    beacon_cfg: BeaconCfg,
    ops: Vec<Op>,
    rx_queue: Vec<(RxMeta, Vec<u8>)>,
    tx_sent: Vec<Vec<u8>>,
}

impl FakeFpga {
    fn new(tri: bool, start_st: u32) -> Self {
        Self {
            tri,
            tick: 49_152_000,
            st: start_st,
            mac: [0; 6],
            links: LinkStatus { a_up: true, b_up: false },
            smart_stat: SMART_PLL_LOCKED,
            smart_bcast: BCAST_BRIDGE_IDLE | BCAST_ETH_SEEN_A,
            active_bank: 0,
            tx_banks: [[HwTxStream::DISABLED; HW_TX_STREAMS]; 2],
            rx_banks: [[HwRxStream::DISABLED; HW_RX_STREAMS]; 2],
            shadow_token: 0,
            active_token: 0,
            armed_at_st: None,
            swap_count: 0,
            beacon_cfg: BeaconCfg::OFF,
            ops: Vec::new(),
            rx_queue: Vec::new(),
            tx_sent: Vec::new(),
        }
    }

    fn advance_ms(&mut self, ms: u32, auto_commit: bool) {
        self.tick = self.tick.wrapping_add(u64::from(ms) * 49_152);
        self.st = self.st.wrapping_add(ms * 48);
        if auto_commit {
            if let Some(at) = self.armed_at_st {
                if self.st.wrapping_sub(at) < 0x8000_0000 {
                    self.commit_swap();
                }
            }
        }
    }

    fn advance_samples(&mut self, samples: u32, auto_commit: bool) {
        self.tick = self.tick.wrapping_add(u64::from(samples) * 1024);
        self.st = self.st.wrapping_add(samples);
        if auto_commit {
            if let Some(at) = self.armed_at_st {
                if self.st.wrapping_sub(at) < 0x8000_0000 {
                    self.commit_swap();
                }
            }
        }
    }

    fn commit_swap(&mut self) {
        if self.armed_at_st.take().is_some() {
            self.active_bank = 1 - self.active_bank;
            self.active_token = self.shadow_token;
            self.swap_count += 1;
        }
    }

    fn push_rx(&mut self, port: Port, frame: Vec<u8>) {
        self.rx_queue
            .push((RxMeta { len: frame.len(), port, ts_tick: self.tick }, frame));
    }
}

impl FpgaPort for FakeFpga {
    fn cap_id(&mut self) -> u32 {
        if self.tri { REG_CAP_TRI_V1 } else { 0 }
    }
    fn ticks(&mut self) -> u64 {
        self.tick
    }
    fn sample_time(&mut self) -> u32 {
        self.st
    }
    fn load_sample_time(&mut self, _at_tick: u64, st: u32) {
        self.st = st;
    }
    fn rx_pop(&mut self, buf: &mut [u8]) -> Option<RxMeta> {
        if self.rx_queue.is_empty() {
            return None;
        }
        let (meta, frame) = self.rx_queue.remove(0);
        let n = frame.len().min(buf.len());
        buf[..n].copy_from_slice(&frame[..n]);
        Some(RxMeta { len: n, ..meta })
    }
    fn tx_send(&mut self, frame: &[u8], _desc: TxDesc) -> bool {
        self.tx_sent.push(frame.to_vec());
        true
    }
    fn set_beacon(&mut self, cfg: BeaconCfg) {
        self.beacon_cfg = cfg;
        self.ops.push(Op::SetBeacon(cfg));
    }
    fn set_nco_step(&mut self, _step: u32) {}
    fn read_meters(&mut self, out: &mut [u32; METER_SLOTS]) {
        out.fill(0);
    }
    fn rx_fill_error(&mut self) -> Option<i32> {
        None
    }
    fn link_status(&mut self) -> LinkStatus {
        self.links
    }
    fn set_port_mode(&mut self, _mode: PortMode) {}
    fn set_mac(&mut self, mac: [u8; 6]) {
        self.mac = mac;
    }
    fn set_shadow_token(&mut self, token: u32) {
        self.shadow_token = token;
    }
    fn write_tx_stream(&mut self, idx: usize, s: &HwTxStream) {
        self.tx_banks[1 - self.active_bank][idx] = *s;
    }
    fn write_rx_stream(&mut self, idx: usize, s: &HwRxStream) {
        self.rx_banks[1 - self.active_bank][idx] = *s;
    }
    fn arm_stream_swap(&mut self, at_st: Option<u32>) {
        self.arm_stream_swap_ex(at_st, false);
    }
    fn arm_stream_swap_ex(&mut self, at_st: Option<u32>, _apply_aes67: bool) {
        match at_st {
            Some(st) => {
                self.armed_at_st = Some(st);
                self.ops.push(Op::ArmSwap {
                    shadow_token: self.shadow_token,
                    at_st: st,
                });
            }
            None => {
                self.active_bank = 1 - self.active_bank;
                self.active_token = self.shadow_token;
                self.swap_count += 1;
            }
        }
    }
    fn read_act_ctrl(&mut self) -> u32 {
        if self.armed_at_st.is_some() { ACT_CTRL_ARM } else { 0 }
    }
    fn read_active_token(&mut self) -> u32 {
        self.active_token
    }
    fn commit_gain(&mut self, _ch: usize, _target_q420: u32, _delta_q420: u32) {}
    fn read_smart_stat(&mut self) -> u32 {
        self.smart_stat
    }
    fn read_smart_bcast(&mut self) -> u32 {
        self.smart_bcast
    }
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

fn make_sg_frame(src: Mac, dst: Mac, hdr: CommonHeader, body: &[u8]) -> Vec<u8> {
    let mut payload = vec![0u8; HEADER_LEN + body.len()];
    hdr.encode(&mut payload[..HEADER_LEN]).unwrap();
    payload[HEADER_LEN..].copy_from_slice(body);
    let mut eth = vec![0u8; 1536];
    let n = encode_eth_frame(src, dst, None, &payload, &mut eth).unwrap();
    eth.truncate(n);
    eth
}

fn build_clock_cmd(mac: Mac, sample_rate: u32) -> Vec<u8> {
    let mut b = Vec::with_capacity(16);
    b.extend_from_slice(&mac.0);
    b.extend_from_slice(&[1, 2]);
    b.extend_from_slice(&sample_rate.to_le_bytes());
    b.extend_from_slice(&0u32.to_le_bytes());
    b
}

fn build_one_stream_config(token: u32) -> Vec<u8> {
    let mut b = Vec::new();
    b.extend_from_slice(&1u32.to_le_bytes());
    b.extend_from_slice(&token.to_le_bytes());
    b.extend_from_slice(&48_000u32.to_le_bytes());
    b.extend_from_slice(&MAC_M.0);
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&[0x33u8; 16]);
    b.extend_from_slice(&1u32.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&SGS_MAC.0);
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&10u16.to_le_bytes());
    b.extend_from_slice(&4u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b
}

fn build_activate_body(token: u32) -> [u8; 6] {
    let mut b = [0u8; 6];
    b[0..4].copy_from_slice(&token.to_le_bytes());
    b
}

fn last_activate_reply_st(fpga: &FakeFpga) -> u32 {
    fpga.tx_sent
        .iter()
        .rev()
        .filter_map(|f| parse_eth_frame(f))
        .filter_map(|e| {
            let h = CommonHeader::decode(e.payload)?;
            (h.is_reply() && h.opcode == OP_STREAM_ACTIVATE_CONFIG).then(|| {
                u32::from_le_bytes(e.payload[HEADER_LEN + 4..HEADER_LEN + 8].try_into().unwrap())
            })
        })
        .next()
        .expect("ACTIVATE reply sample time")
}

fn pump_ms(app: &mut S32App, fpga: &mut FakeFpga, board: &mut MockBoard, total_ms: u32) {
    let mut rem = total_ms;
    while rem > 0 {
        let step = rem.min(10);
        board.ms = board.ms.wrapping_add(step);
        fpga.advance_ms(step, true);
        app.poll(fpga, board);
        rem -= step;
    }
}

fn setup_master(tri: bool, start_st: u32) -> (S32App, FakeFpga, MockBoard) {
    let mut app = S32App::new_const();
    let mut fpga = FakeFpga::new(tri, start_st);
    let mut board = MockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);
    fpga.push_rx(
        Port::A,
        make_sg_frame(CTRL_MAC, MAC_M, ctrl_hdr(SVC_DEV, SVC_VER_DEV, OP_DEV_CLAIM, 1), &[]),
    );
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 2),
            &build_clock_cmd(MAC_M, 48_000),
        ),
    );
    app.poll(&mut fpga, &mut board);
    assert!(fpga.beacon_cfg.enable);
    // Align to a fresh 100 ms beacon edge by stepping in 10 ms slices so next_beacon_us leads now_us.
    pump_ms(&mut app, &mut fpga, &mut board, 100);
    (app, fpga, board)
}

fn assert_beacon_written_before_arm(ops: &[Op], token: u32, at_st: u32) {
    let arm_idx = ops
        .iter()
        .position(|op| matches!(op, Op::ArmSwap { shadow_token, at_st: st } if *shadow_token == token && *st == at_st))
        .expect("expected ArmSwap op");
    let beacon_idx = ops[..arm_idx]
        .iter()
        .rposition(|op| {
            matches!(
                op,
                Op::SetBeacon(cfg)
                    if cfg.enable && cfg.transition_state == 5 && cfg.transition_value == at_st
            )
        })
        .expect("expected SetBeacon(5, at_st) strictly before ArmSwap");
    assert!(beacon_idx < arm_idx);
}

#[test]
fn activate_updates_beacon_immediately_across_phases_and_orders_before_arm() {
    for phase_ms in (0u32..=90).step_by(10) {
        let (mut app, mut fpga, mut board) = setup_master(true, 1_000);

        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        pump_ms(&mut app, &mut fpga, &mut board, 400);
        assert_eq!(fpga.active_token, 100, "phase={phase_ms}: baseline token 100 active");
        assert_eq!(fpga.beacon_cfg.transition_state, 0, "phase={phase_ms}: idle transition_state");
        assert_eq!(fpga.beacon_cfg.transition_value, 1, "phase={phase_ms}: idle transition_value");

        // Now next_beacon_us is strictly 100 ms ahead after the 10 ms-stepped pump above.
        if phase_ms > 0 {
            pump_ms(&mut app, &mut fpga, &mut board, phase_ms);
        }
        let swaps_before = fpga.swap_count;
        fpga.ops.clear();
        fpga.tx_sent.clear();

        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 5),
                &build_one_stream_config(200),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 6),
                &build_activate_body(200),
            ),
        );
        app.poll(&mut fpga, &mut board);

        let at2 = last_activate_reply_st(&fpga);
        assert_eq!(at2 % 512, 0, "phase={phase_ms}: ACT_ST must be 512-aligned");
        assert_eq!(fpga.active_token, 100, "phase={phase_ms}: active token stays 100 before ACT_ST");
        assert_eq!(fpga.shadow_token, 200, "phase={phase_ms}: shadow token set to 200");
        assert_eq!(fpga.armed_at_st, Some(at2), "phase={phase_ms}: FPGA arm must match ACTIVATE reply");
        assert!(fpga.beacon_cfg.enable, "phase={phase_ms}: beacon must stay enabled");
        assert_eq!(fpga.beacon_cfg.transition_state, 5, "phase={phase_ms}: immediate transition_state=5");
        assert_eq!(fpga.beacon_cfg.transition_value, at2, "phase={phase_ms}: immediate transition_value=ACT_ST");
        assert_beacon_written_before_arm(&fpga.ops, 200, at2);

        let mut swapped = false;
        for _ in 0..30 {
            board.ms = board.ms.wrapping_add(10);
            fpga.advance_ms(10, true);
            app.poll(&mut fpga, &mut board);
            if fpga.st.wrapping_sub(at2) >= 0x8000_0000 {
                assert_eq!(fpga.active_token, 100, "phase={phase_ms}: swapped early");
            } else {
                assert_eq!(fpga.active_token, 200, "phase={phase_ms}: failed to swap at ACT_ST");
                assert_eq!(fpga.beacon_cfg.transition_state, 0, "phase={phase_ms}: cleared immediately after swap");
                assert_eq!(fpga.beacon_cfg.transition_value, 1, "phase={phase_ms}: idle value=1 after swap");
                swapped = true;
                break;
            }
        }
        assert!(swapped, "phase={phase_ms}: swap never occurred");
        assert_eq!(fpga.swap_count, swaps_before + 1, "phase={phase_ms}: swap exactly once");
    }

    // Also cover an on-edge poll where node.tick() emits OP_SYNC_BEACON in the same poll as ACTIVATE.
    let (mut app, mut fpga, mut board) = setup_master(true, 1_000);
    pump_ms(&mut app, &mut fpga, &mut board, 90);
    fpga.ops.clear();
    fpga.tx_sent.clear();
    board.ms = board.ms.wrapping_add(10);
    fpga.advance_ms(10, true);
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
            &build_one_stream_config(200),
        ),
    );
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
            &build_activate_body(200),
        ),
    );
    app.poll(&mut fpga, &mut board);
    let at_edge = last_activate_reply_st(&fpga);
    assert_eq!(fpga.armed_at_st, Some(at_edge));
    assert_eq!(fpga.beacon_cfg.transition_state, 5);
    assert_eq!(fpga.beacon_cfg.transition_value, at_edge);
    assert_beacon_written_before_arm(&fpga.ops, 200, at_edge);
}

#[test]
fn queued_second_activate_preserves_armed_beacon_then_advances() {
    let (mut app, mut fpga, mut board) = setup_master(true, 1_000);

    // Move 20 ms off the beacon edge so node.tick() does not fire during ACTIVATE #1.
    pump_ms(&mut app, &mut fpga, &mut board, 20);
    fpga.ops.clear();
    fpga.tx_sent.clear();
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
            &build_one_stream_config(100),
        ),
    );
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
            &build_activate_body(100),
        ),
    );
    app.poll(&mut fpga, &mut board);
    let at1 = last_activate_reply_st(&fpga);
    assert_eq!(fpga.armed_at_st, Some(at1));
    assert_eq!(fpga.beacon_cfg.transition_state, 5);
    assert_eq!(fpga.beacon_cfg.transition_value, at1);
    assert_beacon_written_before_arm(&fpga.ops, 100, at1);

    // 20 ms later, while token 100 is still armed, queue token 200.
    pump_ms(&mut app, &mut fpga, &mut board, 20);
    fpga.tx_sent.clear();
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 5),
            &build_one_stream_config(200),
        ),
    );
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 6),
            &build_activate_body(200),
        ),
    );
    app.poll(&mut fpga, &mut board);
    let at2 = last_activate_reply_st(&fpga);
    assert_ne!(at1, at2);
    assert_eq!(fpga.armed_at_st, Some(at1));
    assert_eq!(fpga.shadow_token, 100);
    assert_eq!(fpga.beacon_cfg.transition_state, 5);
    assert_eq!(fpga.beacon_cfg.transition_value, at1);

    // Advance past a 10 Hz beacon edge while token 100 is still armed: Emit::send must not tear.
    pump_ms(&mut app, &mut fpga, &mut board, 80);
    assert_eq!(fpga.armed_at_st, Some(at1));
    assert_eq!(fpga.beacon_cfg.transition_state, 5);
    assert_eq!(fpga.beacon_cfg.transition_value, at1);

    // Advance just past at1 so FPGA swaps token 100 in and clears ACT_CTRL_ARM.
    fpga.ops.clear();
    let rem_samples = at1.wrapping_sub(fpga.st);
    assert!(rem_samples < 0x8000_0000);
    fpga.advance_samples(rem_samples, true);
    board.ms = board.ms.wrapping_add((rem_samples + 47) / 48);
    app.poll(&mut fpga, &mut board);
    assert_eq!(fpga.active_token, 100);
    assert_eq!(fpga.shadow_token, 200);
    assert_eq!(fpga.armed_at_st, Some(at2));
    assert_eq!(fpga.beacon_cfg.transition_state, 5);
    assert_eq!(fpga.beacon_cfg.transition_value, at2);
    assert_beacon_written_before_arm(&fpga.ops, 200, at2);
}

#[test]
fn activate_across_sample_time_wraparound_and_zero_target() {
    for (start_st, expect_zero) in [(0xFFFF_F000u32, false), (0xFFFF_D400u32, true)] {
        let pre_st = start_st.wrapping_sub(130 * 48);
        let (mut app, mut fpga, mut board) = setup_master(true, pre_st);
        pump_ms(&mut app, &mut fpga, &mut board, 30);
        assert_eq!(fpga.st, start_st);

        fpga.ops.clear();
        fpga.tx_sent.clear();
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(300),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(300),
            ),
        );
        app.poll(&mut fpga, &mut board);

        let at = last_activate_reply_st(&fpga);
        if expect_zero {
            assert_eq!(at, 0, "expected wrapped ACT_ST == 0");
        } else {
            assert_eq!(at, 0x0000_1C00, "expected wrapped ACT_ST == 0x0000_1C00");
        }
        assert_eq!(fpga.beacon_cfg.transition_state, 5);
        assert_eq!(fpga.beacon_cfg.transition_value, at);
        assert_beacon_written_before_arm(&fpga.ops, 300, at);

        // One sample before ACT_ST (including 0xFFFF_FFFF when at == 0): must not swap early.
        let before = at.wrapping_sub(1).wrapping_sub(fpga.st);
        fpga.advance_samples(before, true);
        board.ms = board.ms.wrapping_add(before / 48);
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.active_token, 0);
        assert_eq!(fpga.armed_at_st, Some(at));
        assert_eq!(fpga.beacon_cfg.transition_state, 5);
        assert_eq!(fpga.beacon_cfg.transition_value, at);

        // Exact sample ACT_ST: swaps once and clears immediately to (0, 1).
        fpga.advance_samples(1, true);
        // Advance 1 ms past node's floored dt_us so pending clears as well.
        board.ms = board.ms.wrapping_add(1);
        fpga.advance_ms(1, true);
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.active_token, 300);
        assert_eq!(fpga.armed_at_st, None);
        assert_eq!(fpga.beacon_cfg.transition_state, 0);
        assert_eq!(fpga.beacon_cfg.transition_value, 1);
    }
}

#[test]
fn activate_clock_cancel_bank_busy_proto_guard_and_non_tri() {
    // 1. Slave ACTIVATE must not enable beacon or write transition_state=5.
    {
        let mut app = S32App::new_const();
        let mut fpga = FakeFpga::new(true, 1_000);
        let mut board = MockBoard::new();
        app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 1),
                &build_clock_cmd(OTHER_MAC, 48_000),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 2),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 3),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert!(!fpga.beacon_cfg.enable);
        assert_ne!(fpga.beacon_cfg.transition_state, 5);
    }

    // 2. Stand down mid-activation clears enable and transition registers.
    {
        let (mut app, mut fpga, mut board) = setup_master(true, 1_000);
        pump_ms(&mut app, &mut fpga, &mut board, 20);
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.beacon_cfg.transition_state, 5);

        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 5),
                &build_clock_cmd(OTHER_MAC, 48_000),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert!(!fpga.beacon_cfg.enable);
        assert_eq!(fpga.beacon_cfg.transition_state, 0);
        assert_eq!(fpga.beacon_cfg.transition_value, 1);
    }

    // 3. SET_MASTER clock switch replaces trans_state=5 with 2 immediately, then 1 on expiry.
    {
        let (mut app, mut fpga, mut board) = setup_master(true, 1_000);
        pump_ms(&mut app, &mut fpga, &mut board, 20);
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.beacon_cfg.transition_state, 5);

        // 10 ms later (still off 10 Hz edge), request clock switch.
        pump_ms(&mut app, &mut fpga, &mut board, 10);
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_SET_MASTER, 5),
                &build_clock_cmd(OTHER_MAC, 48_000),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.beacon_cfg.transition_state, 2);
        assert_eq!(fpga.beacon_cfg.transition_value % 512, 0);

        let mut saw_one = false;
        for _ in 0..30 {
            board.ms = board.ms.wrapping_add(10);
            fpga.advance_ms(10, true);
            app.poll(&mut fpga, &mut board);
            if fpga.beacon_cfg.transition_state == 1 {
                assert_eq!(fpga.beacon_cfg.transition_value, 1);
                saw_one = true;
                break;
            }
        }
        assert!(saw_one, "clock switch transition_state=2 must advance to 1");
    }

    // 4. Switching primary_proto to Aes67 disables beacon and clears transition registers.
    {
        let (mut app, mut fpga, mut board) = setup_master(true, 1_000);
        pump_ms(&mut app, &mut fpga, &mut board, 20);
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.beacon_cfg.transition_state, 5);

        let mut cfg = *app.config();
        cfg.primary_proto = PrimaryProto::Aes67;
        app.set_device_config(cfg, &mut fpga, &mut board).unwrap();
        assert!(!fpga.beacon_cfg.enable);
        assert_eq!(fpga.beacon_cfg.transition_state, 0);
        assert_eq!(fpga.beacon_cfg.transition_value, 1);

        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 5),
                &build_one_stream_config(200),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 6),
                &build_activate_body(200),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert!(!fpga.beacon_cfg.enable);
        assert_eq!(fpga.beacon_cfg.transition_state, 0);
    }

    // 5. bank_busy defers both arm and SetBeacon(5, at) until cleared, then writes beacon before arm.
    {
        let (mut app, mut fpga, mut board) = setup_master(true, 1_000);
        pump_ms(&mut app, &mut fpga, &mut board, 20);
        fpga.smart_bcast |= BCAST_BANK_BUSY;
        fpga.ops.clear();
        fpga.tx_sent.clear();
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        let at = last_activate_reply_st(&fpga);
        assert_eq!(fpga.armed_at_st, None);
        assert_eq!(fpga.beacon_cfg.transition_state, 0);

        fpga.smart_bcast &= !BCAST_BANK_BUSY;
        board.ms = board.ms.wrapping_add(10);
        fpga.advance_ms(10, true);
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.armed_at_st, Some(at));
        assert_eq!(fpga.beacon_cfg.transition_state, 5);
        assert_eq!(fpga.beacon_cfg.transition_value, at);
        assert_beacon_written_before_arm(&fpga.ops, 100, at);
    }

    // 6. External ACT_CTRL_ARM with unmatched programmed_activation must not be overwritten.
    {
        let (mut app, mut fpga, mut board) = setup_master(true, 1_000);
        pump_ms(&mut app, &mut fpga, &mut board, 20);
        fpga.armed_at_st = Some(0x1234_0000);
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.armed_at_st, Some(0x1234_0000));
        assert_eq!(fpga.beacon_cfg.transition_state, 0);
    }

    // 7. Node completing early while FPGA ACT_CTRL_ARM is still set holds (5, at1) until FPGA disarms.
    {
        let (mut app, mut fpga, mut board) = setup_master(true, 1_000);
        pump_ms(&mut app, &mut fpga, &mut board, 20);
        fpga.tx_sent.clear();
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        let at1 = last_activate_reply_st(&fpga);
        assert_eq!(fpga.beacon_cfg.transition_state, 5);
        assert_eq!(fpga.beacon_cfg.transition_value, at1);

        // Advance tick/ms past activation without committing FPGA swap (simulating early node completion).
        for _ in 0..25 {
            board.ms = board.ms.wrapping_add(10);
            fpga.advance_ms(10, false);
            app.poll(&mut fpga, &mut board);
        }
        assert_eq!(fpga.armed_at_st, Some(at1));
        assert_eq!(fpga.beacon_cfg.transition_state, 5);
        assert_eq!(fpga.beacon_cfg.transition_value, at1);

        // Once FPGA commits swap and clears ACT_CTRL_ARM, beacon immediately clears to (0, 1).
        fpga.commit_swap();
        board.ms = board.ms.wrapping_add(10);
        fpga.advance_ms(10, true);
        app.poll(&mut fpga, &mut board);
        assert_eq!(fpga.beacon_cfg.transition_state, 0);
        assert_eq!(fpga.beacon_cfg.transition_value, 1);
    }

    // 8. Non-tri FPGA mode also updates beacon immediately before arm and clears after completion.
    {
        let (mut app, mut fpga, mut board) = setup_master(false, 1_000);
        pump_ms(&mut app, &mut fpga, &mut board, 20);
        fpga.ops.clear();
        fpga.tx_sent.clear();
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
                &build_one_stream_config(100),
            ),
        );
        fpga.push_rx(
            Port::A,
            make_sg_frame(
                CTRL_MAC,
                MAC_M,
                ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
                &build_activate_body(100),
            ),
        );
        app.poll(&mut fpga, &mut board);
        let at = last_activate_reply_st(&fpga);
        assert_eq!(fpga.beacon_cfg.transition_state, 5);
        assert_eq!(fpga.beacon_cfg.transition_value, at);
        assert_beacon_written_before_arm(&fpga.ops, 100, at);

        pump_ms(&mut app, &mut fpga, &mut board, 250);
        assert_eq!(fpga.beacon_cfg.transition_state, 0);
        assert_eq!(fpga.beacon_cfg.transition_value, 1);
    }
}
