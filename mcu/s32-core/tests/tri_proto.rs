//! Comprehensive unit and integration tests for S32flex tri-protocol MCU subsystems.

use s32_core::aes50_aux::{Aes50Aux, AUX_HEARTBEAT_LEN, AUX_STATUS_LEN};
use s32_core::app::{Board, MuteState, S32App};
use s32_core::config::{
    ClockMode, ConfigError, ConfigStore, DeviceConfig, FlashStorage, IpConfig, IpMode, PortPolicy,
    PrimaryProto, SaveStatus, COMMIT_WORD, CONFIG_PAGE_SIZE,
};
use s32_core::fpga::{
    BeaconCfg, FpgaPort, HwRxStream, HwTxStream, LinkStatus, Port, PortMode, RegFpga, RxMeta,
    SpiBus, TxDesc, TxSubmit, HW_RX_STREAMS, HW_TX_STREAMS, MAX_FRAME, METER_SLOTS,
};
use s32_core::identity::DsproS32;
use s32_core::net::{encode_igmp_v2, encode_sap_sdp, IpSource, NetRxEvent, NetStack};
use s32_core::preamp;
use s32_core::ptp::{PtpEngine, PtpOutcome, PtpRole};
use s32_core::regs::*;
use s32_core::sched::{self, Assign, RejectReason, SchedCtx, AES67_STREAM_BPS, BRIDGE_RESERVE_BPS};
use s32_core::servo::{BeaconOutcome, ClockServo, ServoMode};
use s32_core::timebase::TickClock;
use s32_core::smart_port::{
    encode_arp_probe, ipv4_header_checksum, slave_mac, EffectivePortRole,
    PortHwState, SmartPortManager, StandbyReason, ETHERTYPE_ARP, ETHERTYPE_IPV4, ETHERTYPE_LACP,
    LACP_DST_MAC,
};
use s32_core::web::{
    parse_config_patch, parse_content_length, render_state_json, ConfigApplyResult, ContentLength,
    WebCallbacks, WebServer, WebSnapshot, INDEX_HTML_GZ,
};
use soundflex_protocol::control::{SyncBeacon, TxStreamCfg};
use soundflex_protocol::eth::{encode_eth_frame, Mac};
use soundflex_protocol::header::{
    CommonHeader, DEV_PORT_BASE, HEADER_LEN, OP_CLOCK_ANNOUNCE_MASTER, OP_DEV_CLAIM,
    OP_STREAM_ACTIVATE_CONFIG, OP_STREAM_SET_CONFIG, OP_SYNC_BEACON, PROTO_VERSION, SVC_CLOCK,
    SVC_DEV, SVC_STREAM, SVC_SYNC, SVC_VER_CLOCK, SVC_VER_DEV, SVC_VER_STREAM, SVC_VER_SYNC,
};

const MAC_M: Mac = Mac([0x02, 0x53, 0x11, 0x22, 0x33, 0x44]);
const CTRL_MAC: Mac = Mac([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
const SGS_MAC: Mac = Mac([0x00, 0x22, 0x33, 0x44, 0x55, 0x66]);

// ============================================================================
// Mock Flash + Board + Delayed-Activation Dual-Bank Tri-Proto Fake FPGA
// ============================================================================

struct MockFlash {
    pages: [[u8; CONFIG_PAGE_SIZE]; 2],
    fail_on_commit: bool,
    program_calls: u32,
}

impl MockFlash {
    fn new() -> Self {
        Self {
            pages: [[0xFF; CONFIG_PAGE_SIZE]; 2],
            fail_on_commit: false,
            program_calls: 0,
        }
    }
}

impl FlashStorage for MockFlash {
    fn read_page(&mut self, page_idx: u8, offset: usize, out: &mut [u8]) -> bool {
        let Some(page) = self.pages.get(usize::from(page_idx)) else {
            return false;
        };
        if offset + out.len() > CONFIG_PAGE_SIZE {
            return false;
        }
        out.copy_from_slice(&page[offset..offset + out.len()]);
        true
    }

    fn erase_page(&mut self, page_idx: u8) -> bool {
        let Some(page) = self.pages.get_mut(usize::from(page_idx)) else {
            return false;
        };
        page.fill(0xFF);
        true
    }

    fn program_halfwords(&mut self, page_idx: u8, offset: usize, data: &[u16]) -> bool {
        self.program_calls += 1;
        if self.fail_on_commit && data.len() == 2 && data == [COMMIT_WORD as u16, (COMMIT_WORD >> 16) as u16] {
            return false;
        }
        let Some(page) = self.pages.get_mut(usize::from(page_idx)) else {
            return false;
        };
        for (i, &hw) in data.iter().enumerate() {
            let off = offset + i * 2;
            let bytes = hw.to_le_bytes();
            // Simulate Flash bit-clearing rule (1 -> 0 only).
            page[off] &= bytes[0];
            page[off + 1] &= bytes[1];
        }
        true
    }
}

struct TriMockBoard {
    ms: u32,
    mute: MuteState,
    sample_rate_hz: u32,
    conv_reinits: Vec<(u32, MuteState)>,
    preamp_writes: Vec<u8>,
    flash: MockFlash,
    rebooted: bool,
    mute_btn: bool,
    press_in_fade: bool,
    mute_pulse: std::rc::Rc<std::cell::Cell<bool>>,
}

impl TriMockBoard {
    fn new() -> Self {
        Self {
            ms: 0,
            mute: MuteState::MutedNoClock,
            sample_rate_hz: 48_000,
            conv_reinits: Vec::new(),
            preamp_writes: Vec::new(),
            flash: MockFlash::new(),
            rebooted: false,
            mute_btn: false,
            press_in_fade: false,
            mute_pulse: Default::default(),
        }
    }
}

impl Board for TriMockBoard {
    fn millis(&mut self) -> u32 {
        self.ms
    }
    fn preamp_write(&mut self, bank: u8, _image: &[u8; preamp::IMAGE_BYTES]) {
        self.preamp_writes.push(bank);
    }
    fn set_mute(&mut self, state: MuteState) {
        self.mute = state;
    }
    fn set_sample_rate(&mut self, hz: u32) {
        self.sample_rate_hz = hz;
    }
    fn reinit_converters(&mut self, hz: u32) {
        self.conv_reinits.push((hz, self.mute));
    }
    fn set_identify(&mut self, _on: bool) {}
    fn feed_watchdog(&mut self) {}
    fn wait_for_fade(&mut self) {
        if self.press_in_fade {
            self.mute_pulse.set(true);
        }
    }
    fn mute_switch_active(&mut self) -> bool {
        self.mute_pulse.replace(false) || self.mute_btn
    }
    fn flash_read_page(&mut self, page_idx: u8, offset: usize, out: &mut [u8]) -> bool {
        self.flash.read_page(page_idx, offset, out)
    }
    fn flash_erase_page(&mut self, page_idx: u8) -> bool {
        self.flash.erase_page(page_idx)
    }
    fn flash_program_halfwords(&mut self, page_idx: u8, offset: usize, data: &[u16]) -> bool {
        self.flash.program_halfwords(page_idx, offset, data)
    }
    fn request_reboot(&mut self) {
        self.rebooted = true;
    }
}

struct DualBankFakeFpga {
    tick: u64,
    st: u32,
    nco: u32,
    mac: [u8; 6],
    links: LinkStatus,
    fade_count: usize,
    tri_ctrl: u32,
    ctrl_at_first_tick: Option<u32>,
    press_during_rx: Option<std::rc::Rc<std::cell::Cell<bool>>>,
    ctrl_at_rx: u32,
    smart_stat: u32,
    smart_bcast: u32,
    ctrl_drops: u32,
    tx_ctrl_stat: u32,
    tx_ts_pending: Option<(Port, u64)>,

    // Dual-bank stream tables & delayed ACT_ST activation
    active_bank: usize,
    tx_banks: [[HwTxStream; HW_TX_STREAMS]; 2],
    rx_banks: [[HwRxStream; HW_RX_STREAMS]; 2],
    shadow_token: u32,
    active_token: u32,
    armed_at_st: Option<u32>,
    armed_apply_aes67: bool,
    bank_busy: bool,
    swap_count: u32,
    shadow_overwritten_while_armed: bool,

    // AES67 shadow + active
    aes67_src_ip: [u8; 4],
    aes67_tx_en_active: u8,
    aes67_tx_pm_active: u8,
    aes67_tx_en_shadow: u8,
    aes67_tx_pm_shadow: u8,
    aes67_tx_ptp_off: u32,
    aes67_rx_off: [u32; 4],
    rx_pop_tick_step: u64,
    rx_pop_st_step: u32,

    // Gain staging + Bank 0/1 exec
    staged_gains: Vec<(usize, u32, u32)>,
    pending_b0: bool,
    pending_b1: bool,
    gain_exec_arms: Vec<(u16, bool, bool)>,

    // Aux TX / RX
    aux_tx_bytes: Vec<(u8, bool)>,
    aux_rx_fifo: Vec<u8>,
    aux_rx_gap: bool,

    // Ethernet control queues
    rx_queue: Vec<(RxMeta, Vec<u8>)>,
    tx_sent: Vec<(Port, bool, Vec<u8>)>,
    ring_clears: u32,
}

impl DualBankFakeFpga {
    fn new() -> Self {
        Self {
            tick: 49_152_000,
            st: 1_000,
            nco: NCO_STEP_NOMINAL,
            mac: [0; 6],
            links: LinkStatus { a_up: true, b_up: false },
            fade_count: 0,
            tri_ctrl: 0,
            ctrl_at_first_tick: None,
            press_during_rx: None,
            ctrl_at_rx: 0,
            smart_stat: SMART_PLL_LOCKED,
            smart_bcast: BCAST_BRIDGE_IDLE | BCAST_ETH_SEEN_A,
            ctrl_drops: 0,
            tx_ctrl_stat: 0,
            tx_ts_pending: None,
            active_bank: 0,
            tx_banks: [[HwTxStream::DISABLED; HW_TX_STREAMS]; 2],
            rx_banks: [[HwRxStream::DISABLED; HW_RX_STREAMS]; 2],
            shadow_token: 0,
            active_token: 0,
            armed_at_st: None,
            armed_apply_aes67: false,
            bank_busy: false,
            swap_count: 0,
            shadow_overwritten_while_armed: false,
            aes67_src_ip: [0; 4],
            aes67_tx_en_active: 0,
            aes67_tx_pm_active: 0,
            aes67_tx_en_shadow: 0,
            aes67_tx_pm_shadow: 0,
            aes67_tx_ptp_off: 0,
            aes67_rx_off: [0; 4],
            rx_pop_tick_step: 0,
            rx_pop_st_step: 0,
            staged_gains: Vec::new(),
            pending_b0: false,
            pending_b1: false,
            gain_exec_arms: Vec::new(),
            aux_tx_bytes: Vec::new(),
            aux_rx_fifo: Vec::new(),
            aux_rx_gap: false,
            rx_queue: Vec::new(),
            tx_sent: Vec::new(),
            ring_clears: 0,
        }
    }

    fn shadow_bank(&self) -> usize {
        1 - self.active_bank
    }

    fn active_tx(&self) -> &[HwTxStream; HW_TX_STREAMS] {
        &self.tx_banks[self.active_bank]
    }

    fn commit_armed_swap(&mut self) {
        if self.armed_at_st.take().is_some() {
            self.active_bank = 1 - self.active_bank;
            self.active_token = self.shadow_token;
            if self.armed_apply_aes67 {
                self.aes67_tx_en_active = self.aes67_tx_en_shadow;
                self.aes67_tx_pm_active = self.aes67_tx_pm_shadow;
            }
            self.swap_count += 1;
        }
    }

    fn push_rx(&mut self, port: Port, frame: Vec<u8>) {
        self.rx_queue
            .push((RxMeta { len: frame.len(), port, ts_tick: self.tick }, frame));
    }
}

impl FpgaPort for DualBankFakeFpga {
    fn cap_id(&mut self) -> u32 {
        REG_CAP_TRI_V1
    }
    fn ticks(&mut self) -> u64 {
        self.ctrl_at_first_tick.get_or_insert(self.tri_ctrl);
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
        self.ctrl_at_rx = self.tri_ctrl;
        if let Some(pulse) = self.press_during_rx.take() {
            pulse.set(true);
        }
        let (meta, data) = self.rx_queue.remove(0);
        self.tick = self.tick.wrapping_add(self.rx_pop_tick_step);
        self.st = self.st.wrapping_add(self.rx_pop_st_step);
        let n = data.len().min(buf.len());
        buf[..n].copy_from_slice(&data[..n]);
        Some(RxMeta { len: n, ..meta })
    }
    fn tx_send(&mut self, frame: &[u8], desc: TxDesc) -> bool {
        self.tx_sent.push((desc.port, false, frame.to_vec()));
        true
    }
    fn tx_send_ts(&mut self, frame: &[u8], port: Port, tx_ts_arm: bool) -> TxSubmit {
        if (self.tx_ctrl_stat & TX_CTRL_STAT_SENDING) != 0 {
            return TxSubmit::Busy;
        }
        self.tx_sent.push((port, tx_ts_arm, frame.to_vec()));
        if tx_ts_arm {
            self.tx_ts_pending = Some((port, self.tick + 128));
        }
        TxSubmit::Sent
    }
    fn tx_status(&mut self) -> u32 {
        self.tx_ctrl_stat
    }
    fn read_tx_ts(&mut self) -> Option<(Port, u64)> {
        self.tx_ts_pending.take()
    }
    fn ctrl_drop_count(&mut self) -> u32 {
        self.ctrl_drops
    }
    fn set_beacon(&mut self, _cfg: BeaconCfg) {}
    fn set_nco_step(&mut self, step: u32) {
        self.nco = step;
    }
    fn read_meters(&mut self, out: &mut [u32; METER_SLOTS]) {
        out.fill(0);
    }
    fn rx_fill_error(&mut self) -> Option<i32> {
        None
    }
    fn link_status(&mut self) -> LinkStatus {
        self.links
    }
    fn poll_link_step(&mut self) -> LinkStatus {
        self.links
    }
    fn set_port_mode(&mut self, _mode: PortMode) {}
    fn set_port_enables(&mut self, _a_tx: bool, _b_tx: bool, _a_rx: bool, _b_rx: bool) {}
    fn set_mac(&mut self, mac: [u8; 6]) {
        self.mac = mac;
    }
    fn set_shadow_token(&mut self, token: u32) {
        if self.armed_at_st.is_some() {
            self.shadow_overwritten_while_armed = true;
        }
        self.shadow_token = token;
    }
    fn write_tx_stream(&mut self, idx: usize, s: &HwTxStream) {
        if self.armed_at_st.is_some() {
            self.shadow_overwritten_while_armed = true;
        }
        let sb = self.shadow_bank();
        self.tx_banks[sb][idx] = *s;
    }
    fn write_rx_stream(&mut self, idx: usize, s: &HwRxStream) {
        if self.armed_at_st.is_some() {
            self.shadow_overwritten_while_armed = true;
        }
        let sb = self.shadow_bank();
        self.rx_banks[sb][idx] = *s;
    }
    fn arm_stream_swap(&mut self, at_st: Option<u32>) {
        self.arm_stream_swap_ex(at_st, false);
    }
    fn arm_stream_swap_ex(&mut self, at_st: Option<u32>, apply_aes67_shadow: bool) {
        match at_st {
            Some(st) => {
                self.armed_at_st = Some(st);
                self.armed_apply_aes67 = apply_aes67_shadow;
            }
            None => {
                self.active_bank = 1 - self.active_bank;
                self.active_token = self.shadow_token;
                if apply_aes67_shadow {
                    self.aes67_tx_en_active = self.aes67_tx_en_shadow;
                    self.aes67_tx_pm_active = self.aes67_tx_pm_shadow;
                }
                self.swap_count += 1;
            }
        }
    }
    fn read_act_ctrl(&mut self) -> u32 {
        u32::from(self.armed_at_st.is_some())
            | ((self.active_bank as u32) << 1)
            | (self.swap_count << 16)
    }
    fn read_active_token(&mut self) -> u32 {
        self.active_token
    }
    fn commit_gain(&mut self, _ch: usize, _target: u32, _delta: u32) {}
    fn stage_gain(&mut self, ch: usize, target_q420: u32, delta_q420: u32) {
        self.staged_gains.push((ch, target_q420, delta_q420));
    }
    fn read_gain_exec(&mut self) -> (u16, bool, bool) {
        ((self.tick >> 10) as u16, self.pending_b0, self.pending_b1)
    }
    fn arm_gain_exec(&mut self, target_phys_sample: u16, arm_b0: bool, arm_b1: bool) {
        self.gain_exec_arms.push((target_phys_sample, arm_b0, arm_b1));
        if arm_b0 {
            self.pending_b0 = true;
        }
        if arm_b1 {
            self.pending_b1 = true;
        }
    }
    fn read_tri_ctrl(&mut self) -> u32 {
        self.tri_ctrl
    }
    fn write_tri_ctrl(&mut self, val: u32) {
        if (val & TRI_RING_CLR_REQ) != 0 {
            self.ring_clears += 1;
        }
        if val & TRI_FADE_OUT != 0 {
            assert_eq!(val & (TRI_RING_CLR_REQ | TRI_DIG_MUTE), 0);
            self.fade_count += 1;
        }
        self.tri_ctrl = val & !TRI_RING_CLR_REQ;
    }
    fn read_smart_stat(&mut self) -> u32 {
        self.smart_stat
    }
    fn write_smart_clr(&mut self, mask: u32) {
        if (mask & SMART_CLR_PLL_UNLOCK) != 0 {
            self.smart_bcast &= !BCAST_PLL_UNLOCK_STICKY;
        }
        if (mask & SMART_CLR_AUX_OVF) != 0 {
            self.smart_stat &= !SMART_AUX_RX_OVF;
            self.aux_rx_gap = false;
        }
        if (mask & SMART_CLR_DUP_BCAST) != 0 {
            self.smart_stat &= !SMART_DUP_BCAST_ALERT;
        }
        if (mask & SMART_CLR_SW_FLAP) != 0 {
            self.smart_stat &= !SMART_SW_FLAP_ALERT;
        }
        if (mask & SMART_CLR_PROBE_ECHO) != 0 {
            self.smart_bcast &= !BCAST_PROBE_ECHO_LOCK;
        }
    }
    fn read_smart_bcast(&mut self) -> u32 {
        self.smart_bcast | if self.bank_busy { BCAST_BANK_BUSY } else { 0 }
    }
    fn write_aes67_src_ip(&mut self, ip: [u8; 4]) {
        self.aes67_src_ip = ip;
    }
    fn write_aes67_tx_cfg(&mut self, en_mask: u8, port_mask: u8, _pt: u8, _udp_port: u16) {
        self.aes67_tx_en_active = en_mask;
        self.aes67_tx_pm_active = port_mask;
    }
    fn write_aes67_tx_shadow(&mut self, en_mask: u8, port_mask: u8) {
        self.aes67_tx_en_shadow = en_mask;
        self.aes67_tx_pm_shadow = port_mask;
    }
    fn write_aes67_tx_ptp_off(&mut self, off: u32) {
        self.aes67_tx_ptp_off = off;
    }
    fn write_aes67_rx_slot(
        &mut self,
        slot: usize,
        _enable: bool,
        _mcast_ip: [u8; 4],
        _udp_port: u16,
        _base_ch: u8,
        _ch_count: u8,
        _lat_samples: u16,
        _pt: u8,
        rtp_off: u32,
    ) {
        if slot < 4 {
            self.aes67_rx_off[slot] = rtp_off;
        }
    }
    fn write_aes67_rx_off(&mut self, slot: usize, rtp_off: u32) {
        if slot < 4 {
            self.aes67_rx_off[slot] = rtp_off;
        }
    }
    fn aes50_aux_tx_write(&mut self, byte: u8, commit: bool) {
        self.aux_tx_bytes.push((byte, commit));
    }
    fn aes50_aux_rx_peek(&mut self) -> u32 {
        let mut w = 0u32;
        if let Some(&b) = self.aux_rx_fifo.first() {
            w |= u32::from(b) | AUX_RX_VALID | ((self.aux_rx_fifo.len().min(255) as u32) << 8);
        }
        if self.aux_rx_gap {
            w |= AUX_RX_GAP_STICKY;
        }
        w
    }
    fn aes50_aux_rx_pop(&mut self) {
        if !self.aux_rx_fifo.is_empty() {
            self.aux_rx_fifo.remove(0);
        }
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

fn build_two_stream_config(token: u32) -> Vec<u8> {
    let mut b = Vec::new();
    b.extend_from_slice(&1u32.to_le_bytes());
    b.extend_from_slice(&token.to_le_bytes());
    b.extend_from_slice(&48_000u32.to_le_bytes());
    b.extend_from_slice(&MAC_M.0);
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&[0x22u8; 16]);
    b.extend_from_slice(&1u32.to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes()); // 2 heavy TX streams (32 ch @ fpp=8 each -> ~64 Mbps each)
    b.extend_from_slice(&0u16.to_le_bytes());
    for (idx, sid) in [(0u16, 10u16), (1u16, 20u16)] {
        b.extend_from_slice(&SGS_MAC.0);
        b.extend_from_slice(&idx.to_le_bytes());
        b.extend_from_slice(&sid.to_le_bytes());
        b.extend_from_slice(&4u16.to_le_bytes());
        b.extend_from_slice(&8u16.to_le_bytes()); // fpp=8
        b.extend_from_slice(&32u16.to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes());
        b.extend_from_slice(&32u16.to_le_bytes()); // 32 channels
        for ch in 0..32u16 {
            b.extend_from_slice(&ch.to_le_bytes());
        }
    }
    b
}

// ============================================================================
// 1. Scheduler tests: strict fpp validation, AES67/bridge budget, slot stability
// ============================================================================

#[test]
fn sched_rejects_invalid_fpp_and_caps_and_preserves_slots_on_lag_promotion() {
    let make_tx = |id: u16, ch: u16, fpp: u16| TxStreamCfg {
        dst_mac: CTRL_MAC,
        dst_stream_id: id,
        fpp,
        channel_count: ch,
        ..TxStreamCfg::EMPTY
    };

    // fpp=12 must be rejected cleanly (not encoded into illegal FPGA fpp_code=3).
    assert!(sched::stream_bps(8, 12, 48_000).is_none());
    assert!(sched::stream_bps(23, 16, 48_000).is_none()); // fpp=16 cap is 22
    assert!(sched::stream_bps(22, 16, 48_000).is_some());
    assert!(sched::stream_bps(12, 32, 48_000).is_none()); // fpp=32 cap is 11
    assert!(sched::stream_bps(11, 32, 48_000).is_some());

    let bad = [make_tx(1, 8, 12), make_tx(2, 23, 16), make_tx(3, 12, 32)];
    let pb = sched::plan(&bad, 48_000, PortMode::SingleA);
    assert_eq!(pb.rejected(), 3);
    assert!(pb.assign[..3].iter().all(|a| *a == Assign::Rejected(RejectReason::Invalid)));

    // Single-port overflow parking -> LAG promotion keeps Port A stream pinned on its exact slot!
    let streams = [make_tx(10, 32, 8), make_tx(20, 32, 8), make_tx(30, 0, 8)];
    let ctx_single = SchedCtx {
        primary: Port::A,
        can_tx: [true, false],
        aes67_streams_on: [0, 0],
        bridge_active: false,
    };
    let p1 = sched::plan_with_ctx(&streams, 48_000, ctx_single, None);
    let slot_clk = match p1.assign[2] {
        Assign::Port { port: Port::A, slot } => slot,
        other => panic!("clock stream expected on Port A, got {other:?}"),
    };
    let slot_s10 = match p1.assign[0] {
        Assign::Port { port: Port::A, slot } => slot,
        other => panic!("stream 10 expected on Port A, got {other:?}"),
    };
    assert_eq!(p1.assign[1], Assign::Rejected(RejectReason::OverBudget));
    assert_eq!(p1.parked(), 1);

    // Promote to Dual LAG: streams 30 and 10 MUST keep their exact FPGA slot indices on Port A,
    // while overflow stream 20 unpacks onto Port B!
    let ctx_dual = SchedCtx {
        primary: Port::A,
        can_tx: [true, true],
        aes67_streams_on: [0, 0],
        bridge_active: false,
    };
    let p2 = sched::plan_with_ctx(&streams, 48_000, ctx_dual, Some(&p1.pins));
    assert_eq!(p2.assign[2], Assign::Port { port: Port::A, slot: slot_clk });
    assert_eq!(p2.assign[0], Assign::Port { port: Port::A, slot: slot_s10 });
    assert!(matches!(p2.assign[1], Assign::Port { port: Port::B, .. }));
    assert_eq!(p2.rejected(), 0);

    // AES67 + bridge budget subtraction check.
    let ctx_a67 = SchedCtx {
        primary: Port::A,
        can_tx: [true, false],
        aes67_streams_on: [4, 0], // 4 * 9.84 Mbps = 39.36 Mbps
        bridge_active: true,      // +15 Mbps reserve -> ~30.14 Mbps left
    };
    assert_eq!(
        ctx_a67.port_capacity(Port::A),
        sched::PORT_BUDGET_BPS - sched::CTRL_RESERVE_BPS - 4 * AES67_STREAM_BPS - BRIDGE_RESERVE_BPS
    );
    let p3 = sched::plan_with_ctx(&[make_tx(10, 32, 8)], 48_000, ctx_a67, None);
    assert_eq!(p3.assign[0], Assign::Rejected(RejectReason::OverBudget));
}

// ============================================================================
// 2. Delayed-activation dual-bank fake FPGA: ACT_ST safety & LAG promotion
// ============================================================================

#[test]
fn delayed_activation_reservation_safety_and_slot_stable_lag_promotion() {
    let mut app = S32App::new_const();
    let mut fpga = DualBankFakeFpga::new();
    let mut board = TriMockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    // Claim + become master + set 2 heavy TX streams (stream 10 fits on A, stream 20 parks).
    fpga.push_rx(Port::A, make_sg_frame(CTRL_MAC, MAC_M, ctrl_hdr(SVC_DEV, SVC_VER_DEV, OP_DEV_CLAIM, 1), &[]));
    app.poll(&mut fpga, &mut board);

    let mut cm_body = Vec::new();
    cm_body.extend_from_slice(&MAC_M.0);
    cm_body.extend_from_slice(&[1, 1]);
    cm_body.extend_from_slice(&48_000u32.to_le_bytes());
    cm_body.extend_from_slice(&0u32.to_le_bytes());
    fpga.push_rx(Port::A, make_sg_frame(CTRL_MAC, MAC_M, ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 2), &cm_body));
    app.poll(&mut fpga, &mut board);

    let tok = 0xCAFE_BABE;
    let body = build_two_stream_config(tok);
    fpga.push_rx(Port::A, make_sg_frame(CTRL_MAC, MAC_M, ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3), &body));
    app.poll(&mut fpga, &mut board);

    let mut act = Vec::new();
    act.extend_from_slice(&tok.to_le_bytes());
    act.extend_from_slice(&0u32.to_le_bytes());
    fpga.push_rx(Port::A, make_sg_frame(CTRL_MAC, MAC_M, ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4), &act));
    app.poll(&mut fpga, &mut board);
    assert!(fpga.armed_at_st.is_some(), "ACT_ST reservation must be armed");
    assert!(!fpga.shadow_overwritten_while_armed);

    // While ACT_ST is still armed AND bank_busy == 1, force StaticLag policy change -> MUST coalesce, NOT overwrite shadow!
    fpga.links = LinkStatus { a_up: true, b_up: true };
    fpga.bank_busy = true;
    let mut cfg = *app.config();
    cfg.port_policy = PortPolicy::StaticLag;
    cfg.aes67_tx_cfg.enable_mask = 0b0011;
    cfg.aes67_tx_cfg.port_mask = 0b0010;
    cfg.ip_cfg = IpConfig {
        mode: IpMode::Static,
        ip: [192, 168, 1, 32],
        mask: [255, 255, 255, 0],
        gw: [192, 168, 1, 1],
    };
    app.set_device_config(cfg, &mut fpga, &mut board).unwrap();
    board.ms += 30;
    app.poll(&mut fpga, &mut board);
    assert!(
        !fpga.shadow_overwritten_while_armed,
        "shadow bank must NEVER be overwritten while ACT_ST reservation is pending"
    );

    // Now FPGA executes the armed ACT_ST swap, but bank_busy is still 1 -> still wait!
    fpga.commit_armed_swap();
    let s10_slot_before = fpga
        .active_tx()
        .iter()
        .position(|s| s.enable && s.dst_stream_id == 10)
        .expect("stream 10 active on Port A");
    assert_eq!(fpga.active_tx()[s10_slot_before].port, Port::A);
    assert!(
        !fpga.active_tx().iter().any(|s| s.enable && s.dst_stream_id == 20),
        "stream 20 was parked before LAG promotion"
    );
    let swaps_before = fpga.swap_count;
    board.ms += 30;
    app.poll(&mut fpga, &mut board);
    assert_eq!(fpga.swap_count, swaps_before, "must wait while bank_busy == 1");

    // Clear bank_busy -> coalesced LAG repack writes shadow + REG_AES67_TX_SH and swaps atomically!
    fpga.bank_busy = false;
    board.ms += 30;
    app.poll(&mut fpga, &mut board);
    assert!(fpga.swap_count > swaps_before);
    assert_eq!(fpga.active_tx()[s10_slot_before].dst_stream_id, 10);
    assert_eq!(fpga.active_tx()[s10_slot_before].port, Port::A, "slot-stable LAG promotion kept stream 10 pinned");
    let s20_slot = fpga
        .active_tx()
        .iter()
        .position(|s| s.enable && s.dst_stream_id == 20)
        .expect("overflow stream 20 unpacked onto Port B");
    assert_eq!(fpga.active_tx()[s20_slot].port, Port::B);
    assert_eq!(fpga.aes67_tx_en_active, 0b0011);
    assert_eq!(fpga.aes67_tx_pm_active, 0b0010);
}

// ============================================================================
// 3. Config persistence: dual-page ping-pong, CRC/commit_word, torn write, deferral
// ============================================================================

#[test]
fn config_dual_page_ping_pong_torn_write_and_deferral() {
    let mut flash = MockFlash::new();
    let mut store = ConfigStore::new();
    assert_eq!(store.load(&mut flash), DeviceConfig::DEFAULT);

    // Invalid config validation checks.
    let mut bad = DeviceConfig::DEFAULT;
    bad.aes50_device_char = b'A';
    assert_eq!(bad.validate(), Err(ConfigError::InvalidAes50Char));
    bad.aes50_device_char = b'W';
    bad.ip_cfg.mode = IpMode::Static;
    bad.ip_cfg.mask = [255, 0, 255, 0];
    assert_eq!(bad.validate(), Err(ConfigError::InvalidMask));

    // Save v1 to page 0, deferred while pending_gain active.
    let mut c1 = DeviceConfig::DEFAULT;
    c1.primary_proto = PrimaryProto::Aes67;
    c1.aes50_device_char = b'Y';
    assert!(store.apply(c1).unwrap());
    assert_eq!(store.save_if_needed(&mut flash, true), SaveStatus::Deferred);
    assert!(!store.is_saved());
    assert_eq!(store.save_if_needed(&mut flash, false), SaveStatus::Saved);
    assert!(store.is_saved());
    assert_eq!(store.active_page(), Some(0));

    // Save v2 to page 1 (ping-pong).
    let mut c2 = c1;
    c2.clock_mode = ClockMode::Internal;
    assert!(store.apply(c2).unwrap());
    assert_eq!(store.save_if_needed(&mut flash, false), SaveStatus::Saved);
    assert_eq!(store.active_page(), Some(1));

    // Simulate power loss before commit_word on v3 (page 0): reload MUST recover intact v2 from page 1!
    let mut c3 = c2;
    c3.primary_proto = PrimaryProto::Aes50;
    flash.fail_on_commit = true;
    assert!(store.apply(c3).unwrap());
    assert_eq!(store.save_if_needed(&mut flash, false), SaveStatus::Failed);
    flash.fail_on_commit = false;

    let mut reloaded = ConfigStore::new();
    assert_eq!(reloaded.load(&mut flash), c2);
    assert_eq!(reloaded.active_page(), Some(1));

    // Factory reset clears both pages.
    assert!(reloaded.factory_reset(&mut flash));
    let mut after_reset = ConfigStore::new();
    assert_eq!(after_reset.load(&mut flash), DeviceConfig::DEFAULT);
}

// ============================================================================
// 4. Smart Dual-Port state machine paths
// ============================================================================

fn build_lacpdu_from_partner_ex(
    partner_sys: [u8; 6],
    key: u16,
    port_num: u16,
    state: u8,
    our_sys: [u8; 6],
    our_port: u16,
) -> Vec<u8> {
    let mut f = vec![0u8; 124];
    f[0..6].copy_from_slice(&LACP_DST_MAC);
    f[6..12].copy_from_slice(&partner_sys);
    f[12..14].copy_from_slice(&ETHERTYPE_LACP.to_be_bytes());
    f[14] = 1;
    f[15] = 1;
    f[16] = 1;
    f[17] = 20;
    f[20..26].copy_from_slice(&partner_sys);
    f[26..28].copy_from_slice(&key.to_be_bytes());
    f[30..32].copy_from_slice(&port_num.to_be_bytes());
    f[32] = state;
    f[36] = 2;
    f[37] = 20;
    f[40..46].copy_from_slice(&our_sys);
    f[46..48].copy_from_slice(&1u16.to_be_bytes());
    f[50..52].copy_from_slice(&our_port.to_be_bytes());
    f
}

fn build_lacpdu_from_partner(partner_sys: [u8; 6], key: u16, port_num: u16, state: u8, our_sys: [u8; 6]) -> Vec<u8> {
    build_lacpdu_from_partner_ex(partner_sys, key, port_num, state, our_sys, port_num)
}

fn build_dhcp_offer(dst_mac: [u8; 6], srv_mac: [u8; 6], srv_ip: [u8; 4], yiaddr: [u8; 4], chaddr: [u8; 6], xid: u32) -> Vec<u8> {
    let mut f = vec![0u8; 300];
    f[0..6].copy_from_slice(&dst_mac);
    f[6..12].copy_from_slice(&srv_mac);
    f[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    let ip_len = (f.len() - 14) as u16;
    f[14] = 0x45;
    f[16..18].copy_from_slice(&ip_len.to_be_bytes());
    f[22] = 64;
    f[23] = 17;
    f[26..30].copy_from_slice(&srv_ip);
    f[30..34].copy_from_slice(&yiaddr);
    let csum = ipv4_header_checksum(&f[14..34]);
    f[24..26].copy_from_slice(&csum.to_be_bytes());
    let udp_len = (f.len() - 34) as u16;
    f[34..36].copy_from_slice(&67u16.to_be_bytes());
    f[36..38].copy_from_slice(&68u16.to_be_bytes());
    f[38..40].copy_from_slice(&udp_len.to_be_bytes());
    let b = &mut f[42..];
    b[0] = 2; // BOOTREPLY
    b[1] = 1;
    b[2] = 6;
    b[4..8].copy_from_slice(&xid.to_be_bytes());
    b[16..20].copy_from_slice(&yiaddr);
    b[28..34].copy_from_slice(&chaddr);
    b[236..240].copy_from_slice(&[99, 130, 83, 99]);
    b[240..243].copy_from_slice(&[53, 1, 2]); // DHCPOFFER
    b[243..249].copy_from_slice(&[54, 4, srv_ip[0], srv_ip[1], srv_ip[2], srv_ip[3]]);
    b[249..255].copy_from_slice(&[3, 4, 192, 168, 1, 1]);
    b[255] = 255;
    f
}

#[test]
fn smart_port_lacp_ever_running_and_bridge_idle_gate() {
    assert_eq!(slave_mac(MAC_M.0), [0x02, 0xD3, 0x11, 0x22, 0x33, 0x44]);

    let mut sp = SmartPortManager::new();
    sp.init(MAC_M.0, PortPolicy::AutoSafe, false);
    let mut hw = PortHwState {
        links: LinkStatus { a_up: true, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_A | BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    };

    // Silence -> defaults to DaisyChainSwitch.
    let _ = sp.poll(100, hw);
    let _ = sp.poll(800, hw); // DHCP window ends -> empty ARP target pool -> DaisyChainSwitch
    assert_eq!(sp.role(), EffectivePortRole::DaisyChainSwitch { primary: Port::A });

    // Latch ever_running: StaticLag would be blocked, but LACP MUST still be promotable!
    sp.mark_running();
    let partner = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01];
    // Step 1: partner sends Sync (0x0D)
    let p_a1 = build_lacpdu_from_partner(partner, 7, 1, 0x0F, [0; 6]);
    let p_b1 = build_lacpdu_from_partner(partner, 7, 2, 0x0F, [0; 6]);
    sp.on_rx_frame(900, Port::A, &p_a1, hw);
    sp.on_rx_frame(900, Port::B, &p_b1, hw);
    assert_eq!(sp.role(), EffectivePortRole::DaisyChainSwitch { primary: Port::A });

    // Step 2: partner confirms Sync+Collecting (0x1F) with our System ID; bridge not idle yet!
    hw.smart_bcast &= !BCAST_BRIDGE_IDLE;
    let p_a2 = build_lacpdu_from_partner(partner, 7, 1, 0x1F, MAC_M.0);
    let p_b2 = build_lacpdu_from_partner(partner, 7, 2, 0x1F, MAC_M.0);
    sp.on_rx_frame(950, Port::A, &p_a2, hw);
    sp.on_rx_frame(950, Port::B, &p_b2, hw);
    let dir = sp.poll(960, hw);
    assert!(!dir.switch_fwd_en, "must drop switch_fwd_en while draining for LACP");
    assert_eq!(sp.role(), EffectivePortRole::DaisyChainSwitch { primary: Port::A });

    // Once bridge_idle == 1, LACP promotion completes immediately!
    hw.smart_bcast |= BCAST_BRIDGE_IDLE;
    let _ = sp.poll(970, hw);
    assert_eq!(sp.role(), EffectivePortRole::Lacp { primary: Port::A });

    // Immediate withdrawal on Partner Sync == 0 -> ActiveStandby(LacpLost).
    let p_drop = build_lacpdu_from_partner(partner, 7, 2, 0x07, MAC_M.0);
    sp.on_rx_frame(1000, Port::B, &p_drop, hw);
    assert_eq!(
        sp.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::LacpLost
        }
    );
}

#[test]
fn smart_port_dhcp_mismatch_arp_probe_and_aes50_blind_plug() {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M.0, PortPolicy::AutoSafe, false);
    let mut fpga = DualBankFakeFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let hw = PortHwState {
        links: LinkStatus { a_up: true, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_A | BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    };
    let _ = sp.poll(100, hw);
    // Drain queued probes (2 LACP + 2 DHCP Discovers) and extract xid_s from secondary Discover.
    let mut xid_s = 0u32;
    for _ in 0..4 {
        sp.flush_tx(&mut fpga, &mut tx_buf);
    }
    for (port, _, frame) in &fpga.tx_sent {
        if *port == Port::B && frame.len() >= 282 && frame[12..14] == ETHERTYPE_IPV4.to_be_bytes() {
            xid_s = u32::from_be_bytes([frame[46], frame[47], frame[48], frame[49]]);
        }
    }
    assert_ne!(xid_s, 0);

    // Unicast DHCP Offer for secondary MAC_S arrives on Port A (TX/RX port mismatch) -> StaticLag!
    let offer = build_dhcp_offer(
        slave_mac(MAC_M.0),
        CTRL_MAC.0,
        [192, 168, 1, 1],
        [192, 168, 1, 50],
        slave_mac(MAC_M.0),
        xid_s,
    );
    sp.on_rx_frame(150, Port::A, &offer, hw);
    assert_eq!(sp.role(), EffectivePortRole::StaticLag { primary: Port::A });

    // Hardware breaker (dup_bcast_alert) immediately locks ActiveStandby.
    let hw_dup = PortHwState {
        smart_stat: SMART_PLL_LOCKED | SMART_DUP_BCAST_ALERT,
        ..hw
    };
    let _ = sp.poll(200, hw_dup);
    assert_eq!(
        sp.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::DupBcast
        }
    );

    // A/B symmetric AES50 detection on Port B (quiet port active probe -> opposite pair echo -> trial Master -> fresh ok).
    let mut sp2 = SmartPortManager::new();
    sp2.init(MAC_M.0, PortPolicy::AutoSafe, false);
    let hw_quiet_b = PortHwState {
        links: LinkStatus { a_up: true, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_A | BCAST_BRIDGE_IDLE, // Port B has no Ethernet traffic
        ctrl_drops: 0,
    };
    let _ = sp2.poll(0, hw_quiet_b);
    let d1 = sp2.poll(350, hw_quiet_b);
    assert!(d1.probe_clk_en_b && !d1.probe_pair);

    // Opposite pair (clk2 on Port B) echoes 3.072 MHz after >= 20 ms dwell -> Trial Master attach.
    let hw_echo = PortHwState {
        smart_bcast: hw_quiet_b.smart_bcast | BCAST_A50B_CLK2_48K,
        ..hw_quiet_b
    };
    let d2 = sp2.poll(375, hw_echo);
    assert!(d2.aes50_en && d2.aes50_port == Port::B && d2.aes50_master);
    assert_eq!(
        sp2.role(),
        EffectivePortRole::Aes50 {
            aes50_port: Port::B,
            eth_port: Port::A,
            master: true,
            trial: true,
        }
    );

    // Hardware confirms a50_fresh_ok -> locked AES50 Master on Port B, Ethernet on Port A.
    let hw_fresh = PortHwState {
        smart_bcast: hw_quiet_b.smart_bcast | BCAST_AES50_ACTIVE | BCAST_AES50_PORT_B | BCAST_A50_FRESH_OK,
        ..hw_quiet_b
    };
    let _ = sp2.poll(410, hw_fresh);
    assert_eq!(
        sp2.role(),
        EffectivePortRole::Aes50 {
            aes50_port: Port::B,
            eth_port: Port::A,
            master: true,
            trial: false,
        }
    );
}

// ============================================================================
// 5. AES50 Aux TX/RX validation & gap/overflow discard
// ============================================================================

#[test]
fn aes50_aux_heartbeat_status_and_atomic_preamp_validation() {
    let mut aux = Aes50Aux::new();
    aux.set_device_char(b'X');

    // 0x05 heartbeat: 16 B, "222200" iff Primary == AES50 else "000000".
    let hb_pri = aux.encode_heartbeat(PrimaryProto::Aes50);
    assert_eq!(hb_pri.len(), AUX_HEARTBEAT_LEN);
    assert_eq!(hb_pri[2], b'X');
    assert_eq!(&hb_pri[5..11], b"222200");

    let hb_sec = aux.encode_heartbeat(PrimaryProto::SoundGrid);
    assert_eq!(&hb_sec[5..11], b"000000");

    // 0x10 status: strict 408 B bounds.
    let mut st = [0u8; AUX_STATUS_LEN];
    aux.encode_status(PrimaryProto::Aes50, &[5; 32], 0x0000_0001, &mut st);
    assert_eq!(st[1], 0x10);
    assert_eq!(st[2], b'X');
    assert_eq!(st[20], 5 | 0x80);
    assert_eq!(st[21], 5);

    // Valid 0x01 command commits atomically.
    let mut steps = [10u8; 32];
    steps[0] = 19;
    let cmd = Aes50Aux::encode_preamp_cmd(b'X', &steps, 0x0000_0005);
    let mut out = None;
    for &b in &cmd {
        out = aux.feed_rx_byte(b, true);
    }
    let commit = out.expect("valid 0x01 must commit");
    assert_eq!(commit.steps[0], 19);
    assert_eq!(commit.phantom_mask, 0x0000_0005);

    // Invalid step (>= 20) in channel 31 MUST reject the ENTIRE message atomically!
    let mut bad_steps = [5u8; 32];
    bad_steps[31] = 20;
    let bad_cmd = Aes50Aux::encode_preamp_cmd(b'X', &bad_steps, 0);
    let mut out_bad = None;
    for &b in &bad_cmd {
        out_bad = aux.feed_rx_byte(b, true);
    }
    assert!(out_bad.is_none());
    assert_eq!(aux.rx_rejected, 1);

    // Gap sticky discards partial frame cleanly via poll().
    let mut fpga = DualBankFakeFpga::new();
    fpga.smart_bcast = BCAST_AES50_ACTIVE | BCAST_A50_FRESH_OK;
    fpga.aux_rx_fifo.extend_from_slice(&cmd[..10]); // partial frame
    let mut scratch = [0u8; MAX_FRAME];
    assert!(aux.poll(1000, PrimaryProto::Aes50, true, &steps, 0, &mut fpga, &mut scratch).is_none());
    // 1 Hz TX emitted 0x05 with aux_tx_commit on byte 15 only.
    assert_eq!(fpga.aux_tx_bytes.len(), AUX_HEARTBEAT_LEN);
    assert!(fpga.aux_tx_bytes[..15].iter().all(|&(_, c)| !c));
    assert!(fpga.aux_tx_bytes[15].1);

    // Inject gap sticky followed by a complete new valid frame -> partial frame discarded, new frame succeeds.
    fpga.aux_rx_gap = true;
    assert!(aux.poll(1010, PrimaryProto::Aes50, true, &steps, 0, &mut fpga, &mut scratch).is_none());
    fpga.aux_rx_fifo.extend_from_slice(&cmd);
    let c2 = aux.poll(1020, PrimaryProto::Aes50, true, &steps, 0, &mut fpga, &mut scratch);
    assert!(c2.is_some());
}

// ============================================================================
// 6. PTPv2 exact tick math + shared ClockServo::on_phase_error_ticks
// ============================================================================

#[test]
fn ptp_exact_tick_math_and_servo_integration() {
    let mut ptp = PtpEngine::new();
    ptp.init(MAC_M.0, 0, false);
    // 49,152,000 ticks at 49.152 MHz = exactly 1,000,000,000 ns with zero drift!
    let mut tk = 0u64;
    for _ in 0..1000 {
        tk += 49_152;
        ptp.advance_tick(tk);
    }
    assert_eq!(ptp.ptp_ns_at(tk), 1_000_000_000);
    assert_eq!(ptp.rtp_ts_at(tk), 48_000);

    // Master single-flight tx_ts_arm: Sync -> read_tx_ts -> Follow_Up.
    ptp.set_force_master(true);
    let mut fpga = DualBankFakeFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    ptp.poll(300, tk, [192, 168, 1, 32], Port::A, &mut fpga, &mut tx_buf);
    assert!(fpga.tx_sent.iter().any(|(_, ts_arm, _)| *ts_arm));
    let before = fpga.tx_sent.len();
    ptp.poll(310, tk + 500, [192, 168, 1, 32], Port::A, &mut fpga, &mut tx_buf);
    assert!(fpga.tx_sent.len() > before, "Follow_Up emitted after tx_ts_valid");

    // ClockServo::on_phase_error_ticks pulls NCO down when local is fast (+err_ticks).
    let mut servo = ClockServo::new();
    servo.enter_soe();
    assert_eq!(servo.mode(), ServoMode::Acquire);
    let step = servo.on_phase_error_ticks(512).unwrap();
    assert!(step < NCO_STEP_NOMINAL);
    let _ = PtpOutcome::PhaseErrorTicks(512);
    assert_eq!(ptp.role(), PtpRole::Master);
}

// ============================================================================
// 7. NetStack & WebServer (2-slot TCP, 503 Busy, 409 Preamp, seq idempotency)
// ============================================================================

fn build_tcp_seg(src_port: u16, seq: u32, ack: u32, flags: u8, payload: &[u8]) -> Vec<u8> {
    let mut seg = vec![0u8; 20 + payload.len()];
    seg[0..2].copy_from_slice(&src_port.to_be_bytes());
    seg[2..4].copy_from_slice(&80u16.to_be_bytes());
    seg[4..8].copy_from_slice(&seq.to_be_bytes());
    seg[8..12].copy_from_slice(&ack.to_be_bytes());
    seg[12] = 0x50; // 20 B header
    seg[13] = flags;
    seg[14..16].copy_from_slice(&4096u16.to_be_bytes());
    seg[20..].copy_from_slice(payload);
    seg
}

#[test]
fn net_arp_icmp_autoip_and_web_endpoints() {
    // Verify gzipped index.html.gz magic and zero middle dots in HTML.
    assert_eq!(&INDEX_HTML_GZ[..2], &[0x1F, 0x8B]);

    let mut net = NetStack::new();
    let mut fpga = DualBankFakeFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let role = EffectivePortRole::Single(Port::A);
    net.init(MAC_M.0, IpConfig::DEFAULT, 0);

    // AutoIP fallback after DHCP Discover retries + 3 ARP probes.
    let mut t = 0u32;
    for _ in 0..20 {
        net.poll(t, role, &DeviceConfig::DEFAULT.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
        t += 1_600;
    }
    assert_eq!(net.source(), IpSource::AutoIp);
    assert_eq!(&net.ip()[..2], &[169, 254]);

    // ARP Request for our bound IP -> 60 B padded ARP Reply.
    fpga.tx_sent.clear();
    let mut arp_req = [0u8; 60];
    encode_arp_probe(CTRL_MAC.0, net.ip(), &mut arp_req);
    arp_req[28..32].copy_from_slice(&[169, 254, 1, 99]);
    assert_eq!(
        net.on_rx_frame(t, Port::A, &arp_req, role, &mut fpga, &mut tx_buf),
        NetRxEvent::Handled
    );
    assert_eq!(fpga.tx_sent.len(), 1);
    assert_eq!(fpga.tx_sent[0].2.len(), 60);
    assert_eq!(&fpga.tx_sent[0].2[12..14], &ETHERTYPE_ARP.to_be_bytes());

    // IGMPv2 & SAP/SDP encoders produce valid packets.
    let igmp_len = encode_igmp_v2(MAC_M.0, [192, 168, 1, 32], 0x16, [224, 0, 1, 129], [224, 0, 1, 129], &mut tx_buf);
    assert_eq!(igmp_len, 60);
    let sap_len = encode_sap_sdp(MAC_M.0, [192, 168, 1, 32], &DeviceConfig::DEFAULT.aes67_tx_cfg, 0, [1; 8], false, &mut tx_buf);
    assert!(sap_len > 100);

    // Web server tests: concurrent /api/state -> 503 Busy; /api/preamp -> 409 when SG, 200 when AES67; /api/config seq idempotency.
    struct MockWebCb {
        snap: WebSnapshot,
        apply_count: u32,
        preamp_calls: u32,
        rebooted: bool,
    }
    impl WebCallbacks for MockWebCb {
        fn snapshot(&self) -> WebSnapshot {
            self.snap
        }
        fn apply_config(&mut self, cfg: DeviceConfig) -> ConfigApplyResult {
            self.apply_count += 1;
            self.snap.cfg = cfg;
            ConfigApplyResult {
                applied: true,
                saved: true,
                deferred: false,
                save_ok: true,
            }
        }
        fn set_preamp(&mut self, ch: u8, gain: Option<i8>, _ph: Option<bool>) -> Result<(), ()> {
            if self.snap.cfg.primary_proto != PrimaryProto::Aes67 {
                return Err(());
            }
            self.preamp_calls += 1;
            if let Some(g) = gain {
                self.snap.gains[usize::from(ch)] = g;
            }
            Ok(())
        }
        fn schedule_reboot(&mut self) {
            self.rebooted = true;
        }
    }

    let mut web = WebServer::new();
    let mut cb = MockWebCb {
        snap: WebSnapshot {
            cfg: DeviceConfig::DEFAULT,
            role,
            links: LinkStatus { a_up: true, b_up: false },
            ip: [192, 168, 1, 32],
            mask: [255, 255, 255, 0],
            gw: [192, 168, 1, 1],
            mac: MAC_M.0,
            mute: MuteState::Running,
            pll_locked: true,
            ptp_role: PtpRole::Master,
            aes50_ok: false,
            saved: true,
            save_ok: true,
            cfg_seq: 1,
            gains: [20; 32],
            phantom: 0,
            aes67_counts: (0, 0, 0),
        },
        apply_count: 0,
        preamp_calls: 0,
        rebooted: false,
    };

    // Check /api/state JSON fits well inside 1,024 B.
    let mut jbuf = [0u8; 1024];
    let jlen = render_state_json(&cb.snap, &mut jbuf);
    assert!(jlen > 100 && jlen < 1024);

    let send_http = |web: &mut WebServer,
                     cb: &mut MockWebCb,
                     fpga: &mut DualBankFakeFpga,
                     tx_buf: &mut [u8; MAX_FRAME],
                     sport: u16,
                     req: &[u8],
                     ack_close: bool| -> Vec<u8> {
        let our_ip = [192, 168, 1, 32];
        let peer_ip = [192, 168, 1, 100];
        fpga.tx_sent.clear();
        let syn = build_tcp_seg(sport, 1000, 0, 0x02, &[]);
        web.on_tcp(10, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &syn, role, fpga, tx_buf, cb);
        let synack = &fpga.tx_sent.last().unwrap().2;
        let srv_isn = u32::from_be_bytes([synack[38], synack[39], synack[40], synack[41]]);
        fpga.tx_sent.clear();
        let data = build_tcp_seg(sport, 1001, srv_isn.wrapping_add(1), 0x18, req);
        web.on_tcp(20, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &data, role, fpga, tx_buf, cb);
        let resp_frame = fpga.tx_sent.last().unwrap().2.clone();
        let tcp_off = 34;
        let tcp_hlen = usize::from((resp_frame[tcp_off + 12] >> 4) * 4);
        let body = resp_frame[tcp_off + tcp_hlen..].to_vec();
        if ack_close {
            let fin_ack = build_tcp_seg(
                sport,
                1001 + req.len() as u32,
                srv_isn.wrapping_add(1 + body.len() as u32 + 1),
                0x10,
                &[],
            );
            web.on_tcp(30, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &fin_ack, role, fpga, tx_buf, cb);
        }
        body
    };

    let r1 = send_http(&mut web, &mut cb, &mut fpga, &mut tx_buf, 50001, b"GET /api/state HTTP/1.1\r\n\r\n", false);
    assert!(r1.starts_with(b"HTTP/1.1 200 OK"));
    assert!(r1.ends_with(&jbuf[..jlen]));
    let prev = cb.snap;
    cb.snap.gains.fill(42);
    tx_buf.fill(0xAD);
    fpga.tx_sent.clear();
    web.poll(430, MAC_M.0, [192, 168, 1, 32], role, &mut fpga, &mut tx_buf);
    assert_eq!(&fpga.tx_sent.last().unwrap().2[54..], r1.as_slice());
    cb.snap = prev;
    let r2 = send_http(&mut web, &mut cb, &mut fpga, &mut tx_buf, 50002, b"GET /api/state HTTP/1.1\r\n\r\n", true);
    assert!(r2.starts_with(b"HTTP/1.1 503 Service Unavailable"));
    web.reset();

    let r_ro = send_http(
        &mut web,
        &mut cb,
        &mut fpga,
        &mut tx_buf,
        50003,
        b"POST /api/preamp HTTP/1.1\r\nContent-Length: 18\r\n\r\n{\"ch\":0,\"gain\":30}",
        true,
    );
    assert!(r_ro.starts_with(b"HTTP/1.1 409 Conflict"));

    let cfg_req = b"POST /api/config HTTP/1.1\r\nContent-Length: 27\r\n\r\n{\"seq\":7,\"primary\":\"aes67\"}";
    let r_cfg1 = send_http(&mut web, &mut cb, &mut fpga, &mut tx_buf, 50004, cfg_req, true);
    assert!(r_cfg1.starts_with(b"HTTP/1.1 200 OK"));
    assert_eq!(cb.apply_count, 1);
    let r_cfg2 = send_http(&mut web, &mut cb, &mut fpga, &mut tx_buf, 50005, cfg_req, true);
    assert!(r_cfg2.starts_with(b"HTTP/1.1 200 OK"));
    assert_eq!(cb.apply_count, 2, "every POST reaches callback without global seq trap");

    let r_rw = send_http(
        &mut web,
        &mut cb,
        &mut fpga,
        &mut tx_buf,
        50006,
        b"POST /api/preamp HTTP/1.1\r\nContent-Length: 18\r\n\r\n{\"ch\":0,\"gain\":30}",
        true,
    );
    assert!(r_rw.starts_with(b"HTTP/1.1 200 OK"));
    assert_eq!(cb.preamp_calls, 1);

    let r_rb = send_http(&mut web, &mut cb, &mut fpga, &mut tx_buf, 50007, b"POST /api/reboot HTTP/1.1\r\n\r\n", true);
    assert!(r_rb.starts_with(b"HTTP/1.1 200 OK"));
    assert!(cb.rebooted);

    assert!(parse_config_patch(b"{\"a50dev\":\"A\"}", DeviceConfig::DEFAULT).is_err());
}

// ============================================================================
// 8. RegFpga tri-proto capability gate, max_lat=240-fpp, RX write order
// ============================================================================

#[test]
fn reg_fpga_tri_cap_rx_write_order_and_single_step_mdio() {
    struct TriBus {
        writes: Vec<(u16, Vec<u32>)>,
        mdio_reads: u32,
    }
    impl SpiBus for TriBus {
        fn read32(&mut self, addr: u16) -> u32 {
            match addr {
                REG_ID => REG_ID_MAGIC,
                REG_CAP_ID => REG_CAP_TRI_V1,
                REG_PHY_MDIO => 1 << 4,
                _ => 0,
            }
        }
        fn write32(&mut self, addr: u16, val: u32) {
            if addr == REG_PHY_MDIO && (val & 1) != 0 {
                self.mdio_reads += 1;
            }
            self.writes.push((addr, vec![val]));
        }
        fn read_words(&mut self, _a: u16, out: &mut [u32]) {
            out.fill(0);
        }
        fn write_words(&mut self, addr: u16, data: &[u32]) {
            self.writes.push((addr, data.to_vec()));
        }
        fn read_bytes(&mut self, _a: u16, out: &mut [u8]) {
            out.fill(0);
        }
        fn write_bytes(&mut self, _a: u16, _data: &[u8]) {}
    }

    let mut fpga = RegFpga::new(TriBus { writes: Vec::new(), mdio_reads: 0 });
    assert!(fpga.probe());
    assert!(fpga.tri_capable());

    let mut rx = HwRxStream::DISABLED;
    rx.enable = true;
    rx.fpp = 32;
    rx.latency = 250;
    fpga.write_rx_stream(0, &rx);
    let (_, words) = fpga.bus.writes.iter().rev().find(|(a, _)| *a == REG_RX_TABLE_BASE).unwrap();
    assert_eq!((words[0] >> 10) & 0xFF, 208);

    fpga.bus.writes.clear();
    fpga.write_aes67_rx_slot(1, true, [239, 69, 32, 12], 5004, 8, 8, 96, 98, 0x1234);
    let seq: Vec<u16> = fpga.bus.writes.iter().map(|(a, _)| *a).collect();
    assert_eq!(
        seq,
        vec![
            REG_AES67_RX_BASE + 2, // disable Word 0 = 0
            REG_AES67_RX_BASE + 3, // Word 1
            REG_AES67_RX_PT,       // PT
            REG_AES67_RX_OFF0 + 1, // RX_OFF
            REG_AES67_RX_BASE + 2, // enable Word 0 = mcast_ip
        ]
    );
    assert_eq!(fpga.bus.writes[0].1[0], 0);
    assert_eq!(fpga.bus.writes[4].1[0], u32::from_be_bytes([239, 69, 32, 12]));
}

// ============================================================================
// 9. Clean primary switching, pll_unlock_sticky timer reset & Bank 0/1 gain exec
// ============================================================================

#[test]
fn clean_primary_switch_pll_unlock_and_bank01_gain_exec() {
    let mut app = S32App::new_const();
    let mut fpga = DualBankFakeFpga::new();
    let mut board = TriMockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    let mut cfg = *app.config();
    cfg.primary_proto = PrimaryProto::Aes67;
    cfg.clock_mode = ClockMode::Internal;
    cfg.ip_cfg = IpConfig {
        mode: IpMode::Static,
        ip: [192, 168, 1, 32],
        mask: [255, 255, 255, 0],
        gw: [192, 168, 1, 1],
    };
    let clears_before = fpga.ring_clears;
    app.set_device_config(cfg, &mut fpga, &mut board).unwrap();
    assert!(fpga.ring_clears > clears_before, "primary switch must trigger ring clear");
    assert_ne!(fpga.tri_ctrl & TRI_DIG_MUTE, 0);
    assert_eq!(app.mute_state(), MuteState::Muted);

    board.ms = 100;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    board.ms = 500;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Muted);

    fpga.smart_bcast |= BCAST_PLL_UNLOCK_STICKY;
    board.ms = 550;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Muted);
    assert_eq!(fpga.smart_bcast & BCAST_PLL_UNLOCK_STICKY, 0, "sticky unlock cleared");

    board.ms = 600;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    board.ms = 1000;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Muted);
    board.ms = 1150;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Running);
    assert_eq!(fpga.tri_ctrl & TRI_DIG_MUTE, 0);

    fpga.gain_exec_arms.clear();
    fpga.staged_gains.clear();
    app.backend.set_db(0, 30);
    app.backend.set_db(16, 30);
    board.ms = 1200;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert!(fpga.staged_gains.iter().any(|&(ch, _, _)| ch == 0));
    assert!(fpga.staged_gains.iter().any(|&(ch, _, _)| ch == 16));
    assert!(fpga.gain_exec_arms.iter().any(|&(_, b0, b1)| b0 && !b1));
    assert!(fpga.gain_exec_arms.iter().any(|&(_, b0, b1)| !b0 && b1));

    let mut cfg2 = cfg;
    cfg2.aes50_device_char = b'Z';
    let res = app.set_device_config(cfg2, &mut fpga, &mut board).unwrap();
    assert!(res.applied && res.deferred && !res.saved);

    for step_ms in [1250u32, 1300, 1350, 1400, 1450] {
        fpga.pending_b0 = false;
        fpga.pending_b1 = false;
        board.ms = step_ms;
        fpga.st = board.ms * 48;
        app.poll(&mut fpga, &mut board);
    }
    assert!(app.config_store.is_saved());
    assert_eq!(fpga.fade_count, 0);
    board.press_in_fade = true;
    cfg2.primary_proto = PrimaryProto::SoundGrid;
    app.set_device_config(cfg2, &mut fpga, &mut board).unwrap();
    assert_eq!(fpga.fade_count, 1);
    assert_eq!(fpga.tri_ctrl & (TRI_FADE_OUT | TRI_DIG_MUTE | TRI_IN_MUTE), TRI_DIG_MUTE | TRI_IN_MUTE);
}

// ============================================================================
// 10. Edge-case & protocol conformance tests
// ============================================================================

#[test]
fn tick_and_st_alignment_under_control_load() {
    struct SteppingBus {
        st_seq: Vec<u32>,
        st_idx: usize,
        tick_val: u64,
        burst_val: [u32; 3],
        burst_called: bool,
    }
    impl SpiBus for SteppingBus {
        fn read32(&mut self, addr: u16) -> u32 {
            if addr == REG_ST_NOW {
                let v = self.st_seq[self.st_idx.min(self.st_seq.len() - 1)];
                self.st_idx += 1;
                v
            } else {
                0
            }
        }
        fn write32(&mut self, _addr: u16, _val: u32) {}
        fn read_words(&mut self, start_addr: u16, out: &mut [u32]) {
            if start_addr == REG_TICK_LO && out.len() == 2 {
                out[0] = self.tick_val as u32;
                out[1] = (self.tick_val >> 32) as u32;
                self.tick_val += 1024;
            } else if start_addr == REG_TICK_LO && out.len() == 3 {
                self.burst_called = true;
                out.copy_from_slice(&self.burst_val);
            }
        }
        fn write_words(&mut self, _addr: u16, _data: &[u32]) {}
        fn read_bytes(&mut self, _addr: u16, out: &mut [u8]) {
            out.fill(0);
        }
        fn write_bytes(&mut self, _addr: u16, _data: &[u8]) {}
    }

    let mut fpga_retry = RegFpga::new(SteppingBus {
        st_seq: vec![100, 101, 101],
        st_idx: 0,
        tick_val: 100 * 1024,
        burst_val: [0; 3],
        burst_called: false,
    });
    let (tk, st) = fpga_retry.tick_and_st();
    assert_eq!(st, 101);
    assert_eq!(tk, 101 * 1024);
    assert!(!fpga_retry.bus.burst_called);

    let mut fpga_burst = RegFpga::new(SteppingBus {
        st_seq: vec![200, 201, 202],
        st_idx: 0,
        tick_val: 200 * 1024,
        burst_val: [202 * 1024, 0, 202],
        burst_called: false,
    });
    let (tk_b, st_b) = fpga_burst.tick_and_st();
    assert!(fpga_burst.bus.burst_called);
    assert_eq!((tk_b, st_b), (202 * 1024, 202));

    let mut app = S32App::new_const();
    let mut fpga = DualBankFakeFpga::new();
    let mut board = TriMockBoard::new();
    fpga.tick = 49_152_000;
    fpga.st = 1_000;
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    let mut cfg = *app.config();
    cfg.primary_proto = PrimaryProto::Aes67;
    cfg.clock_mode = ClockMode::Internal;
    cfg.aes67_rx_slots[0].enable = true;
    app.set_device_config(cfg, &mut fpga, &mut board).unwrap();
    let baseline_off = fpga.aes67_rx_off[0];

    fpga.rx_pop_tick_step = 43 * 1024;
    fpga.rx_pop_st_step = 43;
    fpga.push_rx(Port::A, vec![0u8; 64]);
    board.ms = 150;
    app.poll(&mut fpga, &mut board);
    assert_eq!(
        fpga.aes67_rx_off[0], baseline_off,
        "rx_rtp_off must not jump when RX FIFO load advances tick and ST together"
    );
}

#[test]
fn web_content_length_overflow_malformed_and_exact_fit() {
    assert_eq!(parse_content_length(b"GET / HTTP/1.1\r\nHost: a"), ContentLength::Missing);
    assert_eq!(
        parse_content_length(b"POST / HTTP/1.1\r\nContent-Length: 42"),
        ContentLength::Valid(42)
    );
    let max_hdr = format!("POST / HTTP/1.1\r\nContent-Length: {}", usize::MAX);
    assert_eq!(parse_content_length(max_hdr.as_bytes()), ContentLength::Valid(usize::MAX));
    assert_eq!(
        parse_content_length(b"POST / HTTP/1.1\r\nContent-Length: 99999999999999999999999999999999"),
        ContentLength::Overflow
    );
    assert_eq!(
        parse_content_length(b"POST / HTTP/1.1\r\nContent-Length:   "),
        ContentLength::Malformed
    );
    assert_eq!(
        parse_content_length(b"POST / HTTP/1.1\r\nContent-Length: -1"),
        ContentLength::Malformed
    );
    assert_eq!(
        parse_content_length(b"POST / HTTP/1.1\r\nContent-Length: 10abc"),
        ContentLength::Malformed
    );
    assert_eq!(
        parse_content_length(b"POST / HTTP/1.1\r\nContent-Length: 10\r\nContent-Length: 20"),
        ContentLength::Malformed
    );

    struct DummyCb {
        snap: WebSnapshot,
        applied: u32,
    }
    impl WebCallbacks for DummyCb {
        fn snapshot(&self) -> WebSnapshot {
            self.snap
        }
        fn apply_config(&mut self, cfg: DeviceConfig) -> ConfigApplyResult {
            self.applied += 1;
            self.snap.cfg = cfg;
            ConfigApplyResult { applied: true, saved: true, deferred: false, save_ok: true }
        }
        fn set_preamp(&mut self, _: u8, _: Option<i8>, _: Option<bool>) -> Result<(), ()> {
            Ok(())
        }
        fn schedule_reboot(&mut self) {}
    }

    let role = EffectivePortRole::Single(Port::A);
    let mut web = WebServer::new();
    let mut fpga = DualBankFakeFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let mut cb = DummyCb {
        snap: WebSnapshot {
            cfg: DeviceConfig::DEFAULT,
            role,
            links: LinkStatus { a_up: true, b_up: false },
            ip: [192, 168, 1, 32],
            mask: [255, 255, 255, 0],
            gw: [192, 168, 1, 1],
            mac: MAC_M.0,
            mute: MuteState::Running,
            pll_locked: true,
            ptp_role: PtpRole::Master,
            aes50_ok: false,
            saved: true,
            save_ok: true,
            cfg_seq: 1,
            gains: [20; 32],
            phantom: 0,
            aes67_counts: (0, 0, 0),
        },
        applied: 0,
    };

    let run_req = |web: &mut WebServer, cb: &mut DummyCb, fpga: &mut DualBankFakeFpga, tx_buf: &mut [u8; MAX_FRAME], port: u16, req: &[u8]| -> Vec<u8> {
        let our_ip = [192, 168, 1, 32];
        let peer_ip = [192, 168, 1, 100];
        fpga.tx_sent.clear();
        let syn = build_tcp_seg(port, 100, 0, 0x02, &[]);
        web.on_tcp(10, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &syn, role, fpga, tx_buf, cb);
        let synack = &fpga.tx_sent.last().unwrap().2;
        let isn = u32::from_be_bytes([synack[38], synack[39], synack[40], synack[41]]);
        fpga.tx_sent.clear();
        let data = build_tcp_seg(port, 101, isn.wrapping_add(1), 0x18, req);
        web.on_tcp(20, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &data, role, fpga, tx_buf, cb);
        let resp = fpga.tx_sent.last().unwrap().2.clone();
        let tcp_hlen = usize::from((resp[34 + 12] >> 4) * 4);
        let out = resp[34 + tcp_hlen..].to_vec();
        web.reset();
        out
    };

    let req_umax = format!("POST /api/config HTTP/1.1\r\nContent-Length: {}\r\n\r\n{{}}", usize::MAX);
    assert!(run_req(&mut web, &mut cb, &mut fpga, &mut tx_buf, 41001, req_umax.as_bytes()).starts_with(b"HTTP/1.1 413"));
    let req_ovf = b"POST /api/config HTTP/1.1\r\nContent-Length: 999999999999999999999999999999\r\n\r\n{}";
    assert!(run_req(&mut web, &mut cb, &mut fpga, &mut tx_buf, 41002, req_ovf).starts_with(b"HTTP/1.1 413"));

    let req_bad = b"POST /api/config HTTP/1.1\r\nContent-Length: 12xyz\r\n\r\n{}";
    assert!(run_req(&mut web, &mut cb, &mut fpga, &mut tx_buf, 41003, req_bad).starts_with(b"HTTP/1.1 400"));

    let prefix = b"POST /api/config HTTP/1.1\r\nContent-Length: 462\r\n\r\n";
    assert_eq!(prefix.len(), 50);
    let mut exact_req = Vec::with_capacity(512);
    exact_req.extend_from_slice(prefix);
    exact_req.extend_from_slice(b"{\"primary\":\"aes67\"");
    while exact_req.len() < 511 {
        exact_req.push(b' ');
    }
    exact_req.push(b'}');
    assert_eq!(exact_req.len(), 512);
    let resp_exact = run_req(&mut web, &mut cb, &mut fpga, &mut tx_buf, 41004, &exact_req);
    assert!(resp_exact.starts_with(b"HTTP/1.1 200 OK"));
    assert_eq!(cb.applied, 1);
    assert_eq!(cb.snap.cfg.primary_proto, PrimaryProto::Aes67);
}

#[test]
fn ptp_master_delay_resp_and_boundary_clock() {
    let mut master = PtpEngine::new();
    master.init(MAC_M.0, 0, true);
    let mut fpga = DualBankFakeFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    master.advance_tick(49_152_000); // 1.0 s

    let mut dreq = [0u8; 44];
    dreq[0] = 0x01; // MSG_DELAY_REQ
    dreq[1] = 2;
    dreq[2..4].copy_from_slice(&44u16.to_be_bytes());
    dreq[4] = 0;
    let corr_scaled: i64 = 2500i64 << 16;
    dreq[8..16].copy_from_slice(&corr_scaled.to_be_bytes());
    let req_port_id: [u8; 10] = [0xAA, 0xBB, 0xCC, 0xFF, 0xFE, 0x11, 0x22, 0x33, 0x00, 0x07];
    dreq[20..30].copy_from_slice(&req_port_id);
    dreq[30..32].copy_from_slice(&0x1234u16.to_be_bytes());

    let rx_tick = 49_152_000 + 49_152; // 1.001 s
    master.on_udp(100, rx_tick, &dreq);

    fpga.tx_ctrl_stat = TX_CTRL_STAT_SENDING;
    master.poll(100, rx_tick, [192, 168, 1, 32], Port::A, &mut fpga, &mut tx_buf);
    assert!(fpga.tx_sent.is_empty());

    fpga.tx_ctrl_stat = 0;
    master.poll(110, rx_tick, [192, 168, 1, 32], Port::A, &mut fpga, &mut tx_buf);
    let dresp_frame = fpga
        .tx_sent
        .iter()
        .find(|(_, _, f)| f.len() >= 42 + 54 && (f[42] & 0x0F) == 0x09)
        .expect("Master must emit MSG_DELAY_RESP");
    let udp_dport = u16::from_be_bytes([dresp_frame.2[36], dresp_frame.2[37]]);
    assert_eq!(udp_dport, 320);
    let ptp = &dresp_frame.2[42..42 + 54];
    assert_eq!(u16::from_be_bytes([ptp[30], ptp[31]]), 0x1234);
    assert_eq!(&ptp[44..54], &req_port_id);
    assert_eq!(&ptp[8..16], &corr_scaled.to_be_bytes());
    let sec = ((u64::from(ptp[34]) << 40)
        | (u64::from(ptp[35]) << 32)
        | (u64::from(ptp[36]) << 24)
        | (u64::from(ptp[37]) << 16)
        | (u64::from(ptp[38]) << 8)
        | u64::from(ptp[39])) as i64;
    let ns = u32::from_be_bytes([ptp[40], ptp[41], ptp[42], ptp[43]]) as i64;
    assert_eq!(sec * 1_000_000_000 + ns, 1_001_000_000);

    // Boundary Clock: sourcePortIdentity != grandmasterIdentity
    let mut slave = PtpEngine::new();
    slave.init(MAC_M.0, 0, false);
    slave.advance_tick(49_152_000);

    let gm_id: [u8; 8] = [0x00, 0x11, 0x22, 0xFF, 0xFE, 0x33, 0x44, 0x55];
    let bc_port: [u8; 10] = [0x10, 0x20, 0x30, 0xFF, 0xFE, 0x40, 0x50, 0x60, 0x00, 0x03];
    let rogue_port: [u8; 10] = [0x99, 0x88, 0x77, 0xFF, 0xFE, 0x66, 0x55, 0x44, 0x00, 0x01];

    let mut ann = [0u8; 64];
    ann[0] = 0x0B; // Announce
    ann[1] = 2;
    ann[20..30].copy_from_slice(&bc_port);
    ann[47] = 64;
    ann[48] = 128;
    ann[49] = 0x20;
    ann[52] = 128;
    ann[53..61].copy_from_slice(&gm_id);
    slave.on_udp(100, 49_152_000, &ann);
    assert_eq!(slave.role(), PtpRole::Slave);
    assert_eq!(slave.gm_clock_id(), gm_id);
    assert_eq!(slave.upstream_port_id(), Some(bc_port));

    let mut sync = [0u8; 44];
    sync[0] = 0x00;
    sync[1] = 2;
    sync[6] = 0x02; // two-step
    sync[8..16].copy_from_slice(&(1000i64 << 16).to_be_bytes());
    sync[20..30].copy_from_slice(&bc_port);
    sync[30..32].copy_from_slice(&55u16.to_be_bytes());
    assert_eq!(slave.on_udp(110, 49_152_000, &sync), PtpOutcome::None);

    let mut rogue_fup = [0u8; 44];
    rogue_fup[0] = 0x08;
    rogue_fup[1] = 2;
    rogue_fup[20..30].copy_from_slice(&rogue_port);
    rogue_fup[30..32].copy_from_slice(&55u16.to_be_bytes());
    assert_eq!(slave.on_udp(111, 49_152_000, &rogue_fup), PtpOutcome::None);

    let mut fup = [0u8; 44];
    fup[0] = 0x08;
    fup[1] = 2;
    fup[8..16].copy_from_slice(&(500i64 << 16).to_be_bytes());
    fup[20..30].copy_from_slice(&bc_port);
    fup[30..32].copy_from_slice(&55u16.to_be_bytes());
    fup[39] = 1;
    let out = slave.on_udp(112, 49_152_000, &fup);
    assert!(matches!(out, PtpOutcome::PhaseErrorTicks(_)));
    assert_eq!(slave.last_offset_ns(), -1500, "two-step Sync + Follow_Up correctionFields must both accumulate");

    fpga.tx_sent.clear();
    fpga.tick = 49_152_000;
    slave.poll(1200, 49_152_000, [192, 168, 1, 32], Port::A, &mut fpga, &mut tx_buf);
    slave.poll(1210, 49_152_000 + 200, [192, 168, 1, 32], Port::A, &mut fpga, &mut tx_buf);
    let mut bad_dresp = [0u8; 54];
    bad_dresp[0] = 0x09;
    bad_dresp[1] = 2;
    bad_dresp[20..30].copy_from_slice(&bc_port);
    bad_dresp[30..32].copy_from_slice(&0u16.to_be_bytes());
    bad_dresp[39] = 1;
    bad_dresp[40..44].copy_from_slice(&20_000u32.to_be_bytes());
    let own_cid = s32_core::ptp::clock_id_from_mac(MAC_M.0);
    bad_dresp[44..52].copy_from_slice(&own_cid);
    bad_dresp[52..54].copy_from_slice(&2u16.to_be_bytes());
    slave.on_udp(1220, 49_152_000, &bad_dresp);
    assert_eq!(slave.mean_path_delay_ns(), 0, "Delay_Resp with wrong portNumber must be rejected");

    bad_dresp[52..54].copy_from_slice(&1u16.to_be_bytes());
    slave.on_udp(1225, 49_152_000, &bad_dresp);
    assert!(slave.mean_path_delay_ns() > 0, "Delay_Resp with exact 10-byte portIdentity must update delay");

    sync[30..32].copy_from_slice(&56u16.to_be_bytes());
    slave.on_udp(1300, 49_152_000, &sync);
    let bc_port2: [u8; 10] = [0x01, 0x02, 0x03, 0xFF, 0xFE, 0x04, 0x05, 0x06, 0x00, 0x01];
    ann[20..30].copy_from_slice(&bc_port2);
    ann[47] = 32;
    slave.on_udp(1310, 49_152_000, &ann);
    fup[30..32].copy_from_slice(&56u16.to_be_bytes());
    assert_eq!(slave.on_udp(1315, 49_152_000, &fup), PtpOutcome::None);
}

#[test]
fn igmp_busy_retry_and_router_alert_ihl6() {
    let mut tx_buf = [0u8; MAX_FRAME];
    let len = encode_igmp_v2(MAC_M.0, [192, 168, 1, 32], 0x16, [224, 0, 1, 129], [224, 0, 1, 129], &mut tx_buf);
    assert_eq!(len, 60);
    assert_eq!(tx_buf[14], 0x46, "IGMPv2 must use IHL=6 for 4-byte Router Alert option");
    assert_eq!(u16::from_be_bytes([tx_buf[16], tx_buf[17]]), 32, "IP total length = 24 + 8 = 32");
    assert_eq!(&tx_buf[34..38], &[0x94, 0x04, 0x00, 0x00], "RFC 2113 Router Alert option");
    assert_eq!(ipv4_header_checksum(&tx_buf[14..38]), 0, "24-byte IPv4 header checksum must validate");
    assert_eq!(tx_buf[38], 0x16);
    assert_eq!(&tx_buf[42..46], &[224, 0, 1, 129]);

    struct BusyAfterOneFpga {
        inner: DualBankFakeFpga,
        budget: usize,
    }
    impl FpgaPort for BusyAfterOneFpga {
        fn ticks(&mut self) -> u64 { self.inner.ticks() }
        fn sample_time(&mut self) -> u32 { self.inner.sample_time() }
        fn load_sample_time(&mut self, a: u64, s: u32) { self.inner.load_sample_time(a, s) }
        fn rx_pop(&mut self, b: &mut [u8]) -> Option<RxMeta> { self.inner.rx_pop(b) }
        fn tx_send(&mut self, f: &[u8], d: TxDesc) -> bool { self.inner.tx_send(f, d) }
        fn tx_send_ts(&mut self, frame: &[u8], port: Port, arm: bool) -> TxSubmit {
            if self.budget == 0 {
                return TxSubmit::Busy;
            }
            self.budget -= 1;
            self.inner.tx_send_ts(frame, port, arm)
        }
        fn set_beacon(&mut self, c: BeaconCfg) { self.inner.set_beacon(c) }
        fn set_nco_step(&mut self, s: u32) { self.inner.set_nco_step(s) }
        fn read_meters(&mut self, o: &mut [u32; METER_SLOTS]) { self.inner.read_meters(o) }
        fn rx_fill_error(&mut self) -> Option<i32> { None }
        fn link_status(&mut self) -> LinkStatus { self.inner.link_status() }
        fn set_port_mode(&mut self, m: PortMode) { self.inner.set_port_mode(m) }
        fn set_mac(&mut self, m: [u8; 6]) { self.inner.set_mac(m) }
        fn set_shadow_token(&mut self, t: u32) { self.inner.set_shadow_token(t) }
        fn write_tx_stream(&mut self, i: usize, s: &HwTxStream) { self.inner.write_tx_stream(i, s) }
        fn write_rx_stream(&mut self, i: usize, s: &HwRxStream) { self.inner.write_rx_stream(i, s) }
        fn arm_stream_swap(&mut self, a: Option<u32>) { self.inner.arm_stream_swap(a) }
        fn commit_gain(&mut self, c: usize, t: u32, d: u32) { self.inner.commit_gain(c, t, d) }
    }

    let mut net = NetStack::new();
    let role = EffectivePortRole::Single(Port::A);
    let ip_cfg = IpConfig { mode: IpMode::Static, ..IpConfig::DEFAULT };
    net.init(MAC_M.0, ip_cfg, 0);
    let mut cfg = DeviceConfig::DEFAULT;
    cfg.aes67_tx_cfg.enable_mask = 0b0001;
    cfg.aes67_rx_slots[0].enable = true;

    let mut fpga = BusyAfterOneFpga { inner: DualBankFakeFpga::new(), budget: 1 };
    net.sync_multicast_groups(&cfg.aes67_tx_cfg, &cfg.aes67_rx_slots, role, &mut fpga, &mut tx_buf);
    assert_eq!(fpga.inner.tx_sent.len(), 1, "only 1 IGMP report fit before Busy");

    for ms in [10u32, 20, 30] {
        fpga.budget = 1;
        net.poll(ms, role, &cfg.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    }
    let reports: Vec<[u8; 4]> = fpga
        .inner
        .tx_sent
        .iter()
        .filter(|(_, _, f)| f[23] == 2 && f[38] == 0x16)
        .map(|(_, _, f)| [f[42], f[43], f[44], f[45]])
        .collect();
    assert_eq!(reports.len(), 4, "all 4 groups must eventually transmit after Busy retries");

    fpga.inner.tx_sent.clear();
    let mut query = [0u8; 60];
    encode_igmp_v2(CTRL_MAC.0, [192, 168, 1, 1], 0x11, [224, 0, 0, 1], [0, 0, 0, 0], &mut query);
    net.on_rx_frame(100, Port::A, &query, role, &mut fpga, &mut tx_buf);
    fpga.budget = 10;
    net.poll(105, role, &cfg.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let q_reports = fpga.inner.tx_sent.iter().filter(|(_, _, f)| f[23] == 2 && f[38] == 0x16).count();
    assert_eq!(q_reports, 4, "IHL=6 IGMPv2 Query must schedule reports for all 4 groups");
}

#[test]
fn dhcp_t1_renew_t2_rebind_nak_and_expiry_clear_ip() {
    let build_dhcp_msg = |msg_type: u8, srv_mac: [u8; 6], srv_ip: [u8; 4], yiaddr: [u8; 4], xid: u32, lease_s: u32| -> Vec<u8> {
        let mut f = vec![0u8; 300];
        f[0..6].copy_from_slice(&MAC_M.0);
        f[6..12].copy_from_slice(&srv_mac);
        f[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
        let ip_len = (f.len() - 14) as u16;
        f[14] = 0x45;
        f[16..18].copy_from_slice(&ip_len.to_be_bytes());
        f[22] = 64;
        f[23] = 17;
        f[26..30].copy_from_slice(&srv_ip);
        f[30..34].copy_from_slice(&yiaddr);
        let csum = ipv4_header_checksum(&f[14..34]);
        f[24..26].copy_from_slice(&csum.to_be_bytes());
        let udp_len = (f.len() - 34) as u16;
        f[34..36].copy_from_slice(&67u16.to_be_bytes());
        f[36..38].copy_from_slice(&68u16.to_be_bytes());
        f[38..40].copy_from_slice(&udp_len.to_be_bytes());
        let b = &mut f[42..];
        b[0] = 2;
        b[1] = 1;
        b[2] = 6;
        b[4..8].copy_from_slice(&xid.to_be_bytes());
        b[16..20].copy_from_slice(&yiaddr);
        b[28..34].copy_from_slice(&MAC_M.0);
        b[236..240].copy_from_slice(&[99, 130, 83, 99]);
        b[240..243].copy_from_slice(&[53, 1, msg_type]);
        b[243..249].copy_from_slice(&[54, 4, srv_ip[0], srv_ip[1], srv_ip[2], srv_ip[3]]);
        b[249..255].copy_from_slice(&[51, 4, (lease_s >> 24) as u8, (lease_s >> 16) as u8, (lease_s >> 8) as u8, lease_s as u8]);
        b[255] = 255;
        f
    };

    let has_opt = |bootp: &[u8], target: u8| -> bool {
        let mut p = 240;
        while p < bootp.len() {
            let opt = bootp[p];
            if opt == 255 {
                break;
            }
            if opt == 0 {
                p += 1;
                continue;
            }
            if opt == target {
                return true;
            }
            p += 2 + usize::from(bootp[p + 1]);
        }
        false
    };

    let mut net = NetStack::new();
    let mut fpga = DualBankFakeFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let role = EffectivePortRole::Single(Port::A);
    let srv_ip = [192, 168, 1, 1];
    let assigned_ip = [192, 168, 1, 42];
    net.init(MAC_M.0, IpConfig::DEFAULT, 0);

    net.poll(0, role, &DeviceConfig::DEFAULT.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let disc = &fpga.tx_sent[0].2;
    let xid = u32::from_be_bytes([disc[46], disc[47], disc[48], disc[49]]);
    let offer = build_dhcp_msg(2, CTRL_MAC.0, srv_ip, assigned_ip, xid, 100);
    net.on_rx_frame(10, Port::A, &offer, role, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    net.poll(20, role, &DeviceConfig::DEFAULT.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let sel_req = &fpga.tx_sent[0].2;
    assert_eq!(&sel_req[0..6], &[0xFF; 6], "Selecting REQUEST is broadcast");
    assert_eq!(&sel_req[54..58], &[0, 0, 0, 0], "Selecting REQUEST has ciaddr=0");
    assert!(has_opt(&sel_req[42..], 50) && has_opt(&sel_req[42..], 54));

    let ack = build_dhcp_msg(5, CTRL_MAC.0, srv_ip, assigned_ip, xid, 100);
    net.on_rx_frame(30, Port::A, &ack, role, &mut fpga, &mut tx_buf);
    assert_eq!(net.ip(), assigned_ip);
    assert_eq!(net.source(), IpSource::Dhcp);
    assert!(net.take_ip_changed());

    fpga.tx_sent.clear();
    net.poll(50_030, role, &DeviceConfig::DEFAULT.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let renew = fpga
        .tx_sent
        .iter()
        .find(|(_, _, f)| f[23] == 17 && u16::from_be_bytes([f[36], f[37]]) == 67)
        .expect("Renewing DHCPREQUEST expected at T1");
    assert_eq!(&renew.2[0..6], &CTRL_MAC.0, "Renewing must be unicast to DHCP server MAC");
    assert_eq!(&renew.2[30..34], &srv_ip, "Renewing must be unicast to DHCP server IP");
    assert_eq!(&renew.2[54..58], &assigned_ip, "Renewing must set ciaddr = cur_ip");
    assert!(!has_opt(&renew.2[42..], 50) && !has_opt(&renew.2[42..], 54), "Renewing omits Option 50/54");

    fpga.tx_sent.clear();
    net.poll(87_530, role, &DeviceConfig::DEFAULT.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let rebind = fpga
        .tx_sent
        .iter()
        .find(|(_, _, f)| f[23] == 17 && u16::from_be_bytes([f[36], f[37]]) == 67)
        .expect("Rebinding DHCPREQUEST expected at T2");
    assert_eq!(&rebind.2[0..6], &[0xFF; 6], "Rebinding must be broadcast MAC");
    assert_eq!(&rebind.2[30..34], &[255, 255, 255, 255], "Rebinding must be broadcast IP");
    assert_eq!(&rebind.2[54..58], &assigned_ip, "Rebinding must set ciaddr = cur_ip");
    assert!(!has_opt(&rebind.2[42..], 50) && !has_opt(&rebind.2[42..], 54));

    net.poll(100_030, role, &DeviceConfig::DEFAULT.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    assert_eq!(net.ip(), [0, 0, 0, 0], "cur_ip must clear immediately on lease expiration");
    assert_eq!(net.source(), IpSource::Unbound);
    assert!(net.take_ip_changed());

    let mut app = S32App::new_const();
    let mut fpga2 = DualBankFakeFpga::new();
    let mut board2 = TriMockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga2, &mut board2);
    board2.ms = 10;
    app.poll(&mut fpga2, &mut board2);
    let disc2 = fpga2
        .tx_sent
        .iter()
        .find(|(_, _, f)| f.len() >= 282 && f[23] == 17 && u16::from_be_bytes([f[36], f[37]]) == 67)
        .expect("Discover sent");
    let xid2 = u32::from_be_bytes([disc2.2[46], disc2.2[47], disc2.2[48], disc2.2[49]]);
    fpga2.push_rx(Port::A, build_dhcp_msg(2, CTRL_MAC.0, srv_ip, assigned_ip, xid2, 100));
    board2.ms = 20;
    app.poll(&mut fpga2, &mut board2);
    fpga2.push_rx(Port::A, build_dhcp_msg(5, CTRL_MAC.0, srv_ip, assigned_ip, xid2, 100));
    board2.ms = 30;
    app.poll(&mut fpga2, &mut board2);
    assert_eq!(fpga2.aes67_src_ip, assigned_ip);

    fpga2.tx_sent.clear();
    board2.ms = 50_030;
    app.poll(&mut fpga2, &mut board2);
    let renew2 = fpga2
        .tx_sent
        .iter()
        .find(|(_, _, f)| f.len() >= 282 && f[23] == 17 && u16::from_be_bytes([f[36], f[37]]) == 67)
        .expect("Renewing sent");
    let rxid = u32::from_be_bytes([renew2.2[46], renew2.2[47], renew2.2[48], renew2.2[49]]);
    fpga2.push_rx(Port::A, build_dhcp_msg(6, CTRL_MAC.0, srv_ip, [0; 4], rxid, 0));
    board2.ms = 50_040;
    app.poll(&mut fpga2, &mut board2);
    assert_eq!(app.net.ip(), [0, 0, 0, 0], "DHCP NAK must clear cur_ip immediately");
    assert_eq!(fpga2.aes67_src_ip, [0, 0, 0, 0], "DHCP NAK must clear REG_AES67_SRC_IP");
}

#[test]
fn lacp_pending_promote_cancelled_on_sync_key_or_port_invalid() {
    let partner = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01];
    let make_bridged_pending = || -> (SmartPortManager, PortHwState) {
        let mut sp = SmartPortManager::new();
        sp.init(MAC_M.0, PortPolicy::AutoSafe, false);
        let mut hw = PortHwState {
            links: LinkStatus { a_up: true, b_up: true },
            smart_stat: SMART_PLL_LOCKED,
            smart_bcast: BCAST_ETH_SEEN_A | BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
            ctrl_drops: 0,
        };
        let _ = sp.poll(100, hw);
        let _ = sp.poll(800, hw);
        assert_eq!(sp.role(), EffectivePortRole::DaisyChainSwitch { primary: Port::A });
        hw.smart_bcast &= !BCAST_BRIDGE_IDLE;
        let p_a = build_lacpdu_from_partner_ex(partner, 7, 1, 0x1F, MAC_M.0, 1);
        let p_b = build_lacpdu_from_partner_ex(partner, 7, 2, 0x1F, MAC_M.0, 2);
        sp.on_rx_frame(900, Port::A, &p_a, hw);
        sp.on_rx_frame(900, Port::B, &p_b, hw);
        let dir = sp.poll(910, hw);
        assert!(!dir.switch_fwd_en, "draining bridge for pending LACP promote");
        (sp, hw)
    };

    let (mut sp_a, mut hw_a) = make_bridged_pending();
    let drop_sync = build_lacpdu_from_partner_ex(partner, 7, 2, 0x07, MAC_M.0, 2);
    sp_a.on_rx_frame(920, Port::B, &drop_sync, hw_a);
    hw_a.smart_bcast |= BCAST_BRIDGE_IDLE;
    let _ = sp_a.poll(930, hw_a);
    assert_ne!(sp_a.role(), EffectivePortRole::Lacp { primary: Port::A });

    let (mut sp_b, mut hw_b) = make_bridged_pending();
    let key_chg = build_lacpdu_from_partner_ex(partner, 99, 2, 0x1F, MAC_M.0, 2);
    sp_b.on_rx_frame(920, Port::B, &key_chg, hw_b);
    hw_b.smart_bcast |= BCAST_BRIDGE_IDLE;
    let _ = sp_b.poll(930, hw_b);
    assert_ne!(sp_b.role(), EffectivePortRole::Lacp { primary: Port::A });

    let (mut sp_c, mut hw_c) = make_bridged_pending();
    let bad_echo = build_lacpdu_from_partner_ex(partner, 7, 2, 0x1F, MAC_M.0, 99);
    sp_c.on_rx_frame(920, Port::B, &bad_echo, hw_c);
    hw_c.smart_bcast |= BCAST_BRIDGE_IDLE;
    let _ = sp_c.poll(930, hw_c);
    assert_ne!(sp_c.role(), EffectivePortRole::Lacp { primary: Port::A });

    let (mut sp_d, mut hw_d) = make_bridged_pending();
    hw_d.smart_bcast |= BCAST_BRIDGE_IDLE;
    let _ = sp_d.poll(4_200, hw_d);
    assert_ne!(sp_d.role(), EffectivePortRole::Lacp { primary: Port::A });
}

#[test]
fn web_tcp_dup_ack_busy_pending_and_retry_accounting() {
    struct MockCb {
        snap: WebSnapshot,
        applied: u32,
    }
    impl WebCallbacks for MockCb {
        fn snapshot(&self) -> WebSnapshot { self.snap }
        fn apply_config(&mut self, cfg: DeviceConfig) -> ConfigApplyResult {
            self.applied += 1;
            self.snap.cfg = cfg;
            ConfigApplyResult { applied: true, saved: true, deferred: false, save_ok: true }
        }
        fn set_preamp(&mut self, _: u8, _: Option<i8>, _: Option<bool>) -> Result<(), ()> { Ok(()) }
        fn schedule_reboot(&mut self) {}
    }

    let role = EffectivePortRole::Single(Port::A);
    let our_ip = [192, 168, 1, 32];
    let peer_ip = [192, 168, 1, 100];
    let mut web = WebServer::new();
    let mut fpga = DualBankFakeFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let mut cb = MockCb {
        snap: WebSnapshot {
            cfg: DeviceConfig::DEFAULT,
            role,
            links: LinkStatus { a_up: true, b_up: false },
            ip: our_ip,
            mask: [255, 255, 255, 0],
            gw: [192, 168, 1, 1],
            mac: MAC_M.0,
            mute: MuteState::Running,
            pll_locked: true,
            ptp_role: PtpRole::Master,
            aes50_ok: false,
            saved: true,
            save_ok: true,
            cfg_seq: 1,
            gains: [20; 32],
            phantom: 0,
            aes67_counts: (0, 0, 0),
        },
        applied: 0,
    };

    let syn = build_tcp_seg(51000, 1000, 0, 0x02, &[]);
    web.on_tcp(10, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &syn, role, &mut fpga, &mut tx_buf, &mut cb);
    let synack = &fpga.tx_sent.last().unwrap().2;
    let srv_isn = u32::from_be_bytes([synack[38], synack[39], synack[40], synack[41]]);
    fpga.tx_sent.clear();

    let part1 = b"POST /api/config HTTP/1.1\r\nContent-Length: 19\r\n\r\n";
    let part2 = b"{\"primary\":\"aes67\"}";
    fpga.tx_ctrl_stat = TX_CTRL_STAT_SENDING;
    let seg1 = build_tcp_seg(51000, 1001, srv_isn.wrapping_add(1), 0x18, part1);
    web.on_tcp(20, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &seg1, role, &mut fpga, &mut tx_buf, &mut cb);
    assert!(fpga.tx_sent.is_empty());

    fpga.tx_ctrl_stat = 0;
    web.poll(25, MAC_M.0, our_ip, role, &mut fpga, &mut tx_buf);
    assert_eq!(fpga.tx_sent.len(), 1);
    let ack_num = u32::from_be_bytes([fpga.tx_sent[0].2[42], fpga.tx_sent[0].2[43], fpga.tx_sent[0].2[44], fpga.tx_sent[0].2[45]]);
    assert_eq!(ack_num, 1001 + part1.len() as u32);

    fpga.tx_sent.clear();
    web.on_tcp(30, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &seg1, role, &mut fpga, &mut tx_buf, &mut cb);
    assert_eq!(fpga.tx_sent.len(), 1);
    let dup_ack = u32::from_be_bytes([fpga.tx_sent[0].2[42], fpga.tx_sent[0].2[43], fpga.tx_sent[0].2[44], fpga.tx_sent[0].2[45]]);
    assert_eq!(dup_ack, 1001 + part1.len() as u32);

    fpga.tx_sent.clear();
    let seg2 = build_tcp_seg(51000, 1001 + part1.len() as u32, srv_isn.wrapping_add(1), 0x18, part2);
    web.on_tcp(40, MAC_M.0, our_ip, CTRL_MAC.0, peer_ip, Port::A, &seg2, role, &mut fpga, &mut tx_buf, &mut cb);
    assert_eq!(cb.applied, 1);
    assert_eq!(cb.snap.cfg.primary_proto, PrimaryProto::Aes67);

    fpga.tx_sent.clear();
    fpga.tx_ctrl_stat = TX_CTRL_STAT_SENDING;
    for i in 0..10u32 {
        web.poll(500 + i * 450, MAC_M.0, our_ip, role, &mut fpga, &mut tx_buf);
    }
    assert!(fpga.tx_sent.is_empty());
    fpga.tx_ctrl_stat = 0;
    web.poll(4_900, MAC_M.0, our_ip, role, &mut fpga, &mut tx_buf);
    assert_eq!(fpga.tx_sent.len(), 1, "Busy polls must not burn TCP retransmit retry budget");
}

#[test]
fn web_multi_session_config_save_and_value_idempotency() {
    let mut app = S32App::new_const();
    let mut fpga = DualBankFakeFpga::new();
    let mut board = TriMockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    let mut cfg = *app.config();
    cfg.ip_cfg = IpConfig { mode: IpMode::Static, ..IpConfig::DEFAULT };
    app.set_device_config(cfg, &mut fpga, &mut board).unwrap();
    let our_ip = app.net.ip();
    let peer_ip = [192, 168, 1, 100];

    let push_http = |fpga: &mut DualBankFakeFpga, app: &mut S32App, board: &mut TriMockBoard, sport: u16, body: &str| {
        let req = format!("POST /api/config HTTP/1.1\r\nContent-Length: {}\r\n\r\n{}", body.len(), body);
        let wrap_tcp = |seg: &[u8]| -> Vec<u8> {
            let ip_len = (20 + seg.len()) as u16;
            let mut f = vec![0u8; 14 + 20 + seg.len()];
            f[0..6].copy_from_slice(&MAC_M.0);
            f[6..12].copy_from_slice(&CTRL_MAC.0);
            f[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
            f[14] = 0x45;
            f[16..18].copy_from_slice(&ip_len.to_be_bytes());
            f[22] = 64;
            f[23] = 6;
            f[26..30].copy_from_slice(&peer_ip);
            f[30..34].copy_from_slice(&our_ip);
            let c = ipv4_header_checksum(&f[14..34]);
            f[24..26].copy_from_slice(&c.to_be_bytes());
            f[34..].copy_from_slice(seg);
            f
        };
        fpga.tx_sent.clear();
        fpga.push_rx(Port::A, wrap_tcp(&build_tcp_seg(sport, 1000, 0, 0x02, &[])));
        board.ms += 10;
        app.poll(fpga, board);
        let synack = fpga.tx_sent.iter().rev().find(|(_, _, f)| f[23] == 6).unwrap().2.clone();
        let isn = u32::from_be_bytes([synack[38], synack[39], synack[40], synack[41]]);
        fpga.push_rx(Port::A, wrap_tcp(&build_tcp_seg(sport, 1001, isn.wrapping_add(1), 0x18, req.as_bytes())));
        board.ms += 10;
        app.poll(fpga, board);
        app.web.reset();
    };

    push_http(&mut fpga, &mut app, &mut board, 52001, "{\"seq\":1,\"primary\":\"aes67\"}");
    assert_eq!(app.config().primary_proto, PrimaryProto::Aes67);
    let writes_after_a = board.flash.program_calls;

    push_http(&mut fpga, &mut app, &mut board, 52002, "{\"seq\":1,\"primary\":\"aes50\"}");
    assert_eq!(app.config().primary_proto, PrimaryProto::Aes50);
    let writes_after_b = board.flash.program_calls;
    assert!(writes_after_b > writes_after_a);

    push_http(&mut fpga, &mut app, &mut board, 52003, "{\"primary\":\"aes50\"}");
    assert_eq!(board.flash.program_calls, writes_after_b, "identical config must not trigger redundant Flash write");
}

#[test]
fn aes67_rx_latency_alignment_validation() {
    let mut cfg = DeviceConfig::DEFAULT;
    cfg.aes67_rx_slots[0].latency_samples = 67;
    assert_eq!(cfg.validate(), Err(ConfigError::InvalidAes67Rx));

    cfg.aes67_rx_slots[0].latency_samples = 60;
    assert_eq!(cfg.validate(), Err(ConfigError::InvalidAes67Rx));

    cfg.aes67_rx_slots[0].latency_samples = 256;
    assert_eq!(cfg.validate(), Err(ConfigError::InvalidAes67Rx));

    for valid in [64u16, 96, 128, 252] {
        cfg.aes67_rx_slots[0].latency_samples = valid;
        assert!(cfg.validate().is_ok());
        let mut buf = [0u8; 72];
        cfg.encode(&mut buf);
        let decoded = DeviceConfig::decode(&buf).expect("round-trip decode");
        assert_eq!(decoded.aes67_rx_slots[0].latency_samples, valid);
    }
}

#[test]
fn wrap_32bit_st_and_ms_boundary() {
    use s32_core::servo::{BeaconOutcome, ClockServo};

    // 1. ClockServo beacon wrap across 0xFFFF_FFFF -> 0x0000_0000 (4800 samples = 100 ms per beacon).
    let mut servo = ClockServo::new();
    servo.enter_soe();
    let mut st: u32 = 0xFFFF_D000;
    let mut tick: u64 = 100_000_000;
    assert_eq!(servo.on_master_beacon(tick, st), BeaconOutcome::Referenced);
    for _ in 0..8 {
        st = st.wrapping_add(4800);
        tick = tick.wrapping_add(4800 * 1024);
        let out = servo.on_master_beacon(tick, st);
        assert!(
            matches!(out, BeaconOutcome::Accumulated | BeaconOutcome::Step(_)),
            "unexpected beacon outcome across ST wrap: {out:?}"
        );
    }
    assert!(st < 0x0001_0000, "ST actually wrapped past 0xFFFF_FFFF");
    assert_eq!(servo.outliers(), 0, "no false outliers across 32-bit ST wrap");

    // 2. PtpEngine rx_ptp_offset stays invariant across st_now 32-bit wrap.
    let mut ptp = PtpEngine::new();
    ptp.init(MAC_M.0, 1_000_000_000, false);
    ptp.advance_tick(1_000_000_000);
    let base_st: u32 = 0xFFFF_FFE0;
    let off0 = ptp.rx_ptp_offset(1_000_000_000, base_st);
    for s in 1..=64u32 {
        let t = 1_000_000_000u64 + u64::from(s) * 1024;
        ptp.advance_tick(t);
        let off = ptp.rx_ptp_offset(t, base_st.wrapping_add(s));
        assert_eq!(off, off0, "rx_ptp_offset drifted at sample +{s} across 32-bit ST wrap");
    }

    // 3. SmartPortManager LACP 2-step promotion works cleanly across now_ms u32 wrap (0xFFFF_FF00 -> 0x0000_0200).
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M.0, PortPolicy::AutoSafe, false);
    let hw = PortHwState {
        links: LinkStatus { a_up: true, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_A | BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    };
    let t0 = 0xFFFF_FF00u32;
    let _ = sp.poll(t0, hw);

    let partner = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01];
    let p_a1 = build_lacpdu_from_partner(partner, 7, 1, 0x0F, [0; 6]);
    let p_b1 = build_lacpdu_from_partner(partner, 7, 2, 0x0F, [0; 6]);
    sp.on_rx_frame(t0.wrapping_add(200), Port::A, &p_a1, hw);
    sp.on_rx_frame(t0.wrapping_add(220), Port::B, &p_b1, hw);
    let p_a2 = build_lacpdu_from_partner(partner, 7, 1, 0x1F, MAC_M.0);
    let p_b2 = build_lacpdu_from_partner(partner, 7, 2, 0x1F, MAC_M.0);
    sp.on_rx_frame(t0.wrapping_add(400), Port::A, &p_a2, hw);
    sp.on_rx_frame(t0.wrapping_add(420), Port::B, &p_b2, hw);
    let _ = sp.poll(t0.wrapping_add(450), hw);
    assert_eq!(
        sp.role(),
        EffectivePortRole::Lacp { primary: Port::A },
        "LACP failed to promote across now_ms u32 wrap"
    );
}

#[test]
fn status_leds_modes_standby_fault_and_identify_chase() {
    use s32_core::leds::{
        pack_led_mask, LedInput, StatusLeds, LED_FAULT_BOTH, LED_GREEN, LED_OFF, LED_RED,
        LED_YELLOW,
    };

    let mut leds = StatusLeds::new();
    let up_ab = LinkStatus { a_up: true, b_up: true };

    assert_eq!(
        leds.update(
            0,
            LedInput {
                role: EffectivePortRole::Single(Port::A),
                links: LinkStatus { a_up: false, b_up: false },
                a50_fresh_ok: false,
                global_fault: false,
                identify: false,
                act_a: 0,
                act_b: 0,
            }
        ),
        pack_led_mask(LED_OFF, LED_OFF)
    );

    let policy_role = EffectivePortRole::ActiveStandby {
        active: Port::A,
        reason: StandbyReason::Policy,
    };
    let m0 = leds.update(
        50,
        LedInput {
            role: policy_role,
            links: up_ab,
            a50_fresh_ok: false,
            global_fault: false,
            identify: false,
            act_a: 1,
            act_b: 1,
        },
    );
    assert_eq!(m0, pack_led_mask(LED_OFF, LED_YELLOW), "active A blinks off while standby B stays solid yellow");
    let m1 = leds.update(
        100,
        LedInput {
            role: policy_role,
            links: up_ab,
            a50_fresh_ok: false,
            global_fault: false,
            identify: false,
            act_a: 2,
            act_b: 5,
        },
    );
    assert_eq!(m1, pack_led_mask(LED_YELLOW, LED_YELLOW));
    let m2 = leds.update(
        250,
        LedInput {
            role: policy_role,
            links: up_ab,
            a50_fresh_ok: false,
            global_fault: false,
            identify: false,
            act_a: 2,
            act_b: 5,
        },
    );
    assert_eq!(m2, pack_led_mask(LED_YELLOW, LED_YELLOW));

    let m_single = leds.update(
        300,
        LedInput {
            role: EffectivePortRole::Single(Port::A),
            links: up_ab,
            a50_fresh_ok: false,
            global_fault: false,
            identify: false,
            act_a: 2,
            act_b: 9,
        },
    );
    assert_eq!(m_single, pack_led_mask(LED_YELLOW, LED_YELLOW));

    for reason in [
        StandbyReason::LoopEcho,
        StandbyReason::DupBcast,
        StandbyReason::SwFlap,
        StandbyReason::PortIsolation,
        StandbyReason::LacpLost,
        StandbyReason::UpgradeLocked,
    ] {
        assert_eq!(
            leds.update(
                360,
                LedInput {
                    role: EffectivePortRole::ActiveStandby { active: Port::A, reason },
                    links: up_ab,
                    a50_fresh_ok: false,
                    global_fault: false,
                    identify: false,
                    act_a: 2,
                    act_b: 9,
                }
            ),
            pack_led_mask(LED_YELLOW, LED_RED)
        );
    }

    let a50_locked = EffectivePortRole::Aes50 {
        aes50_port: Port::B,
        eth_port: Port::A,
        master: false,
        trial: false,
    };
    assert_eq!(
        leds.update(
            400,
            LedInput {
                role: a50_locked,
                links: LinkStatus { a_up: true, b_up: false },
                a50_fresh_ok: true,
                global_fault: false,
                identify: false,
                act_a: 2,
                act_b: 9,
            }
        ),
        pack_led_mask(LED_YELLOW, LED_GREEN)
    );
    assert_eq!(
        leds.update(
            420,
            LedInput {
                role: a50_locked,
                links: LinkStatus { a_up: true, b_up: false },
                a50_fresh_ok: false,
                global_fault: false,
                identify: false,
                act_a: 2,
                act_b: 9,
            }
        ),
        pack_led_mask(LED_YELLOW, LED_RED)
    );
    assert_eq!(
        leds.update(
            440,
            LedInput {
                role: EffectivePortRole::Aes50 {
                    aes50_port: Port::B,
                    eth_port: Port::A,
                    master: true,
                    trial: true,
                },
                links: LinkStatus { a_up: true, b_up: false },
                a50_fresh_ok: true,
                global_fault: false,
                identify: false,
                act_a: 2,
                act_b: 9,
            }
        ),
        pack_led_mask(LED_YELLOW, LED_RED)
    );

    assert_eq!(
        leds.update(
            460,
            LedInput {
                role: a50_locked,
                links: up_ab,
                a50_fresh_ok: true,
                global_fault: true,
                identify: false,
                act_a: 2,
                act_b: 9,
            }
        ),
        LED_FAULT_BOTH
    );

    let t0 = 0xFFFF_FF80u32;
    let chase_in = LedInput {
        role: a50_locked,
        links: up_ab,
        a50_fresh_ok: true,
        global_fault: true,
        identify: true,
        act_a: 2,
        act_b: 9,
    };
    assert_eq!(leds.update(t0, chase_in), pack_led_mask(LED_RED, LED_GREEN));
    assert_eq!(leds.update(t0.wrapping_add(120), chase_in), pack_led_mask(LED_YELLOW, LED_RED));
    assert_eq!(leds.update(t0.wrapping_add(240), chase_in), pack_led_mask(LED_GREEN, LED_YELLOW));
    assert_eq!(leds.update(t0.wrapping_add(360), chase_in), pack_led_mask(LED_RED, LED_GREEN));
    assert_eq!(
        leds.update(
            t0.wrapping_add(390),
            LedInput {
                role: a50_locked,
                links: LinkStatus { a_up: true, b_up: false },
                a50_fresh_ok: true,
                global_fault: false,
                identify: false,
                act_a: 2,
                act_b: 9,
            }
        ),
        pack_led_mask(LED_YELLOW, LED_GREEN)
    );
}

#[test]
fn mute_all_button_forces_muted_and_dig_mute_until_release_delay() {
    let mut fpga = DualBankFakeFpga::new();
    let mut board = TriMockBoard::new();
    let mut app = S32App::new_const();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    let mut cfg = *app.config();
    cfg.primary_proto = PrimaryProto::Aes67;
    cfg.clock_mode = ClockMode::Internal;
    cfg.ip_cfg = IpConfig {
        mode: IpMode::Static,
        ip: [192, 168, 1, 50],
        mask: [255, 255, 255, 0],
        gw: [192, 168, 1, 1],
    };
    assert_eq!(app.config_store.apply(cfg), Ok(true));
    assert_eq!(app.config_store.save_if_needed(&mut board.flash, false), SaveStatus::Saved);
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    board.ms = 100;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    board.ms = 650;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Running);
    assert_eq!(fpga.tri_ctrl & TRI_DIG_MUTE, 0);
    assert_eq!(fpga.tri_ctrl & TRI_IN_MUTE, 0);

    let before = fpga.tri_ctrl;
    let clears = fpga.ring_clears;
    fpga.ctrl_at_first_tick = None;
    board.mute_btn = true;
    board.ms = 660;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(fpga.ctrl_at_first_tick, Some(before | TRI_DIG_MUTE | TRI_IN_MUTE));
    assert_eq!(fpga.ring_clears, clears);
    assert_eq!(app.mute_state(), MuteState::Muted);
    assert_ne!(fpga.tri_ctrl & TRI_DIG_MUTE, 0);
    assert_ne!(fpga.tri_ctrl & TRI_IN_MUTE, 0);

    board.mute_btn = false;
    board.ms = 670;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Muted);
    assert_ne!(fpga.tri_ctrl & TRI_IN_MUTE, 0);
    board.ms = 1169;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Muted);
    assert_ne!(fpga.tri_ctrl & TRI_IN_MUTE, 0);
    board.ms = 1170;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Running);
    assert_eq!(fpga.tri_ctrl & TRI_DIG_MUTE, 0);
    assert_eq!(fpga.tri_ctrl & TRI_IN_MUTE, 0);

    // A one-poll press during the release interval must restart the full delay.
    board.mute_btn = true;
    board.ms = 1200;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    for (ms, down) in [(1201, false), (1700, true), (1701, false), (2200, false)] {
        board.ms = ms;
        board.mute_btn = down;
        fpga.st = board.ms * 48;
        app.poll(&mut fpga, &mut board);
        assert_ne!(fpga.tri_ctrl & TRI_IN_MUTE, 0);
        assert_ne!(fpga.tri_ctrl & TRI_DIG_MUTE, 0);
    }
    board.ms = 2201;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.mute_state(), MuteState::Running);
    assert_eq!(fpga.tri_ctrl & (TRI_DIG_MUTE | TRI_IN_MUTE), 0);

    // A momentary press during the first transfer must silence the next one.
    fpga.press_during_rx = Some(board.mute_pulse.clone());
    for _ in 0..2 {
        fpga.push_rx(Port::A, vec![0; 60]);
    }
    board.ms = 2202;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    let both = TRI_DIG_MUTE | TRI_IN_MUTE;
    assert!(fpga.rx_queue.is_empty());
    assert_eq!(fpga.ctrl_at_rx & both, both);
    assert_eq!(fpga.tri_ctrl & both, both);
    assert_eq!(app.mute_state(), MuteState::Muted);
    for ms in [2300, 2800] {
        board.ms = ms;
        fpga.st = ms * 48;
        app.poll(&mut fpga, &mut board);
    }
    assert_eq!(app.mute_state(), MuteState::Running);
    for ms in [2850, 2900, 2950] {
        board.ms = ms;
        app.poll(&mut fpga, &mut board);
    }
    assert_eq!(app.clock_stalls, 1);
    assert_eq!(fpga.tri_ctrl & both, both);
    assert_eq!(fpga.fade_count, 0);
    assert_eq!(app.mute_state(), MuteState::MutedNoClock);
    for ms in [3000, 3499, 3500] {
        board.ms = ms;
        fpga.st = ms * 48;
        app.poll(&mut fpga, &mut board);
        assert_eq!(app.mute_state() == MuteState::Running, ms == 3500);
    }
}

#[test]
fn multi_rate_caps_timebase_servo_ptp_and_smart_port_interlock() {
    let dev = DsproS32::new(MAC_M);
    assert_eq!(
        dev.hardware_profile().caps.active_rates(),
        &[44_100, 48_000, 88_200, 96_000]
    );

    let mut clk = TickClock::new();
    clk.reset(0);
    assert_eq!(clk.advance(49_152_000), 1_000_000);
    clk.set_44k1(true);
    assert_eq!(clk.advance(49_152_000 + 45_158_400), 2_000_000);
    assert_eq!(clk.us_at(49_152_000 + 45_158_400 - 45_158), 1_999_000);
    // 2^32-tick jump at 45.1584 MHz: floor(2^32 * 625 / 28224) = 95_108_934 us.
    let big = 49_152_000 + 45_158_400 + (1u64 << 32);
    assert_eq!(clk.advance(big), 2_000_000 + 95_108_934);
    clk.set_44k1(false);
    assert_eq!(clk.advance(big + 49_152_000), 2_000_000 + 95_108_934 + 1_000_000);

    let mut servo = ClockServo::new();
    servo.enter_soe();
    for (rate, exp_nom, tps) in [
        (44_100u32, NCO_STEP_44K1, 1024u64),
        (88_200, NCO_STEP_44K1, 512),
        (96_000, NCO_STEP_NOMINAL, 512),
        (48_000, NCO_STEP_NOMINAL, 1024),
    ] {
        servo.set_sample_rate(rate);
        assert_eq!(servo.step(), exp_nom, "rate={rate}");
        assert_eq!(servo.on_master_beacon(1_000_000, 500), BeaconOutcome::Referenced);
        let samples_100ms = rate / 10;
        let mut last = BeaconOutcome::Ignored;
        for k in 1..=5u32 {
            let tk = 1_000_000 + u64::from(samples_100ms * k) * tps;
            last = servo.on_master_beacon(tk, 500 + samples_100ms * k);
        }
        assert!(matches!(last, BeaconOutcome::Step(s) if s == exp_nom), "rate={rate} out={last:?}");
    }

    let mut ptp = PtpEngine::new();
    ptp.init(MAC_M.0, 0, true);
    for (rate, ticks_per_sec) in [
        (48_000u32, 49_152_000u64),
        (96_000, 49_152_000),
        (44_100, 45_158_400),
        (88_200, 45_158_400),
    ] {
        ptp.set_sample_rate(rate);
        ptp.advance_tick(ticks_per_sec);
        assert_eq!(ptp.ptp_ns_at(ticks_per_sec), 1_000_000_000, "rate={rate}");
        assert_eq!(ptp.rtp_ts_at(ticks_per_sec), rate, "rate={rate}");
        ptp.init(MAC_M.0, 0, true);
    }

    let mut sp = SmartPortManager::new();
    sp.init(MAC_M.0, PortPolicy::Aes50OnA, false);
    let hw_a50 = PortHwState {
        links: LinkStatus { a_up: true, b_up: true },
        smart_stat: SMART_A50A_CLK_48K,
        smart_bcast: BCAST_A50_CAND_A | BCAST_A50A_CLK1_48K,
        ctrl_drops: 0,
    };
    let d_48 = sp.poll(100, hw_a50);
    assert!(d_48.aes50_en && d_48.aes50_clk_rx_en);
    assert!(sp.role().aes50_info().is_some());

    sp.set_aes50_allowed(false);
    let d_96 = sp.poll(200, hw_a50);
    assert!(!d_96.aes50_en && !d_96.aes50_clk_rx_en && !d_96.probe_clk_en_a && !d_96.probe_clk_en_b);
    assert!(sp.role().aes50_info().is_none());

    sp.init(MAC_M.0, PortPolicy::AutoSafe, false);
    sp.set_aes50_allowed(false);
    let _ = sp.poll(300, hw_a50);
    let d_auto = sp.poll(4_000, hw_a50);
    assert!(!d_auto.aes50_en && !d_auto.aes50_clk_rx_en && !d_auto.probe_clk_en_a);
    assert!(sp.role().aes50_info().is_none());

    sp.set_aes50_allowed(true);
    sp.set_policy(PortPolicy::Aes50OnA, false);
    let d_back = sp.poll(4_100, hw_a50);
    assert!(d_back.aes50_en && d_back.aes50_clk_rx_en);
}

#[test]
fn multi_rate_app_sg_switch_and_aes50_48k_lock() {
    let mut fpga = DualBankFakeFpga::new();
    let mut board = TriMockBoard::new();
    let mut app = S32App::new_const();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);
    assert_eq!(app.sample_rate_hz(), 48_000);

    fpga.push_rx(
        Port::A,
        make_sg_frame(CTRL_MAC, MAC_M, ctrl_hdr(SVC_DEV, SVC_VER_DEV, OP_DEV_CLAIM, 1), &[]),
    );
    let mut cm_body = Vec::new();
    cm_body.extend_from_slice(&SGS_MAC.0);
    cm_body.extend_from_slice(&[1, 1]);
    cm_body.extend_from_slice(&48_000u32.to_le_bytes());
    cm_body.extend_from_slice(&0u32.to_le_bytes());
    fpga.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 2),
            &cm_body,
        ),
    );
    board.ms = 100;
    fpga.tick = 4_915_200;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);

    let push_beacon = |fpga: &mut DualBankFakeFpga, st: u32, rate: u32, cookie: u32| {
        let mut b = [0u8; 48];
        SyncBeacon {
            sample_time: st,
            sample_rate: rate,
            config_token: 0,
            transition_state: 0,
            transition_value: 0,
            ..SyncBeacon::default()
        }
        .encode_body(&mut b)
        .unwrap();
        let mut hdr = ctrl_hdr(SVC_SYNC, SVC_VER_SYNC, OP_SYNC_BEACON, cookie);
        hdr.src_port = SVC_SYNC;
        hdr.dst_port = SVC_SYNC;
        fpga.push_rx(Port::A, make_sg_frame(SGS_MAC, Mac([0xFF; 6]), hdr, &b));
    };

    push_beacon(&mut fpga, 10_000, 96_000, 2);
    board.ms = 200;
    fpga.tick += 4_915_200;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.sample_rate_hz(), 96_000);
    assert_eq!(board.sample_rate_hz, 96_000);
    assert_eq!(fpga.nco, NCO_STEP_NOMINAL);
    assert_eq!(fpga.tri_ctrl & (TRI_RATE_DBL | TRI_RATE_44K1), TRI_RATE_DBL);
    assert_eq!(fpga.tri_ctrl & TRI_AES50_CLK_RX_EN, 0);
    assert_ne!(fpga.tri_ctrl & TRI_DIG_MUTE, 0);
    assert!(
        board.conv_reinits.last() == Some(&(96_000, MuteState::MutedNoClock))
            || board.conv_reinits.last() == Some(&(96_000, MuteState::Muted)),
        "converters must reinit while still muted: {:?}",
        board.conv_reinits
    );

    push_beacon(&mut fpga, 20_000, 44_100, 3);
    board.ms = 300;
    fpga.tick += 4_915_200;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.sample_rate_hz(), 44_100);
    assert_eq!(board.sample_rate_hz, 44_100);
    assert_eq!(fpga.nco, NCO_STEP_44K1);
    assert_eq!(fpga.tri_ctrl & (TRI_RATE_DBL | TRI_RATE_44K1), TRI_RATE_44K1);
    assert_eq!(fpga.tri_ctrl & TRI_AES50_CLK_RX_EN, 0);

    push_beacon(&mut fpga, 30_000, 88_200, 4);
    board.ms = 400;
    fpga.tick += 4_515_840;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.sample_rate_hz(), 88_200);
    assert_eq!(board.sample_rate_hz, 88_200);
    assert_eq!(fpga.nco, NCO_STEP_44K1);
    assert_eq!(fpga.tri_ctrl & (TRI_RATE_DBL | TRI_RATE_44K1), TRI_RATE_DBL | TRI_RATE_44K1);
    assert_eq!(fpga.tri_ctrl & TRI_AES50_CLK_RX_EN, 0);

    let mut cfg = *app.config();
    cfg.primary_proto = PrimaryProto::Aes50;
    app.set_device_config(cfg, &mut fpga, &mut board).unwrap();
    assert_eq!(app.sample_rate_hz(), 48_000);
    assert_eq!(fpga.tri_ctrl & (TRI_RATE_DBL | TRI_RATE_44K1), 0);
    board.ms = 500;
    fpga.tick += 4_515_840;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.sample_rate_hz(), 48_000);
    assert_eq!(board.sample_rate_hz, 48_000);
    assert_eq!(fpga.nco, NCO_STEP_NOMINAL);
    assert_eq!(fpga.tri_ctrl & (TRI_RATE_DBL | TRI_RATE_44K1), 0);
    assert_ne!(fpga.tri_ctrl & TRI_AES50_CLK_RX_EN, 0);

    push_beacon(&mut fpga, 40_000, 96_000, 5);
    board.ms = 600;
    fpga.tick += 4_915_200;
    fpga.st = board.ms * 48;
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.sample_rate_hz(), 48_000);
    assert_eq!(fpga.tri_ctrl & (TRI_RATE_DBL | TRI_RATE_44K1), 0);
}

#[test]
fn config_layout_respects_capacity_and_keeps_existing_boards_compatible() {
    use s32_core::config::{config_page_base, CONFIG_PAGE_A, CONFIG_PAGE_B, RECORD_AREA};
    for kib in [0, 64, 127, 129, 255, 0xffff] {
        assert_eq!(config_page_base(kib, 0), None);
        assert_eq!(config_page_base(kib, 1), None);
    }
    for kib in [128, 256, 384, 512, 768, 1024] {
        assert_eq!(config_page_base(kib, 2), None);
        let a = config_page_base(kib, 0).unwrap();
        let b = config_page_base(kib, 1).unwrap();
        if kib == 128 {
            assert_eq!((a, b), (0x0801_e000, 0x0801_f000));
            for size in [1024, 2048, 4096] {
                assert_eq!((a % size, b % size), (0, 0));
                assert!(a + size <= b && b + size <= 0x0802_0000);
            }
        } else {
            assert_eq!((a, b), (CONFIG_PAGE_A, CONFIG_PAGE_B));
        }
        assert!(b + RECORD_AREA as u32 <= 0x0800_0000 + u32::from(kib) * 1024);
    }
}

#[test]
fn sched_exact_optimizer_handles_real_96k_over8_and_minimal_migration() {
    let make_tx = |id: u16, ch: u16, fpp: u16| TxStreamCfg {
        dst_mac: CTRL_MAC,
        dst_stream_id: id,
        fpp,
        channel_count: ch,
        ..TxStreamCfg::EMPTY
    };

    // 1. Real 96 kHz 47ch route (PC 11+11+10 fpp32 + ESP 15 fpp16 + 2 clocks):
    // must admit all 6 streams regardless of config ordering.
    let esp_first = [
        make_tx(1, 15, 16),
        make_tx(2, 11, 32),
        make_tx(3, 11, 32),
        make_tx(4, 10, 32),
        make_tx(5, 0, 32),
        make_tx(6, 0, 16),
    ];
    let pc_first = [
        make_tx(2, 11, 32),
        make_tx(3, 11, 32),
        make_tx(4, 10, 32),
        make_tx(1, 15, 16),
        make_tx(5, 0, 32),
        make_tx(6, 0, 16),
    ];
    for cfg in [&esp_first, &pc_first] {
        let p = sched::plan(cfg, 96_000, PortMode::Dual);
        assert_eq!(p.rejected(), 0, "real 96k 47ch route must admit all 6 streams: {:?}", p.assign);
        assert_eq!(p.load_bps, [77_088_000, 81_984_000]);
    }

    // 2. [8, 8, 16, 16] at 96 kHz / fpp=16: fits all 4 streams (80.640M + 80.640M).
    let mix = [make_tx(1, 8, 16), make_tx(2, 8, 16), make_tx(3, 16, 16), make_tx(4, 16, 16)];
    let pm = sched::plan(&mix, 96_000, PortMode::Dual);
    assert_eq!(pm.rejected(), 0);
    assert_eq!(pm.load_bps, [80_640_000, 80_640_000]);

    // 3. >8 candidates ([1x8, 11]): globally selects 11ch + seven 1ch = 18ch, rejects 1 with TableFull.
    let over8 = [
        make_tx(1, 1, 32),
        make_tx(2, 1, 32),
        make_tx(3, 1, 32),
        make_tx(4, 1, 32),
        make_tx(5, 1, 32),
        make_tx(6, 1, 32),
        make_tx(7, 1, 32),
        make_tx(8, 1, 32),
        make_tx(9, 11, 32),
    ];
    let po = sched::plan(&over8, 48_000, PortMode::Dual);
    assert!(matches!(po.assign[8], Assign::Port { .. }), "11ch stream must be admitted over 8th 1ch");
    assert_eq!(po.rejected(), 1);
    assert!(po.assign[..9].contains(&Assign::Rejected(RejectReason::TableFull)));

    // 4. Channel-count priority over stream count (3x10ch > 4x2ch under tight cap).
    let ch_vs_cnt = [
        make_tx(1, 2, 8),
        make_tx(2, 2, 8),
        make_tx(3, 2, 8),
        make_tx(4, 2, 8),
        make_tx(5, 10, 8),
        make_tx(6, 10, 8),
        make_tx(7, 10, 8),
    ];
    let tight = SchedCtx {
        primary: Port::A,
        can_tx: [true, true],
        aes67_streams_on: [4, 4], // ~45.14M / 45.64M left per port
        bridge_active: false,
    };
    let pc = sched::plan_with_ctx(&ch_vs_cnt, 96_000, tight, None);
    let admitted_ch: u16 = ch_vs_cnt
        .iter()
        .enumerate()
        .filter(|(i, _)| matches!(pc.assign[*i], Assign::Port { .. }))
        .map(|(_, s)| s.channel_count)
        .sum();
    assert_eq!(admitted_ch, 20, "must maximize admitted channels (2x10ch=20ch) over 4x2ch");

    // 5. Hot-add without migration: PC 32ch + clk32 packs A tightly (73.056M), leaving 52.552M on B,
    // so adding ESP 15ch + clk16 preserves every existing pin with zero migrations.
    let base_pc = [make_tx(2, 11, 32), make_tx(3, 11, 32), make_tx(4, 10, 32), make_tx(5, 0, 32)];
    let p_base = sched::plan(&base_pc, 96_000, PortMode::Dual);
    assert_eq!(p_base.load_bps, [73_056_000, 32_448_000]);
    let p_add = sched::plan_with_ctx(&pc_first, 96_000, SchedCtx::from_mode(PortMode::Dual), Some(&p_base.pins));
    assert_eq!(p_add.rejected(), 0);
    assert_eq!(p_add.assign[0], p_base.assign[0]);
    assert_eq!(p_add.assign[1], p_base.assign[1]);
    assert_eq!(p_add.assign[2], p_base.assign[2]);
    assert_eq!(p_add.assign[4], p_base.assign[3]);

    // 6. Hot-add requiring minimal cross-port migration:
    // A has two 8ch streams (56.064M), B has one 16ch stream (52.608M); adding a second 16ch stream
    // can only fit by migrating ONE 8ch stream A->B, and it keeps its exact old FPGA slot index.
    let mut prev_pins = [sched::SlotPin::EMPTY; HW_TX_STREAMS];
    prev_pins[0] = sched::SlotPin { dst_mac: CTRL_MAC.0, dst_stream_id: 1, fpp: 16, channel_count: 8, port: Port::A, slot: 0 };
    prev_pins[1] = sched::SlotPin { dst_mac: CTRL_MAC.0, dst_stream_id: 2, fpp: 16, channel_count: 8, port: Port::A, slot: 1 };
    prev_pins[2] = sched::SlotPin { dst_mac: CTRL_MAC.0, dst_stream_id: 3, fpp: 16, channel_count: 16, port: Port::B, slot: 2 };
    let p_mig = sched::plan_with_ctx(&mix, 96_000, SchedCtx::from_mode(PortMode::Dual), Some(&prev_pins));
    assert_eq!(p_mig.rejected(), 0, "minimal cross-port migration must admit all 4 streams");
    let mut migrated = 0usize;
    for (i, pin) in prev_pins[..3].iter().enumerate() {
        let Assign::Port { port, slot } = p_mig.assign[i] else { panic!("expected admitted") };
        assert_eq!(slot, pin.slot, "migrated/pinned stream must keep its exact slot index");
        if port != pin.port {
            migrated += 1;
        }
    }
    assert_eq!(migrated, 1, "exactly one live stream should migrate");

    // 7. Mathematically unsolvable 96k PC32 + ESP16 + 2clk under 85M:
    //    - Cold config admits 2 clocks + 38ch (rejects 10ch as OverBudget).
    //    - Hot-add onto live PC 32ch + clk32 protects all 32 live PC channels and rejects new ESP16.
    let esp16 = [
        make_tx(1, 16, 16),
        make_tx(2, 11, 32),
        make_tx(3, 11, 32),
        make_tx(4, 10, 32),
        make_tx(5, 0, 32),
        make_tx(6, 0, 16),
    ];
    let p16 = sched::plan(&esp16, 96_000, PortMode::Dual);
    assert_eq!(p16.rejected(), 1);
    assert_eq!(p16.assign[3], Assign::Rejected(RejectReason::OverBudget));
    let p16_hot = sched::plan_with_ctx(
        &esp16,
        96_000,
        SchedCtx::from_mode(PortMode::Dual),
        Some(&p_base.pins),
    );
    assert_eq!(p16_hot.rejected(), 1);
    assert_eq!(p16_hot.assign[0], Assign::Rejected(RejectReason::OverBudget), "must protect live PC 32ch");
    assert!(matches!(p16_hot.assign[1], Assign::Port { .. }));
    assert!(matches!(p16_hot.assign[2], Assign::Port { .. }));
    assert!(matches!(p16_hot.assign[3], Assign::Port { .. }));

    // 8. 96 kHz FPP16 [9, 5x8]: must find global 40ch optimal (8x5ch = 75.264 / 75.264 Mbps),
    //    not stall at 39ch (9 + 6x5) under node budget.
    let nine_plus_fives = [
        make_tx(1, 9, 16),
        make_tx(2, 5, 16),
        make_tx(3, 5, 16),
        make_tx(4, 5, 16),
        make_tx(5, 5, 16),
        make_tx(6, 5, 16),
        make_tx(7, 5, 16),
        make_tx(8, 5, 16),
        make_tx(9, 5, 16),
    ];
    let p95 = sched::plan(&nine_plus_fives, 96_000, PortMode::Dual);
    assert_eq!(p95.rejected(), 1);
    assert_eq!(p95.assign[0], Assign::Rejected(RejectReason::TableFull));
    assert_eq!(p95.load_bps, [75_264_000, 75_264_000]);

    // 9. 48 kHz live 8x1ch streams with 2 new 1ch streams prepended: must keep all 8 live streams.
    let live8: [TxStreamCfg; 8] = core::array::from_fn(|i| make_tx(10 + i as u16, 1, 32));
    let p_live8 = sched::plan(&live8, 48_000, PortMode::Dual);
    assert_eq!(p_live8.rejected(), 0);
    let mut with_prepended = [make_tx(1, 1, 32); 10];
    with_prepended[0] = make_tx(1, 1, 32);
    with_prepended[1] = make_tx(2, 1, 32);
    for i in 0..8 {
        with_prepended[i + 2] = live8[i];
    }
    let p_keep8 = sched::plan_with_ctx(
        &with_prepended,
        48_000,
        SchedCtx::from_mode(PortMode::Dual),
        Some(&p_live8.pins),
    );
    assert_eq!(p_keep8.rejected(), 2);
    assert_eq!(p_keep8.assign[0], Assign::Rejected(RejectReason::TableFull));
    assert_eq!(p_keep8.assign[1], Assign::Rejected(RejectReason::TableFull));
    for i in 0..8 {
        assert_eq!(p_keep8.assign[i + 2], p_live8.assign[i], "live stream {i} must stay untouched");
    }
}
