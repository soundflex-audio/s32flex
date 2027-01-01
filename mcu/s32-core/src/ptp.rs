//! PTPv2 (IEEE 1588-2008) E2E Two-Step clock over IPv4 multicast `224.0.1.129:319/320`, Domain 0.
//!
//! Uses exact 49.152 MHz tick math (`delta_ns = delta_ticks * 15625 / 768` with remainder),
//! single-flight `tx_ts_arm` shared cleanly between Master `Sync` and Slave `Delay_Req`,
//! and emits phase error ticks to drive `ClockServo::on_phase_error_ticks` ONLY when
//! `Primary == AES67`.

use crate::fpga::{FpgaPort, Port, TxSubmit, MAX_FRAME};
use crate::smart_port::{ipv4_header_checksum, ETHERTYPE_IPV4};

pub const PTP_MCAST_IP: [u8; 4] = [224, 0, 1, 129];
pub const PTP_MCAST_MAC: [u8; 6] = [0x01, 0x00, 0x5E, 0x00, 0x01, 0x81];
pub const PTP_EVENT_PORT: u16 = 319;
pub const PTP_GENERAL_PORT: u16 = 320;
pub const PTP_DOMAIN: u8 = 0;

const MSG_SYNC: u8 = 0x0;
const MSG_DELAY_REQ: u8 = 0x1;
const MSG_FOLLOW_UP: u8 = 0x8;
const MSG_DELAY_RESP: u8 = 0x9;
const MSG_ANNOUNCE: u8 = 0xB;

const NS_NUM_48K: u64 = 15_625;
const NS_DEN_48K: u64 = 768;
const NS_NUM_44K1: u64 = 78_125;
const NS_DEN_44K1: u64 = 3_528;

const MASTER_ANNOUNCE_MS: u32 = 1_000;
const MASTER_SYNC_MS: u32 = 250;
const SLAVE_DELAY_REQ_MS: u32 = 1_000;
const GM_TIMEOUT_MS: u32 = 3_500;
const TX_TS_TIMEOUT_MS: u32 = 80;
const STEP_THRESHOLD_NS: i64 = 2_000_000; // 2 ms triggers epoch step instead of PI pull
const DELAY_RESP_QUEUE_CAP: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PtpRole {
    Listening,
    Slave,
    Master,
}

impl PtpRole {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Listening => "listen",
            Self::Slave => "slave",
            Self::Master => "master",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GmPriority {
    pub priority1: u8,
    pub clock_class: u8,
    pub clock_accuracy: u8,
    pub variance: u16,
    pub priority2: u8,
    pub clock_id: [u8; 8],
}

impl GmPriority {
    pub fn own(mac: [u8; 6], force_master: bool) -> Self {
        Self {
            priority1: if force_master { 128 } else { 248 },
            clock_class: 248,
            clock_accuracy: 0xFE,
            variance: 0xFFFF,
            priority2: 128,
            clock_id: clock_id_from_mac(mac),
        }
    }

    /// True if `self` wins BMCA over `other` (lower tuple is better).
    pub fn is_better_than(&self, other: &Self) -> bool {
        (
            self.priority1,
            self.clock_class,
            self.clock_accuracy,
            self.variance,
            self.priority2,
            self.clock_id,
        ) < (
            other.priority1,
            other.clock_class,
            other.clock_accuracy,
            other.variance,
            other.priority2,
            other.clock_id,
        )
    }
}

pub const fn clock_id_from_mac(mac: [u8; 6]) -> [u8; 8] {
    [mac[0], mac[1], mac[2], 0xFF, 0xFE, mac[3], mac[4], mac[5]]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TxTsFlight {
    None,
    MasterSync { seq: u16, armed_ms: u32 },
    SlaveDelayReq { seq: u16, armed_ms: u32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PtpOutcome {
    None,
    PhaseErrorTicks(i64),
    Stepped,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct PendingSync {
    src_port_id: [u8; 10],
    seq_id: u16,
    t2_ns: i64,
    sync_corr_ns: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct PendingDelayResp {
    seq_id: u16,
    req_port_id: [u8; 10],
    t4_ns: i64,
    corr_raw: [u8; 8],
}

pub struct PtpEngine {
    mac: [u8; 6],
    own_id: [u8; 8],
    role: PtpRole,
    force_master: bool,
    gm: Option<GmPriority>,
    upstream_port_id: Option<[u8; 10]>,
    last_gm_ms: u32,

    // Exact incremental tick -> ns converter (delta * 15625 / 768 with remainder 0..767)
    base_tick: u64,
    base_ns: u64,
    rem: u32,
    sample_rate_hz: u32,
    epoch_offset_ns: i64,

    // Slave E2E state
    pending_sync: Option<PendingSync>,
    t3_seq: Option<u16>,
    t3_ns: i64,
    mean_path_delay_ns: i64,
    last_offset_ns: i64,
    locked_samples: u8,

    // Master/Slave TX sequence & timers
    seq_sync: u16,
    seq_announce: u16,
    seq_delay_req: u16,
    last_sync_tx_ms: u32,
    last_announce_tx_ms: u32,
    last_delay_req_ms: u32,
    tx_flight: TxTsFlight,

    // Master pending Delay_Resp queue (retains responses when FPGA TX is busy)
    delay_resp_q: [Option<PendingDelayResp>; DELAY_RESP_QUEUE_CAP],
    delay_resp_head: usize,
    delay_resp_len: usize,
}

impl PtpEngine {
    pub const fn new() -> Self {
        Self {
            mac: [0; 6],
            own_id: [0; 8],
            role: PtpRole::Listening,
            force_master: false,
            gm: None,
            upstream_port_id: None,
            last_gm_ms: 0,
            base_tick: 0,
            base_ns: 0,
            rem: 0,
            sample_rate_hz: 48_000,
            epoch_offset_ns: 0,
            pending_sync: None,
            t3_seq: None,
            t3_ns: 0,
            mean_path_delay_ns: 0,
            last_offset_ns: 0,
            locked_samples: 0,
            seq_sync: 0,
            seq_announce: 0,
            seq_delay_req: 0,
            last_sync_tx_ms: 0,
            last_announce_tx_ms: 0,
            last_delay_req_ms: 0,
            tx_flight: TxTsFlight::None,
            delay_resp_q: [None; DELAY_RESP_QUEUE_CAP],
            delay_resp_head: 0,
            delay_resp_len: 0,
        }
    }

    pub fn init(&mut self, mac: [u8; 6], start_tick: u64, force_master: bool) {
        self.mac = mac;
        self.own_id = clock_id_from_mac(mac);
        self.force_master = force_master;
        self.role = if force_master { PtpRole::Master } else { PtpRole::Listening };
        self.gm = None;
        self.upstream_port_id = None;
        self.base_tick = start_tick;
        self.base_ns = 0;
        self.rem = 0;
        self.epoch_offset_ns = 0;
        self.pending_sync = None;
        self.t3_seq = None;
        self.mean_path_delay_ns = 0;
        self.last_offset_ns = 0;
        self.locked_samples = 0;
        self.tx_flight = TxTsFlight::None;
        self.clear_delay_resp_queue();
    }

    pub fn set_force_master(&mut self, force_master: bool) {
        if self.force_master != force_master {
            self.force_master = force_master;
            self.gm = None;
            self.upstream_port_id = None;
            self.pending_sync = None;
            self.t3_seq = None;
            self.locked_samples = 0;
            self.clear_delay_resp_queue();
            self.role = if force_master { PtpRole::Master } else { PtpRole::Listening };
        }
    }

    pub const fn upstream_port_id(&self) -> Option<[u8; 10]> {
        self.upstream_port_id
    }

    pub const fn mean_path_delay_ns(&self) -> i64 {
        self.mean_path_delay_ns
    }

    const fn own_port_id(&self) -> [u8; 10] {
        [
            self.own_id[0],
            self.own_id[1],
            self.own_id[2],
            self.own_id[3],
            self.own_id[4],
            self.own_id[5],
            self.own_id[6],
            self.own_id[7],
            0x00,
            0x01,
        ]
    }

    fn clear_delay_resp_queue(&mut self) {
        self.delay_resp_q = [None; DELAY_RESP_QUEUE_CAP];
        self.delay_resp_head = 0;
        self.delay_resp_len = 0;
    }

    fn enqueue_delay_resp(&mut self, item: PendingDelayResp) {
        if self.delay_resp_len >= DELAY_RESP_QUEUE_CAP {
            // Overwrite oldest entry so fresh Delay_Req replies are never blocked.
            self.delay_resp_q[self.delay_resp_head] = Some(item);
            self.delay_resp_head = (self.delay_resp_head + 1) % DELAY_RESP_QUEUE_CAP;
        } else {
            let tail = (self.delay_resp_head + self.delay_resp_len) % DELAY_RESP_QUEUE_CAP;
            self.delay_resp_q[tail] = Some(item);
            self.delay_resp_len += 1;
        }
    }

    pub const fn role(&self) -> PtpRole {
        self.role
    }

    pub const fn is_locked(&self) -> bool {
        match self.role {
            PtpRole::Master => true,
            PtpRole::Slave => self.locked_samples >= 4,
            PtpRole::Listening => false,
        }
    }

    pub const fn last_offset_ns(&self) -> i64 {
        self.last_offset_ns
    }

    pub const fn gm_clock_id(&self) -> [u8; 8] {
        match self.gm {
            Some(g) => g.clock_id,
            None => self.own_id,
        }
    }

    pub fn set_sample_rate(&mut self, hz: u32) {
        let rate = match hz {
            44_100 | 48_000 | 88_200 | 96_000 => hz,
            _ => 48_000,
        };
        if self.sample_rate_hz != rate {
            let old_den = self.ns_ratio().1;
            self.sample_rate_hz = rate;
            if self.ns_ratio().1 != old_den {
                self.rem = 0;
            }
            self.locked_samples = 0;
        }
    }

    const fn tick_shift(&self) -> u32 {
        if self.sample_rate_hz >= 88_200 { 9 } else { 10 }
    }

    const fn ns_ratio(&self) -> (u64, u64) {
        if matches!(self.sample_rate_hz, 44_100 | 88_200) {
            (NS_NUM_44K1, NS_DEN_44K1)
        } else {
            (NS_NUM_48K, NS_DEN_48K)
        }
    }

    /// Advance exact tick-to-nanosecond accumulator with remainder for 49.152 or 45.1584 MHz `PLL_OUT`.
    pub fn advance_tick(&mut self, tick: u64) -> u64 {
        let delta = tick.wrapping_sub(self.base_tick);
        if delta > (1u64 << 63) {
            self.base_tick = tick;
            return self.base_ns;
        }
        let (ns_num, ns_den) = self.ns_ratio();
        let num = u128::from(delta) * u128::from(ns_num) + u128::from(self.rem);
        self.base_ns = self.base_ns.wrapping_add((num / u128::from(ns_den)) as u64);
        self.rem = (num % u128::from(ns_den)) as u32;
        self.base_tick = tick;
        self.base_ns
    }

    /// Convert an arbitrary nearby tick (past or future) to local PTP nanoseconds.
    pub fn ptp_ns_at(&self, tick: u64) -> i64 {
        let (ns_num, ns_den) = self.ns_ratio();
        let local_ns = if tick >= self.base_tick {
            let d = tick - self.base_tick;
            let num = u128::from(d) * u128::from(ns_num) + u128::from(self.rem);
            self.base_ns.wrapping_add((num / u128::from(ns_den)) as u64)
        } else {
            let back = self.base_tick - tick;
            let num = u128::from(back) * u128::from(ns_num);
            let sub_ns = ((num + u128::from(ns_den - 1).saturating_sub(u128::from(self.rem)))
                / u128::from(ns_den)) as u64;
            self.base_ns.saturating_sub(sub_ns)
        };
        (local_ns as i64).wrapping_add(self.epoch_offset_ns)
    }

    /// Compute RTP timestamp at `self.sample_rate_hz` (`floor(ptp_ns * rate / 1e9)` mod 2^32).
    /// Evaluates in the exact rational tick domain to avoid 1 ns truncation jitter and negative-ns wrap.
    pub fn rtp_ts_at(&self, tick: u64) -> u32 {
        let (ns_num, ns_den) = self.ns_ratio();
        let shift = self.tick_shift();
        let mask = (1u64 << shift) - 1;
        let rate = i128::from(self.sample_rate_hz);
        let den = i128::from(ns_den);
        let scale = 1_000_000_000u128 * u128::from(ns_den);

        // For all supported rates, `ns_num * rate * (1 << shift) == 1e9 * ns_den`.
        let whole_samples = (tick >> shift).wrapping_sub(self.base_tick >> shift) as u32;
        let sub_tick = i128::from((tick & mask) as i64 - (self.base_tick & mask) as i64);
        let total_ns = i128::from(self.base_ns) + i128::from(self.epoch_offset_ns);
        let num = total_ns * (den * rate)
            + i128::from(self.rem) * rate
            + sub_tick * (i128::from(ns_num) * rate);
        whole_samples.wrapping_add(floor_div_i128_u128(num, scale))
    }

    /// Compute `REG_AES67_TX_PTP_OFF` = `rtp_ts(tick_aligned) - (tick >> shift)`.
    /// Anchors `tick` to the `2^shift`-tick sample boundary so polling phase cannot cause ±1 jitter.
    pub fn tx_ptp_offset(&self, tick: u64) -> u32 {
        let shift = self.tick_shift();
        let aligned = tick & !((1u64 << shift) - 1);
        self.rtp_ts_at(aligned).wrapping_sub((aligned >> shift) as u32)
    }

    /// Compute `REG_AES67_RX_OFF` = `rtp_ts(tick_aligned) - st_now`.
    /// Anchors `tick` to the `2^shift`-tick sample boundary to avoid sub-sample ±1 jitter
    /// while `phase[9:0] == cycles[9:0]`.
    pub fn rx_ptp_offset(&self, tick: u64, st_now: u32) -> u32 {
        let shift = self.tick_shift();
        let aligned = tick & !((1u64 << shift) - 1);
        self.rtp_ts_at(aligned).wrapping_sub(st_now)
    }

    /// Poll single-flight `tx_ts_arm` completion and periodic Master/Slave transmissions.
    pub fn poll<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        now_tick: u64,
        src_ip: [u8; 4],
        tx_port: Port,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        self.advance_tick(now_tick);

        if let Some((_ts_port, ts_tick)) = fpga.read_tx_ts() {
            match self.tx_flight {
                TxTsFlight::MasterSync { seq, .. } => {
                    let t1_ns = self.ptp_ns_at(ts_tick);
                    let len = encode_ptp_udp(
                        self.mac,
                        src_ip,
                        PTP_GENERAL_PORT,
                        MSG_FOLLOW_UP,
                        self.own_id,
                        seq,
                        0x00,
                        t1_ns,
                        [0; 8],
                        None,
                        None,
                        tx_buf,
                    );
                    let _ = fpga.tx_send_ts(&tx_buf[..len], tx_port, false);
                    self.tx_flight = TxTsFlight::None;
                }
                TxTsFlight::SlaveDelayReq { seq, .. } => {
                    self.t3_seq = Some(seq);
                    self.t3_ns = self.ptp_ns_at(ts_tick);
                    self.tx_flight = TxTsFlight::None;
                }
                TxTsFlight::None => {}
            }
        } else {
            let timed_out = match self.tx_flight {
                TxTsFlight::MasterSync { armed_ms, .. } | TxTsFlight::SlaveDelayReq { armed_ms, .. } => {
                    now_ms.wrapping_sub(armed_ms) >= TX_TS_TIMEOUT_MS
                }
                TxTsFlight::None => false,
            };
            if timed_out {
                self.tx_flight = TxTsFlight::None;
            }
        }

        if self.force_master {
            self.role = PtpRole::Master;
            self.gm = None;
            self.upstream_port_id = None;
            self.pending_sync = None;
        } else if self.role != PtpRole::Master && now_ms.wrapping_sub(self.last_gm_ms) >= GM_TIMEOUT_MS {
            self.role = PtpRole::Master;
            self.gm = None;
            self.upstream_port_id = None;
            self.pending_sync = None;
            self.t3_seq = None;
            self.locked_samples = 0;
        }

        if self.role != PtpRole::Master {
            self.clear_delay_resp_queue();
        }

        if src_ip == [0, 0, 0, 0] {
            return;
        }

        match self.role {
            PtpRole::Master => {
                while self.delay_resp_len > 0 {
                    let Some(resp) = self.delay_resp_q[self.delay_resp_head] else {
                        self.delay_resp_len = 0;
                        break;
                    };
                    let len = encode_ptp_udp(
                        self.mac,
                        src_ip,
                        PTP_GENERAL_PORT,
                        MSG_DELAY_RESP,
                        self.own_id,
                        resp.seq_id,
                        0x03,
                        resp.t4_ns,
                        resp.corr_raw,
                        Some(&resp.req_port_id),
                        None,
                        tx_buf,
                    );
                    match fpga.tx_send_ts(&tx_buf[..len], tx_port, false) {
                        TxSubmit::Sent | TxSubmit::Aborted => {
                            self.delay_resp_q[self.delay_resp_head] = None;
                            self.delay_resp_head = (self.delay_resp_head + 1) % DELAY_RESP_QUEUE_CAP;
                            self.delay_resp_len -= 1;
                        }
                        TxSubmit::Busy => break,
                    }
                }

                if now_ms.wrapping_sub(self.last_announce_tx_ms) >= MASTER_ANNOUNCE_MS {
                    let seq = self.seq_announce;
                    self.seq_announce = self.seq_announce.wrapping_add(1);
                    let prio = GmPriority::own(self.mac, self.force_master);
                    let len = encode_ptp_udp(
                        self.mac,
                        src_ip,
                        PTP_GENERAL_PORT,
                        MSG_ANNOUNCE,
                        self.own_id,
                        seq,
                        0x05,
                        self.ptp_ns_at(now_tick),
                        [0; 8],
                        None,
                        Some(&prio),
                        tx_buf,
                    );
                    if fpga.tx_send_ts(&tx_buf[..len], tx_port, false) == TxSubmit::Sent {
                        self.last_announce_tx_ms = now_ms;
                    }
                }
                if self.tx_flight == TxTsFlight::None
                    && now_ms.wrapping_sub(self.last_sync_tx_ms) >= MASTER_SYNC_MS
                {
                    let seq = self.seq_sync;
                    self.seq_sync = self.seq_sync.wrapping_add(1);
                    let len = encode_ptp_udp(
                        self.mac,
                        src_ip,
                        PTP_EVENT_PORT,
                        MSG_SYNC,
                        self.own_id,
                        seq,
                        0x00,
                        0,
                        [0; 8],
                        None,
                        None,
                        tx_buf,
                    );
                    if fpga.tx_send_ts(&tx_buf[..len], tx_port, true) == TxSubmit::Sent {
                        self.last_sync_tx_ms = now_ms;
                        self.tx_flight = TxTsFlight::MasterSync { seq, armed_ms: now_ms };
                    }
                }
            }
            PtpRole::Slave => {
                if self.tx_flight == TxTsFlight::None
                    && now_ms.wrapping_sub(self.last_delay_req_ms) >= SLAVE_DELAY_REQ_MS
                {
                    let seq = self.seq_delay_req;
                    self.seq_delay_req = self.seq_delay_req.wrapping_add(1);
                    let len = encode_ptp_udp(
                        self.mac,
                        src_ip,
                        PTP_EVENT_PORT,
                        MSG_DELAY_REQ,
                        self.own_id,
                        seq,
                        0x01,
                        0,
                        [0; 8],
                        None,
                        None,
                        tx_buf,
                    );
                    if fpga.tx_send_ts(&tx_buf[..len], tx_port, true) == TxSubmit::Sent {
                        self.last_delay_req_ms = now_ms;
                        self.tx_flight = TxTsFlight::SlaveDelayReq { seq, armed_ms: now_ms };
                    }
                }
            }
            PtpRole::Listening => {}
        }
    }

    /// Process an incoming PTPv2 UDP payload (ports 319/320).
    pub fn on_udp(&mut self, now_ms: u32, rx_ts_tick: u64, payload: &[u8]) -> PtpOutcome {
        if payload.len() < 44 {
            return PtpOutcome::None;
        }
        let msg_type = payload[0] & 0x0F;
        let version = payload[1] & 0x0F;
        let domain = payload[4];
        if version != 2 || domain != PTP_DOMAIN {
            return PtpOutcome::None;
        }
        let mut src_port_id = [0u8; 10];
        src_port_id.copy_from_slice(&payload[20..30]);
        if src_port_id[..8] == self.own_id {
            return PtpOutcome::None;
        }
        let seq_id = u16::from_be_bytes([payload[30], payload[31]]);
        let mut corr_raw = [0u8; 8];
        corr_raw.copy_from_slice(&payload[8..16]);
        let corr_ns = i64::from_be_bytes(corr_raw) >> 16;

        match msg_type {
            MSG_ANNOUNCE if payload.len() >= 64 => {
                if self.force_master {
                    return PtpOutcome::None;
                }
                let mut gm_id = [0u8; 8];
                gm_id.copy_from_slice(&payload[53..61]);
                let cand = GmPriority {
                    priority1: payload[47],
                    clock_class: payload[48],
                    clock_accuracy: payload[49],
                    variance: u16::from_be_bytes([payload[50], payload[51]]),
                    priority2: payload[52],
                    clock_id: gm_id,
                };
                let own = GmPriority::own(self.mac, false);
                if cand.is_better_than(&own) {
                    let take = match self.gm {
                        None => true,
                        Some(cur) => {
                            cand.is_better_than(&cur)
                                || (cand.clock_id == cur.clock_id
                                    && (self.upstream_port_id == Some(src_port_id)
                                        || (cand == cur
                                            && self
                                                .upstream_port_id
                                                .map_or(true, |u| src_port_id < u))))
                        }
                    };
                    if take {
                        let gm_changed = self.gm.map(|g| g.clock_id) != Some(cand.clock_id);
                        let upstream_changed = self.upstream_port_id != Some(src_port_id);
                        if gm_changed || upstream_changed {
                            self.pending_sync = None;
                            self.t3_seq = None;
                            self.mean_path_delay_ns = 0;
                            if gm_changed {
                                self.locked_samples = 0;
                            }
                        }
                        self.gm = Some(cand);
                        self.upstream_port_id = Some(src_port_id);
                        self.role = PtpRole::Slave;
                        self.last_gm_ms = now_ms;
                        self.clear_delay_resp_queue();
                    }
                }
                PtpOutcome::None
            }
            MSG_SYNC => {
                if self.role != PtpRole::Slave || self.upstream_port_id != Some(src_port_id) {
                    return PtpOutcome::None;
                }
                let two_step = (payload[6] & 0x02) != 0;
                let t2_ns = self.ptp_ns_at(rx_ts_tick);
                if !two_step {
                    self.pending_sync = None;
                    let t1_ns = decode_ptp_ts(&payload[34..44]).saturating_add(corr_ns);
                    return self.on_sync_pair(t1_ns, t2_ns);
                }
                self.pending_sync = Some(PendingSync {
                    src_port_id,
                    seq_id,
                    t2_ns,
                    sync_corr_ns: corr_ns,
                });
                PtpOutcome::None
            }
            MSG_FOLLOW_UP => {
                if self.role != PtpRole::Slave || self.upstream_port_id != Some(src_port_id) {
                    return PtpOutcome::None;
                }
                let Some(ps) = self.pending_sync else {
                    return PtpOutcome::None;
                };
                if ps.src_port_id != src_port_id || ps.seq_id != seq_id {
                    return PtpOutcome::None;
                }
                self.pending_sync = None;
                let total_corr_ns = ps.sync_corr_ns.saturating_add(corr_ns);
                let t1_ns = decode_ptp_ts(&payload[34..44]).saturating_add(total_corr_ns);
                self.on_sync_pair(t1_ns, ps.t2_ns)
            }
            MSG_DELAY_REQ => {
                if self.role == PtpRole::Master {
                    let t4_ns = self.ptp_ns_at(rx_ts_tick);
                    self.enqueue_delay_resp(PendingDelayResp {
                        seq_id,
                        req_port_id: src_port_id,
                        t4_ns,
                        corr_raw,
                    });
                }
                PtpOutcome::None
            }
            MSG_DELAY_RESP if payload.len() >= 54 => {
                if self.role != PtpRole::Slave
                    || self.upstream_port_id != Some(src_port_id)
                    || self.t3_seq != Some(seq_id)
                {
                    return PtpOutcome::None;
                }
                if payload[44..54] != self.own_port_id() {
                    return PtpOutcome::None;
                }
                self.t3_seq = None;
                let t4_ns = decode_ptp_ts(&payload[34..44]).saturating_sub(corr_ns);
                let d_s2m = t4_ns.saturating_sub(self.t3_ns);
                let d_m2s = self.last_offset_ns.saturating_add(self.mean_path_delay_ns);
                let raw_delay = (d_m2s.saturating_add(d_s2m)) / 2;
                if (0..=5_000_000).contains(&raw_delay) {
                    self.mean_path_delay_ns = if self.mean_path_delay_ns == 0 {
                        raw_delay
                    } else {
                        (self.mean_path_delay_ns * 3 + raw_delay) / 4
                    };
                }
                PtpOutcome::None
            }
            _ => PtpOutcome::None,
        }
    }

    fn on_sync_pair(&mut self, t1_ns: i64, t2_ns: i64) -> PtpOutcome {
        let offset_ns = t2_ns.saturating_sub(t1_ns).saturating_sub(self.mean_path_delay_ns);
        self.last_offset_ns = offset_ns;
        if offset_ns.abs() > STEP_THRESHOLD_NS {
            self.epoch_offset_ns = self.epoch_offset_ns.wrapping_sub(offset_ns);
            self.locked_samples = 0;
            return PtpOutcome::Stepped;
        }
        if offset_ns.abs() < 50_000 {
            self.locked_samples = self.locked_samples.saturating_add(1).min(16);
        } else {
            self.locked_samples = 0;
        }
        // Convert ns offset to PLL_OUT ticks using active rate family ratio.
        let (ns_num, ns_den) = self.ns_ratio();
        let err_ticks = (i128::from(offset_ns) * i128::from(ns_den) / i128::from(ns_num)) as i64;
        PtpOutcome::PhaseErrorTicks(err_ticks)
    }
}

impl Default for PtpEngine {
    fn default() -> Self {
        Self::new()
    }
}

fn floor_div_i128_u128(num: i128, den: u128) -> u32 {
    let mag = num.unsigned_abs();
    let q = (mag / den) as u32;
    if num >= 0 {
        q
    } else if mag % den == 0 {
        q.wrapping_neg()
    } else {
        q.wrapping_neg().wrapping_sub(1)
    }
}

fn decode_ptp_ts(b: &[u8]) -> i64 {
    let sec = ((u64::from(b[0]) << 40)
        | (u64::from(b[1]) << 32)
        | (u64::from(b[2]) << 24)
        | (u64::from(b[3]) << 16)
        | (u64::from(b[4]) << 8)
        | u64::from(b[5])) as i64;
    let ns = u32::from_be_bytes([b[6], b[7], b[8], b[9]]) as i64;
    sec.saturating_mul(1_000_000_000).saturating_add(ns)
}

fn encode_ptp_ts(ns_total: i64, out: &mut [u8]) {
    let clamped = ns_total.max(0) as u64;
    let sec = clamped / 1_000_000_000;
    let ns = (clamped % 1_000_000_000) as u32;
    out[0] = (sec >> 40) as u8;
    out[1] = (sec >> 32) as u8;
    out[2] = (sec >> 24) as u8;
    out[3] = (sec >> 16) as u8;
    out[4] = (sec >> 8) as u8;
    out[5] = sec as u8;
    out[6..10].copy_from_slice(&ns.to_be_bytes());
}

#[allow(clippy::too_many_arguments)]
fn encode_ptp_udp(
    src_mac: [u8; 6],
    src_ip: [u8; 4],
    udp_port: u16,
    msg_type: u8,
    clock_id: [u8; 8],
    seq_id: u16,
    control: u8,
    ts_ns: i64,
    corr_raw: [u8; 8],
    req_port_id: Option<&[u8; 10]>,
    announce_prio: Option<&GmPriority>,
    out: &mut [u8; MAX_FRAME],
) -> usize {
    let ptp_len = if announce_prio.is_some() {
        64
    } else if req_port_id.is_some() {
        54
    } else {
        44
    };
    let udp_len = 8 + ptp_len;
    let ip_len = 20 + udp_len;
    let total = (14 + ip_len).max(60);
    out[..total].fill(0);

    out[0..6].copy_from_slice(&PTP_MCAST_MAC);
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());

    out[14] = 0x45;
    out[15] = 0xB8; // DSCP EF (46) for PTP
    out[16..18].copy_from_slice(&(ip_len as u16).to_be_bytes());
    out[22] = 1; // TTL 1
    out[23] = 17; // UDP
    out[26..30].copy_from_slice(&src_ip);
    out[30..34].copy_from_slice(&PTP_MCAST_IP);
    let csum = ipv4_header_checksum(&out[14..34]);
    out[24..26].copy_from_slice(&csum.to_be_bytes());

    out[34..36].copy_from_slice(&udp_port.to_be_bytes());
    out[36..38].copy_from_slice(&udp_port.to_be_bytes());
    out[38..40].copy_from_slice(&(udp_len as u16).to_be_bytes());

    let p = &mut out[42..42 + ptp_len];
    p[0] = msg_type & 0x0F;
    p[1] = 2; // PTPv2
    p[2..4].copy_from_slice(&(ptp_len as u16).to_be_bytes());
    p[4] = PTP_DOMAIN;
    p[6] = if msg_type == MSG_SYNC { 0x02 } else { 0x00 }; // twoStepFlag
    p[8..16].copy_from_slice(&corr_raw);
    p[20..28].copy_from_slice(&clock_id);
    p[28..30].copy_from_slice(&1u16.to_be_bytes()); // sourcePortId = 1
    p[30..32].copy_from_slice(&seq_id.to_be_bytes());
    p[32] = control;
    p[33] = if msg_type == MSG_SYNC || msg_type == MSG_FOLLOW_UP { 0xFE } else { 0x00 }; // logMsgInterval
    encode_ptp_ts(ts_ns, &mut p[34..44]);
    if let Some(req) = req_port_id {
        p[44..54].copy_from_slice(req);
    }
    if let Some(prio) = announce_prio {
        p[47] = prio.priority1;
        p[48] = prio.clock_class;
        p[49] = prio.clock_accuracy;
        p[50..52].copy_from_slice(&prio.variance.to_be_bytes());
        p[52] = prio.priority2;
        p[53..61].copy_from_slice(&prio.clock_id);
        p[63] = 0xA0; // timeSource = INTERNAL_OSCILLATOR
    }
    total
}
