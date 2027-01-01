//! Smart Dual-Port manager (`AutoSafe` + explicit policies, A/B symmetric).
//!
//! Coordinates LACP 2-step handshake, passive/active AES50 A/B blind-plug detection,
//! dual-MAC `DHCP Discover` topology classification, unified RFC 5227 `ARP Probe`
//! fallback, hardware safety breaker latches, and serialized `ctrl_ram` TX submission.

use crate::config::PortPolicy;
use crate::fpga::{FpgaPort, LinkStatus, Port, TxSubmit, MAX_FRAME};
use crate::regs::*;

pub const ETHERTYPE_ARP: u16 = 0x0806;
pub const ETHERTYPE_IPV4: u16 = 0x0800;
pub const ETHERTYPE_LACP: u16 = 0x8809;
pub const LACP_DST_MAC: [u8; 6] = [0x01, 0x80, 0xC2, 0x00, 0x00, 0x02];

const LACP_ACT_ACTIVITY: u8 = 1 << 0;
const LACP_ACT_SHORT_TO: u8 = 1 << 1;
const LACP_ACT_AGG: u8 = 1 << 2;
const LACP_ACT_SYNC: u8 = 1 << 3;
const LACP_ACT_COLLECT: u8 = 1 << 4;
const LACP_ACT_DISTRIB: u8 = 1 << 5;

const LACP_TX_INTERVAL_MS: u32 = 1_000;
const LACP_SHORT_TIMEOUT_MS: u32 = 3_000;
const DHCP_CLASSIFY_TIMEOUT_MS: u32 = 600;
const FOLLOWUP_TIMEOUT_MS: u32 = 250;
const ARP_PROBE_TIMEOUT_MS: u32 = 180;
const AES50_QUIET_DELAY_MS: u32 = 300;
const AES50_PROBE_DWELL_MS: u32 = 20; // >= 15 ms after HW 10 ms counter clear
const AES50_TRIAL_TIMEOUT_MS: u32 = 200;
const AES50_PASSIVE_TIMEOUT_MS: u32 = 500;
const AES50_PROBE_BUDGET_INIT: u8 = 4;

/// Derive probe-only slave MAC `MAC_S` (`02:D3:...`) by flipping bit 39 of `MAC_M` (`02:53:...`).
pub const fn slave_mac(mac_m: [u8; 6]) -> [u8; 6] {
    [mac_m[0], mac_m[1] ^ 0x80, mac_m[2], mac_m[3], mac_m[4], mac_m[5]]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StandbyReason {
    Policy,
    LoopEcho,
    DupBcast,
    SwFlap,
    PortIsolation,
    LacpLost,
    UpgradeLocked,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EffectivePortRole {
    Single(Port),
    Probing { active: Port },
    ActiveStandby { active: Port, reason: StandbyReason },
    Lacp { primary: Port },
    StaticLag { primary: Port },
    DaisyChainSwitch { primary: Port },
    Aes50 { aes50_port: Port, eth_port: Port, master: bool, trial: bool },
}

impl EffectivePortRole {
    pub const fn primary_eth(self) -> Port {
        match self {
            Self::Single(p)
            | Self::Probing { active: p }
            | Self::ActiveStandby { active: p, .. }
            | Self::Lacp { primary: p }
            | Self::StaticLag { primary: p }
            | Self::DaisyChainSwitch { primary: p }
            | Self::Aes50 { eth_port: p, .. } => p,
        }
    }

    pub const fn can_tx(self, port: Port) -> bool {
        match self {
            Self::Lacp { .. } | Self::StaticLag { .. } => true,
            Self::Single(p)
            | Self::Probing { active: p }
            | Self::ActiveStandby { active: p, .. }
            | Self::DaisyChainSwitch { primary: p }
            | Self::Aes50 { eth_port: p, .. } => matches!(
                (p, port),
                (Port::A, Port::A) | (Port::B, Port::B)
            ),
        }
    }

    pub const fn is_dual_lag(self) -> bool {
        matches!(self, Self::Lacp { .. } | Self::StaticLag { .. })
    }

    pub const fn is_bridge(self) -> bool {
        matches!(self, Self::DaisyChainSwitch { .. })
    }

    pub const fn aes50_info(self) -> Option<(Port, bool, bool)> {
        match self {
            Self::Aes50 { aes50_port, master, trial, .. } => Some((aes50_port, master, trial)),
            _ => None,
        }
    }

    pub const fn sg_rx_masked(self, port: Port) -> bool {
        match self {
            Self::Lacp { .. } | Self::StaticLag { .. } => false,
            Self::Single(p)
            | Self::Probing { active: p }
            | Self::ActiveStandby { active: p, .. }
            | Self::DaisyChainSwitch { primary: p }
            | Self::Aes50 { eth_port: p, .. } => !matches!(
                (p, port),
                (Port::A, Port::A) | (Port::B, Port::B)
            ),
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Single(Port::A) => "single_a",
            Self::Single(Port::B) => "single_b",
            Self::Probing { .. } => "probing",
            Self::ActiveStandby { .. } => "standby",
            Self::Lacp { .. } => "lacp",
            Self::StaticLag { .. } => "static_lag",
            Self::DaisyChainSwitch { .. } => "switch",
            Self::Aes50 { aes50_port: Port::A, master: true, .. } => "aes50_a_m",
            Self::Aes50 { aes50_port: Port::A, master: false, .. } => "aes50_a_s",
            Self::Aes50 { aes50_port: Port::B, master: true, .. } => "aes50_b_m",
            Self::Aes50 { aes50_port: Port::B, master: false, .. } => "aes50_b_s",
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PortHwState {
    pub links: LinkStatus,
    pub smart_stat: u32,
    pub smart_bcast: u32,
    pub ctrl_drops: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortHwDirectives {
    pub a_tx: bool,
    pub b_tx: bool,
    pub a_rx: bool,
    pub b_rx: bool,
    pub switch_fwd_en: bool,
    pub aes50_en: bool,
    pub aes50_port: Port,
    pub aes50_master: bool,
    pub aes50_clk_rx_en: bool,
    pub probe_clk_en_a: bool,
    pub probe_clk_en_b: bool,
    pub probe_pair: bool,
    pub sg_rx_mask_a: bool,
    pub sg_rx_mask_b: bool,
    pub clear_mask: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DhcpOfferInfo {
    pub yiaddr: [u8; 4],
    pub server_ip: [u8; 4],
    pub mask: [u8; 4],
    pub gw: [u8; 4],
    pub lease_s: u32,
    pub xid: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ProbeTx {
    Lacpdu(Port),
    DhcpDiscover { port: Port, use_mac_s: bool, xid: u32 },
    ArpProbe { port: Port, target_ip: [u8; 4] },
}

#[derive(Clone, Copy, Debug, Default)]
struct LacpPartner {
    seen: bool,
    sys_id: [u8; 6],
    sys_prio: u16,
    key: u16,
    port_prio: u16,
    port_num: u16,
    state: u8,
    partner_sys_id: [u8; 6],
    partner_port_num: u16,
    last_rx_ms: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ProbePhase {
    Idle,
    DhcpDual { started_ms: u32, ctrl_drops_start: u32 },
    DhcpFollowup { started_ms: u32, xid: u32, ctrl_drops_start: u32 },
    ArpSec { idx: usize, started_ms: u32, ctrl_drops_start: u32 },
    ArpActiveFollowup { idx: usize, started_ms: u32, ctrl_drops_start: u32 },
    ArpActiveVerify { idx: usize, started_ms: u32, ctrl_drops_start: u32 },
    Done,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Aes50ProbeState {
    Idle,
    ActivePair { port: Port, pair: bool, started_ms: u32 },
    TrialMaster { port: Port, started_ms: u32 },
    AttachSlave { port: Port, started_ms: u32 },
    Detaching { next_try_ms: u32 },
}

#[derive(Clone, Copy, Debug)]
struct DhcpOfferObs {
    rx_port: Port,
    server_ip: [u8; 4],
    broadcast: bool,
}

const TX_QUEUE_CAP: usize = 8;
const MAX_ARP_TARGETS: usize = 7;

pub struct SmartPortManager {
    mac_m: [u8; 6],
    mac_s: [u8; 6],
    policy: PortPolicy,
    aes50_pref_master: bool,
    aes50_allowed: bool,
    role: EffectivePortRole,
    active_port: Port,
    active_fixed: bool,
    links: LinkStatus,
    dual_since_ms: u32,
    ever_running: bool,
    breaker_locked: bool,
    pending_lacp_promote: bool,

    // LACP state per port (0=A, 1=B)
    lacp_partner: [LacpPartner; 2],
    lacp_actor_state: [u8; 2],
    last_lacp_tx_ms: u32,

    // Dual-MAC DHCP + RFC 5227 ARP Probe state
    phase: ProbePhase,
    xid_counter: u32,
    net_discover_xid: u32,
    xid_m: u32,
    xid_s: u32,
    offer_m: Option<DhcpOfferObs>,
    offer_s: Option<DhcpOfferObs>,
    retry_count: u8,
    arp_targets: [[u8; 4]; MAX_ARP_TARGETS],
    arp_target_count: usize,
    overheard_peers: [[u8; 4]; 4],
    overheard_count: usize,

    // Quiet-port AES50 probe state
    a50_probe: Aes50ProbeState,
    a50_probe_budget: u8,
    a50_backoff_until_ms: u32,

    // Serialized ctrl_ram TX queue
    tx_queue: [Option<ProbeTx>; TX_QUEUE_CAP],
    tx_head: usize,
    tx_len: usize,
    tx_in_flight: Option<(ProbeTx, u8)>,
    pending_clear: u32,
}

impl SmartPortManager {
    pub const fn new() -> Self {
        Self {
            mac_m: [0; 6],
            mac_s: [0; 6],
            policy: PortPolicy::AutoSafe,
            aes50_pref_master: false,
            aes50_allowed: true,
            role: EffectivePortRole::Single(Port::A),
            active_port: Port::A,
            active_fixed: false,
            links: LinkStatus { a_up: false, b_up: false },
            dual_since_ms: 0,
            ever_running: false,
            breaker_locked: false,
            pending_lacp_promote: false,
            lacp_partner: [
                LacpPartner {
                    seen: false,
                    sys_id: [0; 6],
                    sys_prio: 0,
                    key: 0,
                    port_prio: 0,
                    port_num: 0,
                    state: 0,
                    partner_sys_id: [0; 6],
                    partner_port_num: 0,
                    last_rx_ms: 0,
                };
                2
            ],
            lacp_actor_state: [LACP_ACT_ACTIVITY | LACP_ACT_SHORT_TO | LACP_ACT_AGG; 2],
            last_lacp_tx_ms: 0,
            phase: ProbePhase::Idle,
            xid_counter: 0x5332_1000,
            net_discover_xid: 0,
            xid_m: 0,
            xid_s: 0,
            offer_m: None,
            offer_s: None,
            retry_count: 0,
            arp_targets: [[0; 4]; MAX_ARP_TARGETS],
            arp_target_count: 0,
            overheard_peers: [[0; 4]; 4],
            overheard_count: 0,
            a50_probe: Aes50ProbeState::Idle,
            a50_probe_budget: AES50_PROBE_BUDGET_INIT,
            a50_backoff_until_ms: 0,
            tx_queue: [None; TX_QUEUE_CAP],
            tx_head: 0,
            tx_len: 0,
            tx_in_flight: None,
            pending_clear: 0,
        }
    }

    pub fn init(&mut self, mac_m: [u8; 6], policy: PortPolicy, aes50_pref_master: bool) {
        self.mac_m = mac_m;
        self.mac_s = slave_mac(mac_m);
        self.xid_counter = u32::from_be_bytes([mac_m[2], mac_m[3], mac_m[4], mac_m[5]]) ^ 0x5332_0001;
        self.set_policy(policy, aes50_pref_master);
    }

    pub fn set_policy(&mut self, policy: PortPolicy, aes50_pref_master: bool) {
        self.policy = policy;
        self.aes50_pref_master = aes50_pref_master;
        self.ever_running = false;
        self.breaker_locked = false;
        self.pending_lacp_promote = false;
        self.active_fixed = false;
        self.phase = ProbePhase::Idle;
        self.xid_m = 0;
        self.xid_s = 0;
        self.a50_probe = Aes50ProbeState::Idle;
        self.a50_probe_budget = AES50_PROBE_BUDGET_INIT;
        self.clear_tx_queue();
        self.role = match policy {
            PortPolicy::SingleA => EffectivePortRole::Single(Port::A),
            PortPolicy::SingleB => EffectivePortRole::Single(Port::B),
            PortPolicy::ActiveStandby => EffectivePortRole::ActiveStandby {
                active: self.active_port,
                reason: StandbyReason::Policy,
            },
            PortPolicy::Lacp => EffectivePortRole::ActiveStandby {
                active: self.active_port,
                reason: StandbyReason::Policy,
            },
            PortPolicy::StaticLag => EffectivePortRole::StaticLag { primary: self.active_port },
            PortPolicy::DaisyChainSwitch => {
                EffectivePortRole::DaisyChainSwitch { primary: self.active_port }
            }
            PortPolicy::Aes50OnA => EffectivePortRole::Aes50 {
                aes50_port: Port::A,
                eth_port: Port::B,
                master: aes50_pref_master,
                trial: false,
            },
            PortPolicy::Aes50OnB => EffectivePortRole::Aes50 {
                aes50_port: Port::B,
                eth_port: Port::A,
                master: aes50_pref_master,
                trial: false,
            },
            PortPolicy::AutoSafe => EffectivePortRole::Single(self.active_port),
        };
    }

    pub fn set_aes50_allowed(&mut self, allowed: bool) {
        self.aes50_allowed = allowed;
        if !allowed {
            self.a50_probe = Aes50ProbeState::Idle;
            if let EffectivePortRole::Aes50 { eth_port, .. } = self.role {
                self.active_port = eth_port;
                self.role = EffectivePortRole::Single(eth_port);
            }
        }
    }

    pub const fn aes50_allowed(&self) -> bool {
        self.aes50_allowed
    }

    pub const fn policy(&self) -> PortPolicy {
        self.policy
    }

    pub const fn role(&self) -> EffectivePortRole {
        self.role
    }

    pub const fn mac_m(&self) -> [u8; 6] {
        self.mac_m
    }

    pub const fn mac_s(&self) -> [u8; 6] {
        self.mac_s
    }

    pub const fn ever_running(&self) -> bool {
        self.ever_running
    }

    pub const fn breaker_locked(&self) -> bool {
        self.breaker_locked
    }

    /// Latch `ever_running` once any primary enters `MuteState::Running`.
    pub fn mark_running(&mut self) {
        self.ever_running = true;
    }

    /// Manual reset of breaker/run-time locks (e.g. user config update).
    pub fn reset_locks(&mut self) {
        self.ever_running = false;
        self.breaker_locked = false;
    }

    /// Record a non-self IPv4 peer overheard on the active port for ARP Probe fallback.
    pub fn record_overheard_peer(&mut self, rx_port: Port, ip: [u8; 4]) {
        if rx_port != self.active_port || ip == [0, 0, 0, 0] || ip[0] >= 224 || ip[0] == 127 {
            return;
        }
        if self.overheard_peers[..self.overheard_count].contains(&ip) {
            return;
        }
        if self.overheard_count < 4 {
            self.overheard_peers[self.overheard_count] = ip;
            self.overheard_count += 1;
        } else {
            self.overheard_peers.rotate_left(1);
            self.overheard_peers[3] = ip;
        }
    }

    fn add_arp_target(&mut self, ip: [u8; 4]) {
        if ip == [0, 0, 0, 0] || ip[0] >= 224 || ip[0] == 127 {
            return;
        }
        if self.arp_targets[..self.arp_target_count].contains(&ip) {
            return;
        }
        if self.arp_target_count < MAX_ARP_TARGETS {
            self.arp_targets[self.arp_target_count] = ip;
            self.arp_target_count += 1;
        }
    }

    fn populate_arp_targets_from_overheard(&mut self) {
        let count = self.overheard_count;
        let peers = self.overheard_peers;
        for ip in peers.iter().take(count) {
            self.add_arp_target(*ip);
        }
    }

    fn clear_tx_queue(&mut self) {
        self.tx_queue = [None; TX_QUEUE_CAP];
        self.tx_head = 0;
        self.tx_len = 0;
        self.tx_in_flight = None;
    }

    fn enqueue_tx(&mut self, cmd: ProbeTx) {
        if self.tx_len >= TX_QUEUE_CAP {
            return;
        }
        let tail = (self.tx_head + self.tx_len) % TX_QUEUE_CAP;
        self.tx_queue[tail] = Some(cmd);
        self.tx_len += 1;
    }

    pub(crate) fn set_net_discover_xid(&mut self, xid: Option<u32>) {
        self.net_discover_xid = xid.unwrap_or(0);
    }

    pub(crate) fn holds_mac_m_discover(&self, net_xid: Option<u32>) -> bool {
        let Some(xid) = net_xid else {
            return false;
        };
        if xid == 0
            || self.xid_m != xid
            || self.offer_m.is_some()
            || !matches!(self.phase, ProbePhase::DhcpDual { .. })
        {
            return false;
        }
        if matches!(
            self.tx_in_flight,
            Some((ProbeTx::DhcpDiscover { use_mac_s: false, xid: tx_xid, .. }, _)) if tx_xid == xid
        ) {
            return true;
        }
        let mut i = 0;
        while i < self.tx_len {
            let idx = (self.tx_head + i) % TX_QUEUE_CAP;
            if matches!(
                self.tx_queue[idx],
                Some(ProbeTx::DhcpDiscover { use_mac_s: false, xid: tx_xid, .. }) if tx_xid == xid
            ) {
                return true;
            }
            i += 1;
        }
        false
    }

    fn next_xid(&mut self) -> u32 {
        self.xid_counter = self.xid_counter.wrapping_add(0x9E37_79B9);
        if self.xid_counter == 0 {
            self.xid_counter = 1;
        }
        self.xid_counter
    }

    fn can_upgrade_inferred(&self) -> bool {
        !self.ever_running && !self.breaker_locked
    }

    fn promote_inferred(&mut self, target: EffectivePortRole) {
        if self.can_upgrade_inferred() {
            self.role = target;
        } else {
            self.role = EffectivePortRole::ActiveStandby {
                active: self.active_port,
                reason: StandbyReason::UpgradeLocked,
            };
        }
        self.phase = ProbePhase::Done;
    }

    fn lock_standby(&mut self, reason: StandbyReason) {
        self.pending_lacp_promote = false;
        self.role = EffectivePortRole::ActiveStandby {
            active: self.active_port,
            reason,
        };
        self.phase = ProbePhase::Done;
    }

    fn latch_hw_breaker(&mut self, hw: PortHwState) -> bool {
        let echo = (hw.smart_bcast & BCAST_PROBE_ECHO_LOCK) != 0;
        let dup = (hw.smart_stat & SMART_DUP_BCAST_ALERT) != 0;
        let flap = (hw.smart_stat & SMART_SW_FLAP_ALERT) != 0;
        if !echo && !dup && !flap {
            return false;
        }
        self.breaker_locked = true;
        if echo {
            self.pending_clear |= SMART_CLR_PROBE_ECHO;
        }
        if dup {
            self.pending_clear |= SMART_CLR_DUP_BCAST;
        }
        if flap {
            self.pending_clear |= SMART_CLR_SW_FLAP;
        }
        let reason = if echo {
            StandbyReason::LoopEcho
        } else if dup {
            StandbyReason::DupBcast
        } else {
            StandbyReason::SwFlap
        };
        if matches!(
            self.role,
            EffectivePortRole::DaisyChainSwitch { .. }
                | EffectivePortRole::Probing { .. }
                | EffectivePortRole::StaticLag { .. }
        ) {
            self.lock_standby(reason);
        }
        true
    }

    fn reset_probe_round(&mut self, now_ms: u32, ctrl_drops: u32) {
        self.offer_m = None;
        self.offer_s = None;
        self.arp_target_count = 0;
        self.pending_clear |= SMART_CLR_BCAST_TBL;
        self.xid_m = if self.net_discover_xid != 0 {
            self.net_discover_xid
        } else {
            self.next_xid()
        };
        self.xid_s = self.next_xid();
        if self.xid_s == self.xid_m {
            self.xid_s = self.next_xid();
        }
        let active = self.active_port;
        let sec = active.other();
        self.enqueue_tx(ProbeTx::Lacpdu(Port::A));
        self.enqueue_tx(ProbeTx::Lacpdu(Port::B));
        self.enqueue_tx(ProbeTx::DhcpDiscover {
            port: active,
            use_mac_s: false,
            xid: self.xid_m,
        });
        self.enqueue_tx(ProbeTx::DhcpDiscover {
            port: sec,
            use_mac_s: true,
            xid: self.xid_s,
        });
        self.last_lacp_tx_ms = now_ms;
        self.phase = ProbePhase::DhcpDual {
            started_ms: now_ms,
            ctrl_drops_start: ctrl_drops,
        };
        if !matches!(self.role, EffectivePortRole::Lacp { .. } | EffectivePortRole::Aes50 { .. }) {
            self.role = EffectivePortRole::Probing { active };
        }
    }

    /// Handle incoming LACP, DHCP Offer, or ARP Reply frames relevant to port classification.
    /// Returns `Some(DhcpOfferInfo)` when a valid active-port Offer for `MAC_M` arrives.
    pub fn on_rx_frame(
        &mut self,
        now_ms: u32,
        rx_port: Port,
        frame: &[u8],
        hw: PortHwState,
    ) -> Option<DhcpOfferInfo> {
        if frame.len() < 14 {
            return None;
        }
        let ethertype = u16::from_be_bytes([frame[12], frame[13]]);
        match ethertype {
            ETHERTYPE_LACP => {
                self.on_lacpdu(now_ms, rx_port, frame);
                None
            }
            ETHERTYPE_ARP => {
                self.on_arp_frame(now_ms, rx_port, frame, hw);
                None
            }
            ETHERTYPE_IPV4 => self.on_ipv4_dhcp(now_ms, rx_port, frame, hw),
            _ => None,
        }
    }

    fn on_lacpdu(&mut self, now_ms: u32, rx_port: Port, frame: &[u8]) {
        if frame.len() < 56 || frame[14] != 0x01 || frame[15] != 0x01 || frame[16] != 0x01 || frame[17] != 20 {
            return;
        }
        let mut p_sys_id = [0u8; 6];
        p_sys_id.copy_from_slice(&frame[20..26]);
        // Reject own System ID (self-loopback).
        if p_sys_id == self.mac_m || p_sys_id == [0; 6] {
            return;
        }
        let p_sys_prio = u16::from_be_bytes([frame[18], frame[19]]);
        let p_key = u16::from_be_bytes([frame[26], frame[27]]);
        let p_port_prio = u16::from_be_bytes([frame[28], frame[29]]);
        let p_port_num = u16::from_be_bytes([frame[30], frame[31]]);
        let p_state = frame[32];

        let mut p_partner_sys = [0u8; 6];
        let mut p_partner_port = 0u16;
        if frame[36] == 0x02 && frame[37] == 20 {
            p_partner_sys.copy_from_slice(&frame[40..46]);
            p_partner_port = u16::from_be_bytes([frame[50], frame[51]]);
        }

        let idx = rx_port as usize;
        let prev = self.lacp_partner[idx];
        let key_or_sys_changed = prev.seen && (prev.key != p_key || prev.sys_id != p_sys_id);
        let sync_or_agg_dropped = (p_state & (LACP_ACT_SYNC | LACP_ACT_AGG)) != (LACP_ACT_SYNC | LACP_ACT_AGG);
        self.lacp_partner[idx] = LacpPartner {
            seen: true,
            sys_id: p_sys_id,
            sys_prio: p_sys_prio,
            key: p_key,
            port_prio: p_port_prio,
            port_num: p_port_num,
            state: p_state,
            partner_sys_id: p_partner_sys,
            partner_port_num: p_partner_port,
            last_rx_ms: now_ms,
        };

        // Immediately cancel any pending LACP promotion (even if not yet in Lacp role)
        // and withdraw running LACP whenever Partner drops Sync/Agg or changes Key/System.
        if sync_or_agg_dropped || key_or_sys_changed {
            self.pending_lacp_promote = false;
            self.lacp_actor_state = [LACP_ACT_ACTIVITY | LACP_ACT_SHORT_TO | LACP_ACT_AGG; 2];
            if matches!(self.role, EffectivePortRole::Lacp { .. }) {
                self.lock_standby(StandbyReason::LacpLost);
            }
            self.enqueue_tx(ProbeTx::Lacpdu(Port::A));
            self.enqueue_tx(ProbeTx::Lacpdu(Port::B));
            return;
        }

        self.evaluate_lacp(now_ms);
    }

    fn lacp_actor_port_num(&self, port: Port) -> u16 {
        if port == self.active_port { 1 } else { 2 }
    }

    fn lacp_pair_eligible(&self, now_ms: u32) -> bool {
        if !matches!(self.policy, PortPolicy::AutoSafe | PortPolicy::Lacp) {
            return false;
        }
        if matches!(self.role, EffectivePortRole::Aes50 { .. }) || !(self.links.a_up && self.links.b_up) {
            return false;
        }
        let a = self.lacp_partner[0];
        let b = self.lacp_partner[1];
        if !a.seen || !b.seen {
            return false;
        }
        if now_ms.wrapping_sub(a.last_rx_ms) >= LACP_SHORT_TIMEOUT_MS
            || now_ms.wrapping_sub(b.last_rx_ms) >= LACP_SHORT_TIMEOUT_MS
        {
            return false;
        }
        if a.sys_id != b.sys_id || a.sys_id == [0; 6] || a.sys_id == self.mac_m {
            return false;
        }
        if a.key != b.key || a.key == 0 {
            return false;
        }
        if a.port_num == 0 || b.port_num == 0 || a.port_num == b.port_num {
            return false;
        }
        let req = LACP_ACT_AGG | LACP_ACT_SYNC;
        (a.state & req) == req && (b.state & req) == req
    }

    fn lacp_partner_confirmed(&self, now_ms: u32) -> bool {
        if !self.lacp_pair_eligible(now_ms) {
            return false;
        }
        let a = self.lacp_partner[0];
        let b = self.lacp_partner[1];
        let exp_a = self.lacp_actor_port_num(Port::A);
        let exp_b = self.lacp_actor_port_num(Port::B);
        (a.state & LACP_ACT_COLLECT) != 0
            && (b.state & LACP_ACT_COLLECT) != 0
            && a.partner_sys_id == self.mac_m
            && b.partner_sys_id == self.mac_m
            && a.partner_port_num == exp_a
            && b.partner_port_num == exp_b
    }

    fn evaluate_lacp(&mut self, now_ms: u32) {
        if !self.lacp_pair_eligible(now_ms) {
            self.pending_lacp_promote = false;
            self.lacp_actor_state = [LACP_ACT_ACTIVITY | LACP_ACT_SHORT_TO | LACP_ACT_AGG; 2];
            return;
        }

        let step1 = LACP_ACT_ACTIVITY | LACP_ACT_SHORT_TO | LACP_ACT_AGG | LACP_ACT_SYNC | LACP_ACT_COLLECT;
        let step2 = step1 | LACP_ACT_DISTRIB;

        if !self.lacp_partner_confirmed(now_ms) {
            self.pending_lacp_promote = false;
            // Step 1: reply Sync + Collecting; wait for partner confirmation before Distributing.
            if self.lacp_actor_state[0] != step1 || self.lacp_actor_state[1] != step1 {
                self.lacp_actor_state = [step1, step1];
                self.enqueue_tx(ProbeTx::Lacpdu(Port::A));
                self.enqueue_tx(ProbeTx::Lacpdu(Port::B));
                self.last_lacp_tx_ms = now_ms;
            }
        } else {
            // Step 2: Partner confirmed Sync + Collecting echoing our System & Port -> promote to LACP.
            self.lacp_actor_state = [step2, step2];
            self.pending_lacp_promote = true;
            self.enqueue_tx(ProbeTx::Lacpdu(Port::A));
            self.enqueue_tx(ProbeTx::Lacpdu(Port::B));
            self.last_lacp_tx_ms = now_ms;
        }
    }

    fn on_ipv4_dhcp(
        &mut self,
        now_ms: u32,
        rx_port: Port,
        frame: &[u8],
        hw: PortHwState,
    ) -> Option<DhcpOfferInfo> {
        // Minimum Eth(14) + IP(20) + UDP(8) + BOOTP(240) = 282 bytes.
        if frame.len() < 282 {
            return None;
        }
        let ip_ver_ihl = frame[14];
        if (ip_ver_ihl >> 4) != 4 || frame[23] != 17 {
            return None;
        }
        let ihl = usize::from(ip_ver_ihl & 0x0F) * 4;
        if ihl < 20 || frame.len() < 14 + ihl + 8 + 240 {
            return None;
        }
        let udp_off = 14 + ihl;
        let dst_port = u16::from_be_bytes([frame[udp_off + 2], frame[udp_off + 3]]);
        if dst_port != 68 {
            return None;
        }
        let bootp = &frame[udp_off + 8..];
        if bootp.len() < 240 || bootp[0] != 2 {
            return None; // not BOOTREPLY
        }
        // DHCP magic cookie 99.130.83.99
        if bootp[236..240] != [99, 130, 83, 99] {
            return None;
        }
        let xid = u32::from_be_bytes([bootp[4], bootp[5], bootp[6], bootp[7]]);
        let mut yiaddr = [0u8; 4];
        yiaddr.copy_from_slice(&bootp[16..20]);
        let mut giaddr = [0u8; 4];
        giaddr.copy_from_slice(&bootp[24..28]);

        let mut msg_type = 0u8;
        let mut server_ip = [0u8; 4];
        let mut gw = [0u8; 4];
        let mut mask = [255, 255, 255, 0];
        let mut lease_s = 3600u32;

        let mut pos = 240usize;
        while pos < bootp.len() {
            let opt = bootp[pos];
            if opt == 255 {
                break;
            }
            if opt == 0 {
                pos += 1;
                continue;
            }
            if pos + 1 >= bootp.len() {
                break;
            }
            let olen = usize::from(bootp[pos + 1]);
            if pos + 2 + olen > bootp.len() {
                break;
            }
            let val = &bootp[pos + 2..pos + 2 + olen];
            match (opt, olen) {
                (53, 1) => msg_type = val[0],
                (54, 4) => server_ip.copy_from_slice(val),
                (3, l) if l >= 4 => gw.copy_from_slice(&val[..4]),
                (1, 4) => mask.copy_from_slice(val),
                (51, 4) => lease_s = u32::from_be_bytes([val[0], val[1], val[2], val[3]]),
                _ => {}
            }
            pos += 2 + olen;
        }
        if msg_type != 2 {
            return None; // only classify DHCPOFFER
        }
        if server_ip == [0; 4] {
            server_ip.copy_from_slice(&frame[26..30]);
        }
        let is_bcast = frame[0..6] == [0xFF; 6];
        let active = self.active_port;
        let sec = active.other();

        let matches_mac_m = self.xid_m != 0
            && xid == self.xid_m
            && bootp[28..34] == self.mac_m
            && (is_bcast || frame[0..6] == self.mac_m);
        let offer_info = (matches_mac_m && yiaddr != [0; 4]).then_some(DhcpOfferInfo {
            yiaddr,
            server_ip,
            mask,
            gw,
            lease_s,
            xid,
        });
        let mut offer_for_net = None;
        if matches_mac_m && (rx_port == active || self.role.is_dual_lag()) {
            self.add_arp_target(gw);
            self.add_arp_target(server_ip);
            self.add_arp_target(giaddr);
            offer_for_net = offer_info;
        }

        if self.policy != PortPolicy::AutoSafe {
            return offer_for_net;
        }

        if self.latch_hw_breaker(hw) {
            return offer_for_net;
        }

        match self.phase {
            ProbePhase::DhcpDual { .. } => {
                if xid == self.xid_m {
                    if bootp[28..34] != self.mac_m || (!is_bcast && frame[0..6] != self.mac_m) {
                        return offer_for_net;
                    }
                    if is_bcast {
                        if let Some(prev) = self.offer_m {
                            if prev.rx_port != rx_port {
                                self.lock_standby(StandbyReason::DupBcast);
                                return offer_for_net;
                            }
                        }
                    } else if rx_port != active {
                        self.promote_inferred(EffectivePortRole::StaticLag { primary: active });
                        if self.role.is_dual_lag() {
                            self.add_arp_target(gw);
                            self.add_arp_target(server_ip);
                            self.add_arp_target(giaddr);
                            offer_for_net = offer_info;
                        }
                        return offer_for_net;
                    }
                    self.offer_m = Some(DhcpOfferObs {
                        rx_port,
                        server_ip,
                        broadcast: is_bcast,
                    });
                } else if xid == self.xid_s {
                    if bootp[28..34] != self.mac_s || (!is_bcast && frame[0..6] != self.mac_s) {
                        return offer_for_net;
                    }
                    if is_bcast {
                        if let Some(prev) = self.offer_s {
                            if prev.rx_port != rx_port {
                                self.lock_standby(StandbyReason::DupBcast);
                                return offer_for_net;
                            }
                        }
                    } else if rx_port != sec {
                        // Unicast Offer for secondary MAC_S returned on active port -> Static LAG.
                        self.promote_inferred(EffectivePortRole::StaticLag { primary: active });
                        return offer_for_net;
                    }
                    self.offer_s = Some(DhcpOfferObs {
                        rx_port,
                        server_ip,
                        broadcast: is_bcast,
                    });
                }

                if let (Some(om), Some(os)) = (self.offer_m, self.offer_s) {
                    if om.broadcast && os.broadcast && om.rx_port != os.rx_port {
                        // Same broadcast offer mirrored on both ports -> same broadcast domain.
                        if om.server_ip == os.server_ip {
                            self.lock_standby(StandbyReason::DupBcast);
                        }
                    } else if om.server_ip != os.server_ip {
                        // Two distinct DHCP servers -> separate broadcast domains -> bridge.
                        self.promote_inferred(EffectivePortRole::DaisyChainSwitch { primary: active });
                    } else {
                        // Same server answered active->active and sec->sec: send fresh-XID MAC_S from active.
                        let mut xid_f = self.next_xid();
                        while xid_f == self.xid_m || xid_f == self.xid_s {
                            xid_f = self.next_xid();
                        }
                        self.enqueue_tx(ProbeTx::DhcpDiscover {
                            port: active,
                            use_mac_s: true,
                            xid: xid_f,
                        });
                        self.phase = ProbePhase::DhcpFollowup {
                            started_ms: now_ms,
                            xid: xid_f,
                            ctrl_drops_start: hw.ctrl_drops,
                        };
                    }
                }
            }
            ProbePhase::DhcpFollowup { xid: fxid, .. } if xid == fxid => {
                if is_bcast || frame[0..6] != self.mac_s || bootp[28..34] != self.mac_s {
                    return offer_for_net;
                }
                if rx_port == sec {
                    self.promote_inferred(EffectivePortRole::StaticLag { primary: active });
                } else {
                    self.lock_standby(StandbyReason::PortIsolation);
                }
            }
            _ => {}
        }

        offer_for_net
    }

    fn on_arp_frame(&mut self, now_ms: u32, rx_port: Port, frame: &[u8], hw: PortHwState) {
        if frame.len() < 42 || self.policy != PortPolicy::AutoSafe {
            return;
        }
        let oper = u16::from_be_bytes([frame[20], frame[21]]);
        let mut spa = [0u8; 4];
        spa.copy_from_slice(&frame[28..32]);
        if rx_port == self.active_port && frame[6..12] != self.mac_m && frame[6..12] != self.mac_s {
            self.record_overheard_peer(rx_port, spa);
        }
        if oper != 2 {
            return; // only classify ARP Reply
        }
        if self.latch_hw_breaker(hw) {
            return;
        }
        let to_mac_s = frame[0..6] == self.mac_s
            && frame[32..38] == self.mac_s
            && frame[22..28] != self.mac_m
            && frame[22..28] != self.mac_s;
        if !to_mac_s {
            return;
        }
        let active = self.active_port;
        let sec = active.other();

        match self.phase {
            ProbePhase::ArpSec { idx, .. } => {
                if idx >= self.arp_target_count || spa != self.arp_targets[idx] {
                    return;
                }
                if rx_port == active {
                    self.promote_inferred(EffectivePortRole::StaticLag { primary: active });
                } else {
                    // Unicast sec->sec: pause sec MAC_S and send ARP Probe(MAC_S) from active port.
                    let target_ip = self.arp_targets[idx];
                    self.enqueue_tx(ProbeTx::ArpProbe { port: active, target_ip });
                    self.phase = ProbePhase::ArpActiveFollowup {
                        idx,
                        started_ms: now_ms,
                        ctrl_drops_start: hw.ctrl_drops,
                    };
                }
            }
            ProbePhase::ArpActiveFollowup { idx, .. } => {
                if idx >= self.arp_target_count || spa != self.arp_targets[idx] {
                    return;
                }
                if rx_port == sec {
                    self.promote_inferred(EffectivePortRole::StaticLag { primary: active });
                } else {
                    self.lock_standby(StandbyReason::PortIsolation);
                }
            }
            ProbePhase::ArpActiveVerify { idx, .. } => {
                if idx >= self.arp_target_count || spa != self.arp_targets[idx] || rx_port != active {
                    return;
                }
                // Active port reaches this target, secondary did not -> separate broadcast domain.
                self.promote_inferred(EffectivePortRole::DaisyChainSwitch { primary: active });
            }
            _ => {}
        }
    }

    fn start_arp_sec(&mut self, now_ms: u32, idx: usize, ctrl_drops: u32) {
        if idx >= self.arp_target_count {
            // Exhausted targets with silence -> open default bridge (protected by 3 HW breakers).
            self.promote_inferred(EffectivePortRole::DaisyChainSwitch {
                primary: self.active_port,
            });
            return;
        }
        let target_ip = self.arp_targets[idx];
        self.pending_clear |= SMART_CLR_BCAST_TBL;
        self.enqueue_tx(ProbeTx::ArpProbe {
            port: self.active_port.other(),
            target_ip,
        });
        self.phase = ProbePhase::ArpSec {
            idx,
            started_ms: now_ms,
            ctrl_drops_start: ctrl_drops,
        };
    }

    pub fn poll(&mut self, now_ms: u32, hw: PortHwState) -> PortHwDirectives {
        let prev_links = self.links;
        self.links = hw.links;
        let links_changed = prev_links != hw.links;

        let _ = self.latch_hw_breaker(hw);

        if links_changed {
            if !hw.links.a_up {
                self.lacp_partner[0].seen = false;
                self.pending_clear |= SMART_CLR_ETH_SEEN_A;
            }
            if !hw.links.b_up {
                self.lacp_partner[1].seen = false;
                self.pending_clear |= SMART_CLR_ETH_SEEN_B;
            }
            if !hw.links.a_up && !hw.links.b_up {
                self.ever_running = false;
                self.breaker_locked = false;
                self.active_fixed = false;
            }
            if !(hw.links.a_up && hw.links.b_up) {
                self.pending_lacp_promote = false;
                self.phase = ProbePhase::Idle;
                self.xid_m = 0;
                self.xid_s = 0;
                self.a50_probe = Aes50ProbeState::Idle;
                self.a50_probe_budget = AES50_PROBE_BUDGET_INIT;
                self.retry_count = 0;
                self.clear_tx_queue();
            }
        }

        match self.policy {
            PortPolicy::SingleA => {
                self.active_port = Port::A;
                self.role = EffectivePortRole::Single(Port::A);
                return self.build_directives(hw);
            }
            PortPolicy::SingleB => {
                self.active_port = Port::B;
                self.role = EffectivePortRole::Single(Port::B);
                return self.build_directives(hw);
            }
            PortPolicy::Aes50OnA => {
                self.active_port = Port::B;
                self.role = if self.aes50_allowed {
                    EffectivePortRole::Aes50 {
                        aes50_port: Port::A,
                        eth_port: Port::B,
                        master: self.aes50_pref_master,
                        trial: false,
                    }
                } else {
                    EffectivePortRole::Single(Port::B)
                };
                return self.build_directives(hw);
            }
            PortPolicy::Aes50OnB => {
                self.active_port = Port::A;
                self.role = if self.aes50_allowed {
                    EffectivePortRole::Aes50 {
                        aes50_port: Port::B,
                        eth_port: Port::A,
                        master: self.aes50_pref_master,
                        trial: false,
                    }
                } else {
                    EffectivePortRole::Single(Port::A)
                };
                return self.build_directives(hw);
            }
            PortPolicy::ActiveStandby => {
                self.pick_active_single(hw);
                self.role = EffectivePortRole::ActiveStandby {
                    active: self.active_port,
                    reason: StandbyReason::Policy,
                };
                return self.build_directives(hw);
            }
            PortPolicy::StaticLag => {
                self.pick_active_single(hw);
                self.role = if hw.links.a_up && hw.links.b_up {
                    EffectivePortRole::StaticLag { primary: self.active_port }
                } else {
                    EffectivePortRole::Single(self.active_port)
                };
                return self.build_directives(hw);
            }
            PortPolicy::DaisyChainSwitch => {
                self.pick_active_single(hw);
                if self.breaker_locked {
                    self.role = EffectivePortRole::ActiveStandby {
                        active: self.active_port,
                        reason: StandbyReason::DupBcast,
                    };
                } else if hw.links.a_up && hw.links.b_up {
                    self.role = EffectivePortRole::DaisyChainSwitch { primary: self.active_port };
                } else {
                    self.role = EffectivePortRole::Single(self.active_port);
                }
                return self.build_directives(hw);
            }
            PortPolicy::Lacp => {
                self.pick_active_single(hw);
                self.poll_lacp_timers(now_ms, hw);
                if !matches!(self.role, EffectivePortRole::Lacp { .. }) {
                    self.role = if hw.links.a_up && hw.links.b_up {
                        EffectivePortRole::ActiveStandby {
                            active: self.active_port,
                            reason: StandbyReason::Policy,
                        }
                    } else {
                        EffectivePortRole::Single(self.active_port)
                    };
                }
                return self.build_directives(hw);
            }
            PortPolicy::AutoSafe => {}
        }

        let eth_a = (hw.smart_bcast & BCAST_ETH_SEEN_A) != 0;
        let eth_b = (hw.smart_bcast & BCAST_ETH_SEEN_B) != 0;
        if !self.active_fixed {
            if eth_a && !eth_b {
                self.active_port = Port::A;
                self.active_fixed = true;
            } else if eth_b && !eth_a {
                self.active_port = Port::B;
                self.active_fixed = true;
            } else if hw.links.a_up && !hw.links.b_up {
                self.active_port = Port::A;
            } else if hw.links.b_up && !hw.links.a_up {
                self.active_port = Port::B;
            }
        } else if !self.link_up(self.active_port) && self.link_up(self.active_port.other()) {
            self.active_port = self.active_port.other();
            // A returning link can be the only port with ETH_SEEN set.
            // Keep the surviving path during playback until it too goes down.
            self.active_fixed = self.ever_running;
        }

        // Start the quiet-port timer before evaluating the newly linked port.
        if links_changed && hw.links.a_up && hw.links.b_up {
            self.dual_since_ms = now_ms;
        }
        if self.poll_aes50_detect(now_ms, hw) {
            return self.build_directives(hw);
        }

        if !(hw.links.a_up && hw.links.b_up) {
            let p = if hw.links.b_up && !hw.links.a_up { Port::B } else { Port::A };
            self.active_port = p;
            self.role = EffectivePortRole::Single(p);
            return self.build_directives(hw);
        }

        if links_changed {
            self.retry_count = 0;
            self.reset_probe_round(now_ms, hw.ctrl_drops);
        }
        self.poll_lacp_timers(now_ms, hw);
        if matches!(self.role, EffectivePortRole::Lacp { .. }) {
            return self.build_directives(hw);
        }

        match self.phase {
            ProbePhase::Idle => {
                self.dual_since_ms = now_ms;
                self.reset_probe_round(now_ms, hw.ctrl_drops);
            }
            ProbePhase::DhcpDual { started_ms, ctrl_drops_start } => {
                if now_ms.wrapping_sub(started_ms) >= DHCP_CLASSIFY_TIMEOUT_MS {
                    if hw.ctrl_drops != ctrl_drops_start && self.retry_count < 2 {
                        self.retry_count += 1;
                        self.reset_probe_round(now_ms, hw.ctrl_drops);
                    } else {
                        // Single-port Offer (DHCP MAC whitelist) or no DHCP -> RFC 5227 ARP Probe fallback.
                        self.populate_arp_targets_from_overheard();
                        self.retry_count = 0;
                        self.start_arp_sec(now_ms, 0, hw.ctrl_drops);
                    }
                }
            }
            ProbePhase::DhcpFollowup { started_ms, ctrl_drops_start, .. } => {
                if now_ms.wrapping_sub(started_ms) >= FOLLOWUP_TIMEOUT_MS {
                    if hw.ctrl_drops != ctrl_drops_start && self.retry_count < 2 {
                        self.retry_count += 1;
                        let mut xid_f = self.next_xid();
                        while xid_f == self.xid_m || xid_f == self.xid_s {
                            xid_f = self.next_xid();
                        }
                        self.enqueue_tx(ProbeTx::DhcpDiscover {
                            port: self.active_port,
                            use_mac_s: true,
                            xid: xid_f,
                        });
                        self.phase = ProbePhase::DhcpFollowup {
                            started_ms: now_ms,
                            xid: xid_f,
                            ctrl_drops_start: hw.ctrl_drops,
                        };
                    } else {
                        self.populate_arp_targets_from_overheard();
                        self.start_arp_sec(now_ms, 0, hw.ctrl_drops);
                    }
                }
            }
            ProbePhase::ArpSec { idx, started_ms, ctrl_drops_start } => {
                if now_ms.wrapping_sub(started_ms) >= ARP_PROBE_TIMEOUT_MS {
                    if hw.ctrl_drops != ctrl_drops_start && self.retry_count < 2 {
                        self.retry_count += 1;
                        self.start_arp_sec(now_ms, idx, hw.ctrl_drops);
                    } else if idx < self.arp_target_count {
                        // Verify target answers 0.0.0.0 on active port before concluding unreachable from sec.
                        let target_ip = self.arp_targets[idx];
                        self.enqueue_tx(ProbeTx::ArpProbe {
                            port: self.active_port,
                            target_ip,
                        });
                        self.phase = ProbePhase::ArpActiveVerify {
                            idx,
                            started_ms: now_ms,
                            ctrl_drops_start: hw.ctrl_drops,
                        };
                    } else {
                        self.promote_inferred(EffectivePortRole::DaisyChainSwitch {
                            primary: self.active_port,
                        });
                    }
                }
            }
            ProbePhase::ArpActiveFollowup { idx, started_ms, .. } => {
                if now_ms.wrapping_sub(started_ms) >= ARP_PROBE_TIMEOUT_MS {
                    self.start_arp_sec(now_ms, idx + 1, hw.ctrl_drops);
                }
            }
            ProbePhase::ArpActiveVerify { idx, started_ms, .. } => {
                if now_ms.wrapping_sub(started_ms) >= ARP_PROBE_TIMEOUT_MS {
                    self.start_arp_sec(now_ms, idx + 1, hw.ctrl_drops);
                }
            }
            ProbePhase::Done => {}
        }

        self.build_directives(hw)
    }

    fn poll_lacp_timers(&mut self, now_ms: u32, hw: PortHwState) {
        if !(hw.links.a_up && hw.links.b_up) {
            return;
        }
        // Complete deferred LACP promotion once bridge drains to bridge_idle == 1.
        if self.pending_lacp_promote {
            if !self.lacp_partner_confirmed(now_ms) {
                self.pending_lacp_promote = false;
                self.lacp_actor_state = [LACP_ACT_ACTIVITY | LACP_ACT_SHORT_TO | LACP_ACT_AGG; 2];
            } else {
                let bridge_idle = (hw.smart_bcast & BCAST_BRIDGE_IDLE) != 0;
                if !self.role.is_bridge() || bridge_idle {
                    self.role = EffectivePortRole::Lacp { primary: self.active_port };
                    self.phase = ProbePhase::Done;
                    self.pending_lacp_promote = false;
                }
            }
        }

        if matches!(self.role, EffectivePortRole::Lacp { .. }) && !self.lacp_partner_confirmed(now_ms) {
            self.lacp_actor_state = [LACP_ACT_ACTIVITY | LACP_ACT_SHORT_TO | LACP_ACT_AGG; 2];
            self.lock_standby(StandbyReason::LacpLost);
        }

        if now_ms.wrapping_sub(self.last_lacp_tx_ms) >= LACP_TX_INTERVAL_MS {
            self.last_lacp_tx_ms = now_ms;
            self.enqueue_tx(ProbeTx::Lacpdu(Port::A));
            self.enqueue_tx(ProbeTx::Lacpdu(Port::B));
        }
    }

    fn poll_aes50_detect(&mut self, now_ms: u32, hw: PortHwState) -> bool {
        if !self.aes50_allowed {
            self.a50_probe = Aes50ProbeState::Idle;
            return false;
        }
        let eth_seen = [
            (hw.smart_bcast & BCAST_ETH_SEEN_A) != 0,
            (hw.smart_bcast & BCAST_ETH_SEEN_B) != 0,
        ];
        let passive_clk = [
            (hw.smart_stat & SMART_A50A_CLK_48K) != 0,
            (hw.smart_stat & SMART_A50B_CLK_48K) != 0,
        ];
        let a50_cand = [
            (hw.smart_bcast & BCAST_A50_CAND_A) != 0,
            (hw.smart_bcast & BCAST_A50_CAND_B) != 0,
        ];
        let a50_fresh = (hw.smart_bcast & BCAST_A50_FRESH_OK) != 0;
        let a50_active = (hw.smart_bcast & BCAST_AES50_ACTIVE) != 0;
        let cutover_busy = (hw.smart_bcast & BCAST_CUTOVER_BUSY) != 0;

        if let EffectivePortRole::Aes50 { aes50_port, trial: false, .. } = self.role {
            if !self.link_up(aes50_port) {
                self.a50_probe = Aes50ProbeState::Detaching { next_try_ms: now_ms.wrapping_add(500) };
                self.role = EffectivePortRole::Single(aes50_port.other());
                return false;
            }
            return true;
        }

        match self.a50_probe {
            Aes50ProbeState::Detaching { next_try_ms } => {
                if !a50_active && !cutover_busy {
                    self.a50_probe = Aes50ProbeState::Idle;
                    self.a50_backoff_until_ms = next_try_ms;
                }
                return false;
            }
            Aes50ProbeState::AttachSlave { port, started_ms } => {
                if !self.link_up(port) || eth_seen[port as usize] {
                    self.a50_probe = Aes50ProbeState::Detaching { next_try_ms: now_ms.wrapping_add(500) };
                    self.role = EffectivePortRole::Single(port.other());
                    return false;
                }
                if a50_fresh {
                    self.a50_probe = Aes50ProbeState::Idle;
                    self.role = EffectivePortRole::Aes50 {
                        aes50_port: port,
                        eth_port: port.other(),
                        master: false,
                        trial: false,
                    };
                    return true;
                }
                if now_ms.wrapping_sub(started_ms) >= AES50_PASSIVE_TIMEOUT_MS {
                    self.a50_probe = Aes50ProbeState::Detaching { next_try_ms: now_ms.wrapping_add(1500) };
                    self.role = EffectivePortRole::Single(port.other());
                    return false;
                }
                return true;
            }
            Aes50ProbeState::TrialMaster { port, started_ms } => {
                if !self.link_up(port) || eth_seen[port as usize] {
                    self.a50_probe = Aes50ProbeState::Detaching { next_try_ms: now_ms.wrapping_add(1500) };
                    self.role = EffectivePortRole::Single(port.other());
                    return false;
                }
                if a50_fresh {
                    self.a50_probe = Aes50ProbeState::Idle;
                    self.role = EffectivePortRole::Aes50 {
                        aes50_port: port,
                        eth_port: port.other(),
                        master: true,
                        trial: false,
                    };
                    return true;
                }
                if now_ms.wrapping_sub(started_ms) >= AES50_TRIAL_TIMEOUT_MS {
                    self.a50_probe_budget = self.a50_probe_budget.saturating_sub(1);
                    let jitter = u32::from(self.mac_m[5]) * 4;
                    self.a50_probe = Aes50ProbeState::Detaching {
                        next_try_ms: now_ms.wrapping_add(1500 + jitter),
                    };
                    self.role = EffectivePortRole::Single(port.other());
                    return false;
                }
                return true;
            }
            Aes50ProbeState::ActivePair { port, pair, started_ms } => {
                let p_idx = port as usize;
                if !self.link_up(port) || eth_seen[p_idx] {
                    self.a50_probe = Aes50ProbeState::Idle;
                    return false;
                }
                if now_ms.wrapping_sub(started_ms) >= AES50_PROBE_DWELL_MS {
                    // Check opposite pair's 3.072 MHz echo flag in REG_SMART_BCAST[23:20].
                    let opp_ok = match (port, pair) {
                        (Port::A, false) => (hw.smart_bcast & BCAST_A50A_CLK2_48K) != 0,
                        (Port::A, true) => (hw.smart_bcast & BCAST_A50A_CLK1_48K) != 0,
                        (Port::B, false) => (hw.smart_bcast & BCAST_A50B_CLK2_48K) != 0,
                        (Port::B, true) => (hw.smart_bcast & BCAST_A50B_CLK1_48K) != 0,
                    };
                    if opp_ok {
                        self.a50_probe = Aes50ProbeState::TrialMaster { port, started_ms: now_ms };
                        self.role = EffectivePortRole::Aes50 {
                            aes50_port: port,
                            eth_port: port.other(),
                            master: true,
                            trial: true,
                        };
                        return true;
                    }
                    if !pair {
                        self.a50_probe = Aes50ProbeState::ActivePair {
                            port,
                            pair: true,
                            started_ms: now_ms,
                        };
                    } else {
                        self.a50_probe = Aes50ProbeState::Idle;
                        self.a50_probe_budget = self.a50_probe_budget.saturating_sub(1);
                        let jitter = u32::from(self.mac_m[5]) * 4;
                        self.a50_backoff_until_ms = now_ms.wrapping_add(1500 + jitter);
                    }
                }
                return false;
            }
            Aes50ProbeState::Idle => {}
        }

        // A trial must not take over the only live Ethernet path during playback.
        // Established AES50 links and explicit port policies are handled above.
        if self.ever_running && !(hw.links.a_up && hw.links.b_up) {
            if (hw.links.a_up && a50_cand[0]) || (hw.links.b_up && a50_cand[1]) {
                self.pending_clear |= SMART_CLR_A50_CAND;
            }
            return false;
        }
        // Check passive 3.072 MHz clock or 0x88DD candidate on either linked non-Ethernet port.
        for port in [Port::A, Port::B] {
            let idx = port as usize;
            if self.link_up(port) && !eth_seen[idx] && (passive_clk[idx] || a50_cand[idx]) {
                self.a50_probe = Aes50ProbeState::AttachSlave { port, started_ms: now_ms };
                self.role = EffectivePortRole::Aes50 {
                    aes50_port: port,
                    eth_port: port.other(),
                    master: false,
                    trial: true,
                };
                return true;
            }
        }

        // Quiet-port active AES50 Slave probe after ~300 ms silence.
        if self.a50_probe_budget > 0
            && now_ms.wrapping_sub(self.dual_since_ms) >= AES50_QUIET_DELAY_MS
            && now_ms.wrapping_sub(self.a50_backoff_until_ms) < (1u32 << 31)
        {
            for port in [Port::A, Port::B] {
                let idx = port as usize;
                if self.link_up(port) && !eth_seen[idx] && !passive_clk[idx] {
                    self.a50_probe = Aes50ProbeState::ActivePair {
                        port,
                        pair: false,
                        started_ms: now_ms,
                    };
                    break;
                }
            }
        }
        false
    }

    fn link_up(&self, port: Port) -> bool {
        match port {
            Port::A => self.links.a_up,
            Port::B => self.links.b_up,
        }
    }

    fn pick_active_single(&mut self, hw: PortHwState) {
        if hw.links.a_up && !hw.links.b_up {
            self.active_port = Port::A;
        } else if hw.links.b_up && !hw.links.a_up {
            self.active_port = Port::B;
        }
    }

    fn build_directives(&mut self, _hw: PortHwState) -> PortHwDirectives {
        let clear_mask = self.pending_clear;
        self.pending_clear = 0;

        let (aes50_en, aes50_port, aes50_master) = match self.role {
            EffectivePortRole::Aes50 { aes50_port, master, .. } => (true, aes50_port, master),
            _ => (false, Port::A, false),
        };
        let (probe_clk_en_a, probe_clk_en_b, probe_pair) = match self.a50_probe {
            Aes50ProbeState::ActivePair { port: Port::A, pair, .. } => (true, false, pair),
            Aes50ProbeState::ActivePair { port: Port::B, pair, .. } => (false, true, pair),
            _ => (false, false, false),
        };

        let (a_tx, b_tx, a_rx, b_rx) = match self.role {
            EffectivePortRole::Single(Port::A) => (true, false, true, false),
            EffectivePortRole::Single(Port::B) => (false, true, false, true),
            EffectivePortRole::Probing { .. }
            | EffectivePortRole::ActiveStandby { .. }
            | EffectivePortRole::Lacp { .. }
            | EffectivePortRole::StaticLag { .. }
            | EffectivePortRole::DaisyChainSwitch { .. } => (true, true, true, true),
            EffectivePortRole::Aes50 { eth_port: Port::A, .. } => (true, false, true, false),
            EffectivePortRole::Aes50 { eth_port: Port::B, .. } => (false, true, false, true),
        };

        // Never enable switch_fwd_en while pending_lacp_promote waits for bridge_idle.
        let switch_fwd_en =
            self.role.is_bridge() && !self.pending_lacp_promote && !self.breaker_locked && !aes50_en;

        PortHwDirectives {
            a_tx,
            b_tx,
            a_rx,
            b_rx,
            switch_fwd_en,
            aes50_en: aes50_en && self.aes50_allowed,
            aes50_port,
            aes50_master,
            aes50_clk_rx_en: self.aes50_allowed
                && matches!(self.policy, PortPolicy::AutoSafe | PortPolicy::Aes50OnA | PortPolicy::Aes50OnB),
            probe_clk_en_a: probe_clk_en_a && self.aes50_allowed,
            probe_clk_en_b: probe_clk_en_b && self.aes50_allowed,
            probe_pair,
            sg_rx_mask_a: self.role.sg_rx_masked(Port::A),
            sg_rx_mask_b: self.role.sg_rx_masked(Port::B),
            clear_mask,
        }
    }

    /// Submit at most one queued probe frame on the shared FPGA `ctrl_ram`.
    pub fn flush_tx<F: FpgaPort>(&mut self, fpga: &mut F, tx_buf: &mut [u8; MAX_FRAME]) -> bool {
        self.flush_tx_probe(fpga, tx_buf).0
    }

    /// Like `flush_tx`, also returning the XID when a fresh `MAC_M` DHCP Discover is sent.
    pub(crate) fn flush_tx_probe<F: FpgaPort>(
        &mut self,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) -> (bool, Option<u32>) {
        let st = fpga.tx_status();
        if (st & TX_CTRL_STAT_SENDING) != 0 {
            return (false, None);
        }
        if let Some((cmd, retries)) = self.tx_in_flight.take() {
            if (st & TX_CTRL_STAT_ABORTED) != 0 {
                fpga.write_smart_clr(SMART_CLR_TX_ABORT);
                if retries < 2 {
                    self.tx_in_flight = Some((cmd, retries + 1));
                    return (self.submit_probe_cmd(cmd, retries + 1, fpga, tx_buf), None);
                }
            }
        }
        while self.tx_len > 0 {
            let Some(cmd) = self.tx_queue[self.tx_head].take() else {
                return (false, None);
            };
            self.tx_head = (self.tx_head + 1) % TX_QUEUE_CAP;
            self.tx_len -= 1;
            if matches!(
                cmd,
                ProbeTx::DhcpDiscover { use_mac_s: false, xid, .. }
                    if xid == self.xid_m
                        && (self.offer_m.is_some() || !matches!(self.phase, ProbePhase::DhcpDual { .. }))
            ) {
                continue;
            }
            let sent = self.submit_probe_cmd(cmd, 0, fpga, tx_buf);
            let mac_m_xid = match cmd {
                ProbeTx::DhcpDiscover { use_mac_s: false, xid, .. } if sent => Some(xid),
                _ => None,
            };
            return (sent, mac_m_xid);
        }
        (false, None)
    }

    fn submit_probe_cmd<F: FpgaPort>(
        &mut self,
        cmd: ProbeTx,
        retries: u8,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) -> bool {
        let (port, len) = match cmd {
            ProbeTx::Lacpdu(port) => (port, self.encode_lacpdu(port, tx_buf)),
            ProbeTx::DhcpDiscover { port, use_mac_s, xid } => {
                let src = if use_mac_s { self.mac_s } else { self.mac_m };
                (port, encode_dhcp_discover_with_hostname(src, xid, !use_mac_s, tx_buf))
            }
            ProbeTx::ArpProbe { port, target_ip } => {
                (port, encode_arp_probe(self.mac_s, target_ip, tx_buf))
            }
        };
        match fpga.tx_send_ts(&tx_buf[..len], port, false) {
            TxSubmit::Sent => {
                self.tx_in_flight = Some((cmd, retries));
                true
            }
            TxSubmit::Busy => {
                // Re-insert at front so next tick retries without reordering.
                self.tx_head = (self.tx_head + TX_QUEUE_CAP - 1) % TX_QUEUE_CAP;
                self.tx_queue[self.tx_head] = Some(cmd);
                self.tx_len += 1;
                false
            }
            TxSubmit::Aborted => {
                fpga.write_smart_clr(SMART_CLR_TX_ABORT);
                false
            }
        }
    }

    fn encode_lacpdu(&self, port: Port, out: &mut [u8; MAX_FRAME]) -> usize {
        const LEN: usize = 124;
        out[..LEN].fill(0);
        let src = if port == self.active_port { self.mac_m } else { self.mac_s };
        let port_num: u16 = if port == self.active_port { 1 } else { 2 };
        let idx = port as usize;
        out[0..6].copy_from_slice(&LACP_DST_MAC);
        out[6..12].copy_from_slice(&src);
        out[12..14].copy_from_slice(&ETHERTYPE_LACP.to_be_bytes());
        out[14] = 0x01; // LACP subtype
        out[15] = 0x01; // Version 1

        // Actor Info TLV (20 B)
        out[16] = 0x01;
        out[17] = 20;
        out[18..20].copy_from_slice(&0x8000u16.to_be_bytes());
        out[20..26].copy_from_slice(&self.mac_m); // shared Actor System ID
        out[26..28].copy_from_slice(&1u16.to_be_bytes()); // Actor Key = 1
        out[28..30].copy_from_slice(&0x8000u16.to_be_bytes());
        out[30..32].copy_from_slice(&port_num.to_be_bytes());
        out[32] = self.lacp_actor_state[idx];

        // Partner Info TLV (20 B)
        let p = self.lacp_partner[idx];
        out[36] = 0x02;
        out[37] = 20;
        if p.seen {
            out[38..40].copy_from_slice(&p.sys_prio.to_be_bytes());
            out[40..46].copy_from_slice(&p.sys_id);
            out[46..48].copy_from_slice(&p.key.to_be_bytes());
            out[48..50].copy_from_slice(&p.port_prio.to_be_bytes());
            out[50..52].copy_from_slice(&p.port_num.to_be_bytes());
            out[52] = p.state;
        }

        // Collector Info TLV (16 B)
        out[56] = 0x03;
        out[57] = 16;
        LEN
    }
}

impl Default for SmartPortManager {
    fn default() -> Self {
        Self::new()
    }
}

pub fn ipv4_header_checksum(hdr: &[u8]) -> u16 {
    let mut sum = 0u32;
    let mut i = 0;
    while i + 1 < hdr.len() {
        sum += u32::from(u16::from_be_bytes([hdr[i], hdr[i + 1]]));
        i += 2;
    }
    while (sum >> 16) != 0 {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

/// Build an RFC 5227 ARP Probe (`sender_ip = 0.0.0.0`, 60 B zero-padded).
pub fn encode_arp_probe(src_mac: [u8; 6], target_ip: [u8; 4], out: &mut [u8]) -> usize {
    out[..60].fill(0);
    out[0..6].fill(0xFF);
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_ARP.to_be_bytes());
    out[14..16].copy_from_slice(&1u16.to_be_bytes()); // HTYPE = Ethernet
    out[16..18].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    out[18] = 6; // HLEN
    out[19] = 4; // PLEN
    out[20..22].copy_from_slice(&1u16.to_be_bytes()); // Request
    out[22..28].copy_from_slice(&src_mac);
    // SPA = 0.0.0.0 (bytes 28..32), THA = 00..00 (bytes 32..38)
    out[38..42].copy_from_slice(&target_ip);
    60
}

const DHCP_HOSTNAME_PREFIX: &[u8; 8] = b"S32flex-";
const DHCP_HOSTNAME_LEN: usize = DHCP_HOSTNAME_PREFIX.len() + 6;
pub(crate) const DHCP_OPT12_LEN: usize = 2 + DHCP_HOSTNAME_LEN;

/// Append DHCP Option 12 (`S32flex-` + uppercase last 3 bytes of `mac_m`) at `buf[pos..]`.
/// Caller must reserve at least `DHCP_OPT12_LEN` bytes starting at `pos`.
pub(crate) fn write_dhcp_hostname_opt(buf: &mut [u8], pos: usize, mac_m: [u8; 6]) -> usize {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    debug_assert!(pos.saturating_add(DHCP_OPT12_LEN) <= buf.len());
    buf[pos] = 12;
    buf[pos + 1] = DHCP_HOSTNAME_LEN as u8;
    let name_start = pos + 2;
    let hex_start = name_start + DHCP_HOSTNAME_PREFIX.len();
    buf[name_start..hex_start].copy_from_slice(DHCP_HOSTNAME_PREFIX);
    let mut p = hex_start;
    for &byte in &mac_m[3..6] {
        buf[p] = HEX[(byte >> 4) as usize];
        buf[p + 1] = HEX[(byte & 0x0F) as usize];
        p += 2;
    }
    p
}

/// Build a DHCP Discover frame, optionally appending Option 12 for `MAC_M`.
/// Returns `0` without writing when `out` is smaller than the encoded frame.
pub(crate) fn encode_dhcp_discover_with_hostname(
    src_mac: [u8; 6],
    xid: u32,
    include_hostname: bool,
    out: &mut [u8],
) -> usize {
    let bootp_len: usize = if include_hostname {
        240 + 16 + DHCP_OPT12_LEN
    } else {
        240 + 16
    };
    let udp_len: usize = 8 + bootp_len;
    let ip_len: usize = 20 + udp_len;
    let total: usize = 14 + ip_len;
    if out.len() < total {
        return 0;
    }

    out[..total].fill(0);
    out[0..6].fill(0xFF);
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());

    // IPv4 header
    out[14] = 0x45;
    out[16..18].copy_from_slice(&(ip_len as u16).to_be_bytes());
    out[22] = 64; // TTL
    out[23] = 17; // UDP
    out[30..34].fill(0xFF); // 255.255.255.255
    let csum = ipv4_header_checksum(&out[14..34]);
    out[24..26].copy_from_slice(&csum.to_be_bytes());

    // UDP header (68 -> 67, checksum 0 optional for IPv4)
    out[34..36].copy_from_slice(&68u16.to_be_bytes());
    out[36..38].copy_from_slice(&67u16.to_be_bytes());
    out[38..40].copy_from_slice(&(udp_len as u16).to_be_bytes());

    // BOOTP / DHCP Discover
    let b = &mut out[42..total];
    b[0] = 1; // BOOTREQUEST
    b[1] = 1; // Ethernet
    b[2] = 6; // HLEN
    b[4..8].copy_from_slice(&xid.to_be_bytes());
    b[28..34].copy_from_slice(&src_mac);
    b[236..240].copy_from_slice(&[99, 130, 83, 99]); // DHCP magic
    // Option 53 = DHCP Discover (1)
    let mut p = 240;
    b[p..p + 3].copy_from_slice(&[53, 1, 1]);
    p += 3;
    // Option 55 = Parameter Request List (mask, router, dns)
    b[p..p + 4].copy_from_slice(&[55, 2, 1, 3]);
    p += 4;
    if include_hostname {
        p = write_dhcp_hostname_opt(b, p, src_mac);
    }
    // Option 255 = End
    b[p] = 255;
    total
}

/// Build a minimal anonymous DHCP Discover frame (Eth + IPv4 + UDP + BOOTP + options).
/// Omits Option 12 to keep `MAC_S` probes anonymous and preserve existing callers;
/// `MAC_M` client Discovers use `encode_dhcp_discover_with_hostname`.
pub fn encode_dhcp_discover(src_mac: [u8; 6], xid: u32, out: &mut [u8]) -> usize {
    encode_dhcp_discover_with_hostname(src_mac, xid, false, out)
}
