//! Zero-heap IPv4 control stack: ARP, ICMP Echo, DHCP client (`MAC_M` only),
//! AutoIP `169.254.x.x` fallback, IGMPv2 join/leave, and SAP/SDP announcements.

use crate::config::{Aes67RxSlotConfig, Aes67TxConfig, IpConfig, IpMode};
use crate::fpga::{FpgaPort, Port, TxSubmit, MAX_FRAME};
use crate::ptp::{PTP_EVENT_PORT, PTP_GENERAL_PORT, PTP_MCAST_IP};
use crate::smart_port::{
    encode_arp_probe, encode_dhcp_discover_with_hostname, ipv4_header_checksum, slave_mac,
    write_dhcp_hostname_opt, DhcpOfferInfo, EffectivePortRole, DHCP_OPT12_LEN, ETHERTYPE_ARP,
    ETHERTYPE_IPV4,
};

pub const SAP_MCAST_IP: [u8; 4] = [239, 255, 255, 255];
pub const SAP_PORT: u16 = 9875;
pub const IGMP_LEAVE_IP: [u8; 4] = [224, 0, 0, 2];

const DHCP_RETRY_MS: u32 = 1_500;
const DHCP_AUTOIP_FALLBACK_RETRIES: u8 = 3;
const DHCP_AUTOIP_RETRY_MS: u32 = 30_000;
const AUTOIP_PROBE_MS: u32 = 400;
const SAP_INTERVAL_MS: u32 = 2_500;
const IGMP_REPORT_INTERVAL_MS: u32 = 15_000;
const ARP_CACHE_SIZE: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IpSource {
    Unbound,
    Static,
    Dhcp,
    AutoIp,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DhcpState {
    Static,
    Discovering { started_ms: u32, retries: u8 },
    Selecting { started_ms: u32, retries: u8, keep_autoip: bool },
    Bound,
    Renewing { last_tx_ms: u32 },
    Rebinding { last_tx_ms: u32 },
    AutoIpProbe { cand_ip: [u8; 4], probes_sent: u8, last_ms: u32 },
    AutoIpBound { last_dhcp_ms: u32 },
}

#[derive(Clone, Copy, Debug, Default)]
struct ArpEntry {
    valid: bool,
    ip: [u8; 4],
    mac: [u8; 6],
    port: u8,
    last_ms: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NetRxEvent {
    Handled,
    PtpUdp {
        payload_off: usize,
        payload_len: usize,
    },
    HttpTcp {
        src_mac: [u8; 6],
        src_ip: [u8; 4],
        tcp_off: usize,
        tcp_len: usize,
        rx_port: Port,
    },
}

pub struct NetStack {
    mac_m: [u8; 6],
    cfg: IpConfig,
    cur_ip: [u8; 4],
    cur_mask: [u8; 4],
    cur_gw: [u8; 4],
    source: IpSource,
    ip_changed: bool,
    dhcp: DhcpState,
    dhcp_xid: u32,
    dhcp_server: [u8; 4],
    dhcp_server_mac: [u8; 6],
    dhcp_offered: [u8; 4],
    dhcp_mask: [u8; 4],
    dhcp_gw: [u8; 4],
    lease_start_ms: u32,
    lease_s: u32,
    autoip_seed: u16,
    arp: [ArpEntry; ARP_CACHE_SIZE],
    arp_rr: usize,
    last_igmp_ms: u32,
    igmp_due: bool,
    igmp_groups: [[u8; 4]; 10],
    igmp_group_count: usize,
    igmp_report_pending: u16,
    igmp_leave_queue: [[u8; 4]; 10],
    igmp_leave_count: usize,
    sap_stream_idx: u8,
    last_sap_ms: u32,
    sap_prev_mask: u8,
}

impl NetStack {
    pub const fn new() -> Self {
        Self {
            mac_m: [0; 6],
            cfg: IpConfig::DEFAULT,
            cur_ip: [0; 4],
            cur_mask: [0; 4],
            cur_gw: [0; 4],
            source: IpSource::Unbound,
            ip_changed: false,
            dhcp: DhcpState::Discovering { started_ms: 0, retries: 0 },
            dhcp_xid: 0x5332_0001,
            dhcp_server: [0; 4],
            dhcp_server_mac: [0; 6],
            dhcp_offered: [0; 4],
            dhcp_mask: [255, 255, 255, 0],
            dhcp_gw: [0; 4],
            lease_start_ms: 0,
            lease_s: 3600,
            autoip_seed: 0,
            arp: [ArpEntry {
                valid: false,
                ip: [0; 4],
                mac: [0; 6],
                port: 0,
                last_ms: 0,
            }; ARP_CACHE_SIZE],
            arp_rr: 0,
            last_igmp_ms: 0,
            igmp_due: false,
            igmp_groups: [[0; 4]; 10],
            igmp_group_count: 0,
            igmp_report_pending: 0,
            igmp_leave_queue: [[0; 4]; 10],
            igmp_leave_count: 0,
            sap_stream_idx: 0,
            last_sap_ms: 0,
            sap_prev_mask: 0,
        }
    }

    pub fn init(&mut self, mac_m: [u8; 6], cfg: IpConfig, now_ms: u32) {
        self.mac_m = mac_m;
        self.autoip_seed = u16::from_be_bytes([mac_m[4], mac_m[5]]);
        self.dhcp_xid = u32::from_be_bytes([mac_m[2], mac_m[3], mac_m[4], mac_m[5]]) ^ 0xA55A_3200;
        self.apply_ip_config(cfg, now_ms);
    }

    pub fn apply_ip_config(&mut self, cfg: IpConfig, now_ms: u32) {
        self.cfg = cfg;
        match cfg.mode {
            IpMode::Static => {
                self.set_bound_ip(cfg.ip, cfg.mask, cfg.gw, IpSource::Static);
                self.dhcp = DhcpState::Static;
            }
            IpMode::DhcpAutoIp => {
                self.cur_ip = [0; 4];
                self.cur_mask = [0; 4];
                self.cur_gw = [0; 4];
                self.source = IpSource::Unbound;
                self.ip_changed = true;
                self.igmp_report_pending = 0;
                self.igmp_leave_count = 0;
                self.igmp_due = false;
                self.dhcp_server = [0; 4];
                self.dhcp_server_mac = [0; 6];
                self.dhcp_offered = [0; 4];
                self.next_dhcp_xid();
                self.dhcp = DhcpState::Discovering {
                    started_ms: now_ms,
                    retries: 0,
                };
            }
        }
    }

    pub const fn ip(&self) -> [u8; 4] {
        self.cur_ip
    }

    pub const fn mask(&self) -> [u8; 4] {
        self.cur_mask
    }

    pub const fn gw(&self) -> [u8; 4] {
        self.cur_gw
    }

    pub const fn source(&self) -> IpSource {
        self.source
    }

    pub fn take_ip_changed(&mut self) -> bool {
        let c = self.ip_changed;
        self.ip_changed = false;
        c
    }

    fn set_bound_ip(&mut self, ip: [u8; 4], mask: [u8; 4], gw: [u8; 4], src: IpSource) {
        if self.cur_ip != ip || self.cur_mask != mask || self.cur_gw != gw || self.source != src {
            self.cur_ip = ip;
            self.cur_mask = mask;
            self.cur_gw = gw;
            self.source = src;
            self.ip_changed = true;
            self.igmp_due = true;
            self.schedule_all_igmp_reports();
        }
    }

    fn clear_bound_ip(&mut self) {
        if self.cur_ip != [0; 4]
            || self.cur_mask != [0; 4]
            || self.cur_gw != [0; 4]
            || self.source != IpSource::Unbound
        {
            self.cur_ip = [0; 4];
            self.cur_mask = [0; 4];
            self.cur_gw = [0; 4];
            self.source = IpSource::Unbound;
            self.ip_changed = true;
            self.igmp_report_pending = 0;
            self.igmp_leave_count = 0;
            self.igmp_due = false;
        }
    }

    fn next_dhcp_xid(&mut self) -> u32 {
        self.dhcp_xid = self.dhcp_xid.wrapping_add(1);
        if self.dhcp_xid == 0 {
            self.dhcp_xid = 1;
        }
        self.dhcp_xid
    }

    fn abandon_offer_keep_autoip(&mut self, now_ms: u32) {
        self.dhcp_server = [0; 4];
        self.dhcp_server_mac = [0; 6];
        self.dhcp_offered = [0; 4];
        self.next_dhcp_xid();
        self.dhcp = DhcpState::AutoIpBound { last_dhcp_ms: now_ms };
    }

    fn restart_discover(&mut self, now_ms: u32) {
        self.clear_bound_ip();
        self.dhcp_server = [0; 4];
        self.dhcp_server_mac = [0; 6];
        self.dhcp_offered = [0; 4];
        self.next_dhcp_xid();
        self.dhcp = DhcpState::Discovering {
            started_ms: now_ms,
            retries: 0,
        };
    }

    pub(crate) fn discovering_xid(&self) -> Option<u32> {
        (self.cfg.mode == IpMode::DhcpAutoIp && matches!(self.dhcp, DhcpState::Discovering { .. }))
            .then_some(self.dhcp_xid)
    }

    pub(crate) fn on_smart_port_discover_sent(&mut self, now_ms: u32, xid: u32) {
        match self.dhcp {
            DhcpState::Discovering { retries, .. } => {
                if self.dhcp_xid == xid && retries < DHCP_AUTOIP_FALLBACK_RETRIES {
                    self.dhcp = DhcpState::Discovering {
                        started_ms: now_ms,
                        retries: retries + 1,
                    };
                }
            }
            DhcpState::AutoIpBound { .. } => {
                self.dhcp_xid = xid;
                self.dhcp = DhcpState::AutoIpBound { last_dhcp_ms: now_ms };
            }
            _ => {}
        }
    }

    fn schedule_all_igmp_reports(&mut self) {
        self.igmp_report_pending = if self.igmp_group_count == 0 {
            0
        } else {
            (1u16 << self.igmp_group_count) - 1
        };
    }

    fn schedule_igmp_report_for(&mut self, grp: [u8; 4]) {
        for i in 0..self.igmp_group_count {
            if self.igmp_groups[i] == grp {
                self.igmp_report_pending |= 1u16 << i;
                break;
            }
        }
    }

    fn enqueue_igmp_leave(&mut self, grp: [u8; 4]) {
        if self.igmp_leave_queue[..self.igmp_leave_count].contains(&grp) {
            return;
        }
        if self.igmp_leave_count < self.igmp_leave_queue.len() {
            self.igmp_leave_queue[self.igmp_leave_count] = grp;
            self.igmp_leave_count += 1;
        }
    }

    fn remove_igmp_leave(&mut self, grp: [u8; 4]) {
        let mut i = 0;
        while i < self.igmp_leave_count {
            if self.igmp_leave_queue[i] == grp {
                self.igmp_leave_count -= 1;
                for k in i..self.igmp_leave_count {
                    self.igmp_leave_queue[k] = self.igmp_leave_queue[k + 1];
                }
            } else {
                i += 1;
            }
        }
    }

    fn flush_igmp<F: FpgaPort>(
        &mut self,
        now_ms: Option<u32>,
        port: Port,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        if self.cur_ip == [0; 4] {
            return;
        }
        while self.igmp_leave_count > 0 {
            let grp = self.igmp_leave_queue[0];
            let len = encode_igmp_v2(self.mac_m, self.cur_ip, 0x17, IGMP_LEAVE_IP, grp, tx_buf);
            match send_padded(fpga, port, tx_buf, len) {
                TxSubmit::Sent | TxSubmit::Aborted => {
                    self.igmp_leave_count -= 1;
                    for k in 0..self.igmp_leave_count {
                        self.igmp_leave_queue[k] = self.igmp_leave_queue[k + 1];
                    }
                }
                TxSubmit::Busy => return,
            }
        }
        let had_pending = self.igmp_report_pending != 0;
        for i in 0..self.igmp_group_count {
            let bit = 1u16 << i;
            if (self.igmp_report_pending & bit) == 0 {
                continue;
            }
            let grp = self.igmp_groups[i];
            let len = encode_igmp_v2(self.mac_m, self.cur_ip, 0x16, grp, grp, tx_buf);
            match send_padded(fpga, port, tx_buf, len) {
                TxSubmit::Sent | TxSubmit::Aborted => {
                    self.igmp_report_pending &= !bit;
                }
                TxSubmit::Busy => return,
            }
        }
        if had_pending && self.igmp_report_pending == 0 {
            if let Some(ms) = now_ms {
                self.last_igmp_ms = ms;
            }
        }
    }

    /// Resolve outgoing port strictly honoring active-port and AES50 isolation rules.
    pub fn route_tx_port(role: EffectivePortRole, peer_port: Option<Port>) -> Port {
        match role {
            EffectivePortRole::Lacp { primary }
            | EffectivePortRole::StaticLag { primary }
            | EffectivePortRole::DaisyChainSwitch { primary } => peer_port.unwrap_or(primary),
            _ => role.primary_eth(),
        }
    }

    pub fn lookup_arp(&self, ip: [u8; 4]) -> Option<([u8; 6], Port)> {
        for e in &self.arp {
            if e.valid && e.ip == ip {
                let p = if e.port == 1 { Port::B } else { Port::A };
                return Some((e.mac, p));
            }
        }
        None
    }

    fn record_arp(&mut self, ip: [u8; 4], mac: [u8; 6], port: Port, now_ms: u32) {
        if ip == [0; 4] || mac == self.mac_m {
            return;
        }
        for e in &mut self.arp {
            if e.valid && e.ip == ip {
                e.mac = mac;
                e.port = port as u8;
                e.last_ms = now_ms;
                return;
            }
        }
        let idx = self.arp_rr % ARP_CACHE_SIZE;
        self.arp_rr = (self.arp_rr + 1) % ARP_CACHE_SIZE;
        self.arp[idx] = ArpEntry {
            valid: true,
            ip,
            mac,
            port: port as u8,
            last_ms: now_ms,
        };
    }

    /// Accept the first valid `MAC_M` DHCP Offer captured by `SmartPortManager`.
    pub fn on_smart_port_dhcp_offer(&mut self, now_ms: u32, offer: DhcpOfferInfo) {
        if self.cfg.mode != IpMode::DhcpAutoIp || offer.yiaddr == [0; 4] {
            return;
        }
        if matches!(self.dhcp, DhcpState::Discovering { .. } | DhcpState::AutoIpProbe { .. } | DhcpState::AutoIpBound { .. }) {
            let keep_autoip = matches!(self.dhcp, DhcpState::AutoIpBound { .. })
                && self.source == IpSource::AutoIp
                && self.cur_ip != [0; 4];
            self.dhcp_xid = offer.xid;
            self.dhcp_offered = offer.yiaddr;
            self.dhcp_server = offer.server_ip;
            self.dhcp_server_mac = [0; 6];
            self.dhcp_mask = offer.mask;
            self.dhcp_gw = offer.gw;
            self.lease_s = offer.lease_s.clamp(60, 2_000_000);
            self.dhcp = DhcpState::Selecting {
                started_ms: now_ms.wrapping_sub(DHCP_RETRY_MS), // send Request immediately on next poll
                retries: 0,
                keep_autoip,
            };
        }
    }

    /// Update tracked multicast memberships and send IGMPv2 Leave for removed groups.
    pub fn sync_multicast_groups<F: FpgaPort>(
        &mut self,
        tx_cfg: &Aes67TxConfig,
        rx_slots: &[Aes67RxSlotConfig; 4],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        let mut next = [[0u8; 4]; 10];
        let mut n = 0usize;
        next[n] = PTP_MCAST_IP;
        n += 1;
        next[n] = SAP_MCAST_IP;
        n += 1;
        for s in 0..4u8 {
            if (tx_cfg.enable_mask & (1 << s)) != 0 && n < next.len() {
                let mut ip = tx_cfg.base_mcast;
                ip[3] = ip[3].wrapping_add(s);
                if !next[..n].contains(&ip) {
                    next[n] = ip;
                    n += 1;
                }
            }
        }
        for slot in rx_slots {
            if slot.enable && n < next.len() && !next[..n].contains(&slot.mcast_ip) {
                next[n] = slot.mcast_ip;
                n += 1;
            }
        }

        if self.cur_ip != [0; 4] {
            for i in 0..self.igmp_group_count {
                let old = self.igmp_groups[i];
                if !next[..n].contains(&old) {
                    self.enqueue_igmp_leave(old);
                }
            }
        }

        let mut new_pending = 0u16;
        for (new_idx, &grp) in next[..n].iter().enumerate() {
            self.remove_igmp_leave(grp);
            if let Some(old_idx) = self.igmp_groups[..self.igmp_group_count]
                .iter()
                .position(|&g| g == grp)
            {
                if (self.igmp_report_pending & (1u16 << old_idx)) != 0 {
                    new_pending |= 1u16 << new_idx;
                }
            } else {
                new_pending |= 1u16 << new_idx;
            }
        }

        self.igmp_groups[..n].copy_from_slice(&next[..n]);
        self.igmp_group_count = n;
        self.igmp_report_pending = new_pending;
        self.flush_igmp(None, role.primary_eth(), fpga, tx_buf);
    }

    fn next_autoip(&mut self) -> [u8; 4] {
        self.autoip_seed = self.autoip_seed.wrapping_add(257);
        let hi = ((self.autoip_seed >> 8) as u8).clamp(1, 254);
        let lo = ((self.autoip_seed & 0xFF) as u8).clamp(1, 254);
        [169, 254, hi, lo]
    }

    pub fn poll<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        role: EffectivePortRole,
        tx_cfg: &Aes67TxConfig,
        gm_clock_id: [u8; 8],
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        self.poll_inner(now_ms, role, tx_cfg, gm_clock_id, false, fpga, tx_buf);
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn poll_inner<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        role: EffectivePortRole,
        tx_cfg: &Aes67TxConfig,
        gm_clock_id: [u8; 8],
        suppress_discover_tx: bool,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        let port = role.primary_eth();

        // DHCP/AutoIP always uses MAC_M (never probe-only MAC_S).
        match self.dhcp {
            DhcpState::Static => {}
            DhcpState::Discovering { started_ms, retries } => {
                if retries == 0 || now_ms.wrapping_sub(started_ms) >= DHCP_RETRY_MS {
                    if retries >= DHCP_AUTOIP_FALLBACK_RETRIES {
                        let cand = self.next_autoip();
                        self.dhcp = DhcpState::AutoIpProbe {
                            cand_ip: cand,
                            probes_sent: 0,
                            last_ms: now_ms.wrapping_sub(AUTOIP_PROBE_MS),
                        };
                    } else if !suppress_discover_tx {
                        let len = encode_dhcp_discover_with_hostname(self.mac_m, self.dhcp_xid, true, tx_buf);
                        if send_padded(fpga, port, tx_buf, len) == TxSubmit::Sent {
                            self.dhcp = DhcpState::Discovering {
                                started_ms: now_ms,
                                retries: retries + 1,
                            };
                        }
                    }
                }
            }
            DhcpState::Selecting { started_ms, retries, keep_autoip } => {
                if now_ms.wrapping_sub(started_ms) >= DHCP_RETRY_MS {
                    if retries >= 3 {
                        if keep_autoip {
                            self.abandon_offer_keep_autoip(now_ms);
                        } else {
                            self.restart_discover(now_ms);
                        }
                    } else {
                        let len = encode_dhcp_request(
                            self.mac_m,
                            self.dhcp_xid,
                            self.dhcp_offered,
                            self.dhcp_server,
                            tx_buf,
                        );
                        if send_padded(fpga, port, tx_buf, len) == TxSubmit::Sent {
                            self.dhcp = DhcpState::Selecting {
                                started_ms: now_ms,
                                retries: retries + 1,
                                keep_autoip,
                            };
                        }
                    }
                }
            }
            DhcpState::Bound => {
                let elapsed = now_ms.wrapping_sub(self.lease_start_ms);
                let lease_ms = self.lease_s.saturating_mul(1_000);
                let t2_ms = self.lease_s.saturating_mul(875);
                let t1_ms = self.lease_s.saturating_mul(500);
                if elapsed >= lease_ms {
                    self.restart_discover(now_ms);
                } else if elapsed >= t2_ms {
                    self.next_dhcp_xid();
                    let len = encode_dhcp_renew_request(
                        self.mac_m,
                        [0xFF; 6],
                        self.cur_ip,
                        [255, 255, 255, 255],
                        self.dhcp_xid,
                        tx_buf,
                    );
                    let sent_ms = if send_padded(fpga, port, tx_buf, len) == TxSubmit::Sent {
                        now_ms
                    } else {
                        now_ms.wrapping_sub(DHCP_RETRY_MS)
                    };
                    self.dhcp = DhcpState::Rebinding { last_tx_ms: sent_ms };
                } else if elapsed >= t1_ms {
                    self.next_dhcp_xid();
                    let (dst_mac, dst_ip, out_port) = self.renew_target(role, port);
                    let len = encode_dhcp_renew_request(
                        self.mac_m,
                        dst_mac,
                        self.cur_ip,
                        dst_ip,
                        self.dhcp_xid,
                        tx_buf,
                    );
                    let sent_ms = if send_padded(fpga, out_port, tx_buf, len) == TxSubmit::Sent {
                        now_ms
                    } else {
                        now_ms.wrapping_sub(DHCP_RETRY_MS)
                    };
                    self.dhcp = DhcpState::Renewing { last_tx_ms: sent_ms };
                }
            }
            DhcpState::Renewing { last_tx_ms } => {
                let elapsed = now_ms.wrapping_sub(self.lease_start_ms);
                let lease_ms = self.lease_s.saturating_mul(1_000);
                let t2_ms = self.lease_s.saturating_mul(875);
                if elapsed >= lease_ms {
                    self.restart_discover(now_ms);
                } else if elapsed >= t2_ms {
                    self.next_dhcp_xid();
                    let len = encode_dhcp_renew_request(
                        self.mac_m,
                        [0xFF; 6],
                        self.cur_ip,
                        [255, 255, 255, 255],
                        self.dhcp_xid,
                        tx_buf,
                    );
                    let sent_ms = if send_padded(fpga, port, tx_buf, len) == TxSubmit::Sent {
                        now_ms
                    } else {
                        now_ms.wrapping_sub(DHCP_RETRY_MS)
                    };
                    self.dhcp = DhcpState::Rebinding { last_tx_ms: sent_ms };
                } else if now_ms.wrapping_sub(last_tx_ms) >= DHCP_RETRY_MS {
                    let (dst_mac, dst_ip, out_port) = self.renew_target(role, port);
                    let len = encode_dhcp_renew_request(
                        self.mac_m,
                        dst_mac,
                        self.cur_ip,
                        dst_ip,
                        self.dhcp_xid,
                        tx_buf,
                    );
                    if send_padded(fpga, out_port, tx_buf, len) == TxSubmit::Sent {
                        self.dhcp = DhcpState::Renewing { last_tx_ms: now_ms };
                    }
                }
            }
            DhcpState::Rebinding { last_tx_ms } => {
                let elapsed = now_ms.wrapping_sub(self.lease_start_ms);
                let lease_ms = self.lease_s.saturating_mul(1_000);
                if elapsed >= lease_ms {
                    self.restart_discover(now_ms);
                } else if now_ms.wrapping_sub(last_tx_ms) >= DHCP_RETRY_MS {
                    let len = encode_dhcp_renew_request(
                        self.mac_m,
                        [0xFF; 6],
                        self.cur_ip,
                        [255, 255, 255, 255],
                        self.dhcp_xid,
                        tx_buf,
                    );
                    if send_padded(fpga, port, tx_buf, len) == TxSubmit::Sent {
                        self.dhcp = DhcpState::Rebinding { last_tx_ms: now_ms };
                    }
                }
            }
            DhcpState::AutoIpProbe { cand_ip, probes_sent, last_ms } => {
                if now_ms.wrapping_sub(last_ms) >= AUTOIP_PROBE_MS {
                    if probes_sent >= 3 {
                        self.set_bound_ip(cand_ip, [255, 255, 0, 0], [0, 0, 0, 0], IpSource::AutoIp);
                        let len = encode_arp_announce(self.mac_m, cand_ip, tx_buf);
                        let _ = send_padded(fpga, port, tx_buf, len);
                        self.dhcp = DhcpState::AutoIpBound { last_dhcp_ms: now_ms };
                    } else {
                        let len = encode_arp_probe(self.mac_m, cand_ip, tx_buf);
                        if send_padded(fpga, port, tx_buf, len) == TxSubmit::Sent {
                            self.dhcp = DhcpState::AutoIpProbe {
                                cand_ip,
                                probes_sent: probes_sent + 1,
                                last_ms: now_ms,
                            };
                        }
                    }
                }
            }
            DhcpState::AutoIpBound { last_dhcp_ms } => {
                if !suppress_discover_tx
                    && now_ms.wrapping_sub(last_dhcp_ms) >= DHCP_AUTOIP_RETRY_MS
                {
                    let xid = self.dhcp_xid.wrapping_add(1).max(1);
                    let len = encode_dhcp_discover_with_hostname(self.mac_m, xid, true, tx_buf);
                    match send_padded(fpga, port, tx_buf, len) {
                        TxSubmit::Sent => {
                            self.dhcp_xid = xid;
                            self.dhcp = DhcpState::AutoIpBound { last_dhcp_ms: now_ms };
                        }
                        TxSubmit::Aborted => {
                            self.dhcp = DhcpState::AutoIpBound { last_dhcp_ms: now_ms };
                        }
                        TxSubmit::Busy => {}
                    }
                }
            }
        }

        if self.cur_ip == [0; 4] {
            return;
        }

        if self.igmp_due
            || (self.igmp_report_pending == 0
                && now_ms.wrapping_sub(self.last_igmp_ms) >= IGMP_REPORT_INTERVAL_MS)
        {
            self.igmp_due = false;
            self.schedule_all_igmp_reports();
            if self.igmp_group_count == 0 {
                self.last_igmp_ms = now_ms;
            }
        }
        self.flush_igmp(Some(now_ms), port, fpga, tx_buf);

        let disabled = self.sap_prev_mask & !tx_cfg.enable_mask;
        if disabled != 0 {
            for s in 0..4u8 {
                if (disabled & (1 << s)) != 0 {
                    let len = encode_sap_sdp(self.mac_m, self.cur_ip, tx_cfg, s, gm_clock_id, true, tx_buf);
                    let _ = send_padded(fpga, port, tx_buf, len);
                }
            }
        }
        self.sap_prev_mask = tx_cfg.enable_mask;

        if tx_cfg.enable_mask != 0 && now_ms.wrapping_sub(self.last_sap_ms) >= SAP_INTERVAL_MS {
            self.last_sap_ms = now_ms;
            for _ in 0..4 {
                let s = self.sap_stream_idx & 3;
                self.sap_stream_idx = (self.sap_stream_idx + 1) & 3;
                if (tx_cfg.enable_mask & (1 << s)) != 0 {
                    let len = encode_sap_sdp(self.mac_m, self.cur_ip, tx_cfg, s, gm_clock_id, false, tx_buf);
                    let _ = send_padded(fpga, port, tx_buf, len);
                    break;
                }
            }
        }
    }

    /// Process an incoming L2 Ethernet frame (ARP, ICMP, IGMP, DHCP, PTP UDP, HTTP TCP).
    pub fn on_rx_frame<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        rx_port: Port,
        frame: &[u8],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) -> NetRxEvent {
        if frame.len() < 14 {
            return NetRxEvent::Handled;
        }
        let ethertype = u16::from_be_bytes([frame[12], frame[13]]);
        match ethertype {
            ETHERTYPE_ARP => {
                self.handle_arp(now_ms, rx_port, frame, role, fpga, tx_buf);
                NetRxEvent::Handled
            }
            ETHERTYPE_IPV4 => self.handle_ipv4(now_ms, rx_port, frame, role, fpga, tx_buf),
            _ => NetRxEvent::Handled,
        }
    }

    fn handle_arp<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        rx_port: Port,
        frame: &[u8],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) {
        if frame.len() < 42 {
            return;
        }
        let oper = u16::from_be_bytes([frame[20], frame[21]]);
        let mut sha = [0u8; 6];
        sha.copy_from_slice(&frame[22..28]);
        let mut spa = [0u8; 4];
        spa.copy_from_slice(&frame[28..32]);
        let mut tpa = [0u8; 4];
        tpa.copy_from_slice(&frame[38..42]);

        self.record_arp(spa, sha, rx_port, now_ms);
        let is_self = sha == self.mac_m || sha == slave_mac(self.mac_m);

        // AutoIP conflict check (RFC 3927).
        if !is_self {
            match self.dhcp {
                DhcpState::AutoIpProbe { cand_ip, .. } if spa == cand_ip || tpa == cand_ip => {
                    let next = self.next_autoip();
                    self.dhcp = DhcpState::AutoIpProbe {
                        cand_ip: next,
                        probes_sent: 0,
                        last_ms: now_ms,
                    };
                    return;
                }
                DhcpState::AutoIpBound { .. }
                    if self.source == IpSource::AutoIp && self.cur_ip != [0; 4] && spa == self.cur_ip =>
                {
                    self.clear_bound_ip();
                    let next = self.next_autoip();
                    self.dhcp = DhcpState::AutoIpProbe {
                        cand_ip: next,
                        probes_sent: 0,
                        last_ms: now_ms,
                    };
                    return;
                }
                DhcpState::Selecting { started_ms, retries, keep_autoip: true }
                    if self.source == IpSource::AutoIp && self.cur_ip != [0; 4] && spa == self.cur_ip =>
                {
                    self.clear_bound_ip();
                    self.dhcp = DhcpState::Selecting {
                        started_ms,
                        retries,
                        keep_autoip: false,
                    };
                    return;
                }
                _ => {}
            }
        }

        if !is_self && oper == 1 && self.cur_ip != [0; 4] && tpa == self.cur_ip {
            let mut reply = [0u8; 60];
            reply[0..6].copy_from_slice(&sha);
            reply[6..12].copy_from_slice(&self.mac_m);
            reply[12..14].copy_from_slice(&ETHERTYPE_ARP.to_be_bytes());
            reply[14..16].copy_from_slice(&1u16.to_be_bytes());
            reply[16..18].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
            reply[18] = 6;
            reply[19] = 4;
            reply[20..22].copy_from_slice(&2u16.to_be_bytes());
            reply[22..28].copy_from_slice(&self.mac_m);
            reply[28..32].copy_from_slice(&self.cur_ip);
            reply[32..38].copy_from_slice(&sha);
            reply[38..42].copy_from_slice(&spa);
            tx_buf[..60].copy_from_slice(&reply);
            let out_port = Self::route_tx_port(role, Some(rx_port));
            let _ = send_padded(fpga, out_port, tx_buf, 60);
        }
    }

    fn handle_ipv4<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        rx_port: Port,
        frame: &[u8],
        role: EffectivePortRole,
        fpga: &mut F,
        tx_buf: &mut [u8; MAX_FRAME],
    ) -> NetRxEvent {
        if frame.len() < 34 || (frame[14] >> 4) != 4 {
            return NetRxEvent::Handled;
        }
        let ihl = usize::from(frame[14] & 0x0F) * 4;
        let ip_len = usize::from(u16::from_be_bytes([frame[16], frame[17]]));
        if ihl < 20 || ip_len < ihl || 14 + ip_len > frame.len() {
            return NetRxEvent::Handled;
        }
        let proto = frame[23];
        let mut src_mac = [0u8; 6];
        src_mac.copy_from_slice(&frame[6..12]);
        let mut src_ip = [0u8; 4];
        src_ip.copy_from_slice(&frame[26..30]);
        let mut dst_ip = [0u8; 4];
        dst_ip.copy_from_slice(&frame[30..34]);

        if src_ip != [0; 4] && src_ip[0] < 224 {
            self.record_arp(src_ip, src_mac, rx_port, now_ms);
        }

        let l4_off = 14 + ihl;
        let l4_len = ip_len - ihl;

        match proto {
            1 => {
                if self.cur_ip != [0; 4] && dst_ip == self.cur_ip && l4_len >= 8 && frame[l4_off] == 8 {
                    let total = (14 + 20 + l4_len).min(MAX_FRAME);
                    tx_buf[..total].fill(0);
                    tx_buf[0..6].copy_from_slice(&src_mac);
                    tx_buf[6..12].copy_from_slice(&self.mac_m);
                    tx_buf[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
                    tx_buf[14] = 0x45;
                    tx_buf[16..18].copy_from_slice(&((20 + l4_len) as u16).to_be_bytes());
                    tx_buf[22] = 64;
                    tx_buf[23] = 1;
                    tx_buf[26..30].copy_from_slice(&self.cur_ip);
                    tx_buf[30..34].copy_from_slice(&src_ip);
                    let csum = ipv4_header_checksum(&tx_buf[14..34]);
                    tx_buf[24..26].copy_from_slice(&csum.to_be_bytes());
                    let copy_n = total - 34;
                    tx_buf[34..34 + copy_n].copy_from_slice(&frame[l4_off..l4_off + copy_n]);
                    tx_buf[34] = 0; // Echo Reply
                    tx_buf[36] = 0;
                    tx_buf[37] = 0;
                    let icsum = internet_checksum(&tx_buf[34..34 + copy_n]);
                    tx_buf[36..38].copy_from_slice(&icsum.to_be_bytes());
                    let out_port = Self::route_tx_port(role, Some(rx_port));
                    let _ = send_padded(fpga, out_port, tx_buf, total);
                }
                NetRxEvent::Handled
            }
            2 => {
                if l4_len >= 8 && frame[l4_off] == 0x11 {
                    let mut grp = [0u8; 4];
                    grp.copy_from_slice(&frame[l4_off + 4..l4_off + 8]);
                    if grp == [0, 0, 0, 0] {
                        self.schedule_all_igmp_reports();
                    } else {
                        self.schedule_igmp_report_for(grp);
                    }
                }
                NetRxEvent::Handled
            }
            17 => {
                if l4_len < 8 {
                    return NetRxEvent::Handled;
                }
                let dst_port = u16::from_be_bytes([frame[l4_off + 2], frame[l4_off + 3]]);
                let udp_len = usize::from(u16::from_be_bytes([frame[l4_off + 4], frame[l4_off + 5]]));
                if udp_len < 8 || udp_len > l4_len {
                    return NetRxEvent::Handled;
                }
                let payload_off = l4_off + 8;
                let payload_len = udp_len - 8;
                if dst_port == 68 {
                    let mut dst_mac = [0u8; 6];
                    dst_mac.copy_from_slice(&frame[0..6]);
                    self.handle_dhcp_reply(
                        now_ms,
                        rx_port,
                        dst_mac,
                        src_mac,
                        src_ip,
                        role,
                        &frame[payload_off..payload_off + payload_len],
                    );
                    NetRxEvent::Handled
                } else if dst_port == PTP_EVENT_PORT || dst_port == PTP_GENERAL_PORT {
                    NetRxEvent::PtpUdp {
                        payload_off,
                        payload_len,
                    }
                } else {
                    NetRxEvent::Handled
                }
            }
            6 => {
                if self.cur_ip != [0; 4]
                    && dst_ip == self.cur_ip
                    && frame[0..6] == self.mac_m
                    && l4_len >= 20
                {
                    let dst_port = u16::from_be_bytes([frame[l4_off + 2], frame[l4_off + 3]]);
                    if dst_port == 80 {
                        return NetRxEvent::HttpTcp {
                            src_mac,
                            src_ip,
                            tcp_off: l4_off,
                            tcp_len: l4_len,
                            rx_port,
                        };
                    }
                }
                NetRxEvent::Handled
            }
            _ => NetRxEvent::Handled,
        }
    }

    fn renew_target(&self, role: EffectivePortRole, default_port: Port) -> ([u8; 6], [u8; 4], Port) {
        if self.dhcp_server != [0; 4] {
            if let Some((mac, p)) = self.lookup_arp(self.dhcp_server) {
                return (mac, self.dhcp_server, Self::route_tx_port(role, Some(p)));
            }
            if self.dhcp_server_mac != [0; 6] {
                return (self.dhcp_server_mac, self.dhcp_server, default_port);
            }
            return ([0xFF; 6], self.dhcp_server, default_port);
        }
        ([0xFF; 6], [255, 255, 255, 255], default_port)
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_dhcp_reply(
        &mut self,
        now_ms: u32,
        rx_port: Port,
        dst_mac: [u8; 6],
        src_mac: [u8; 6],
        ip_src: [u8; 4],
        role: EffectivePortRole,
        bootp: &[u8],
    ) {
        if self.cfg.mode != IpMode::DhcpAutoIp || bootp.len() < 244 || bootp[0] != 2 {
            return;
        }
        if rx_port != role.primary_eth() && !role.is_dual_lag() {
            return;
        }
        if dst_mac != self.mac_m && dst_mac != [0xFF; 6] {
            return;
        }
        if bootp[236..240] != [99, 130, 83, 99] || bootp[28..34] != self.mac_m {
            return;
        }
        let xid = u32::from_be_bytes([bootp[4], bootp[5], bootp[6], bootp[7]]);
        if xid != self.dhcp_xid {
            return;
        }
        let mut yiaddr = [0u8; 4];
        yiaddr.copy_from_slice(&bootp[16..20]);
        let mut msg_type = 0u8;
        let mut server_ip = [0u8; 4];
        let mut mask = [255, 255, 255, 0];
        let mut gw = [0u8; 4];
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
                (1, 4) => mask.copy_from_slice(val),
                (3, l) if l >= 4 => gw.copy_from_slice(&val[..4]),
                (51, 4) => lease_s = u32::from_be_bytes([val[0], val[1], val[2], val[3]]),
                _ => {}
            }
            pos += 2 + olen;
        }
        if server_ip == [0; 4] && ip_src != [0; 4] {
            server_ip = ip_src;
        }

        match (self.dhcp, msg_type) {
            (DhcpState::Discovering { .. } | DhcpState::AutoIpBound { .. }, 2) if yiaddr != [0; 4] => {
                let keep_autoip = matches!(self.dhcp, DhcpState::AutoIpBound { .. })
                    && self.source == IpSource::AutoIp
                    && self.cur_ip != [0; 4];
                self.dhcp_offered = yiaddr;
                self.dhcp_server = server_ip;
                self.dhcp_server_mac = src_mac;
                self.dhcp_mask = mask;
                self.dhcp_gw = gw;
                self.lease_s = lease_s.clamp(60, 2_000_000);
                self.dhcp = DhcpState::Selecting {
                    started_ms: now_ms.wrapping_sub(DHCP_RETRY_MS),
                    retries: 0,
                    keep_autoip,
                };
            }
            (
                DhcpState::Selecting { .. } | DhcpState::Renewing { .. } | DhcpState::Rebinding { .. },
                5,
            ) if yiaddr != [0; 4] => {
                if server_ip != [0; 4] {
                    self.dhcp_server = server_ip;
                }
                if src_mac != [0; 6] {
                    self.dhcp_server_mac = src_mac;
                }
                self.lease_start_ms = now_ms;
                self.lease_s = lease_s.clamp(60, 2_000_000);
                self.set_bound_ip(yiaddr, mask, gw, IpSource::Dhcp);
                self.dhcp = DhcpState::Bound;
            }
            (DhcpState::Selecting { keep_autoip: true, .. }, 6) => {
                self.abandon_offer_keep_autoip(now_ms);
            }
            (
                DhcpState::Selecting { keep_autoip: false, .. }
                | DhcpState::Renewing { .. }
                | DhcpState::Rebinding { .. },
                6,
            ) => {
                self.restart_discover(now_ms);
            }
            _ => {}
        }
    }
}

impl Default for NetStack {
    fn default() -> Self {
        Self::new()
    }
}

pub fn internet_checksum(data: &[u8]) -> u16 {
    let mut sum = 0u32;
    let mut i = 0;
    while i + 1 < data.len() {
        sum += u32::from(u16::from_be_bytes([data[i], data[i + 1]]));
        i += 2;
    }
    if i < data.len() {
        sum += u32::from(data[i]) << 8;
    }
    while (sum >> 16) != 0 {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

pub fn mcast_mac_for_ipv4(ip: [u8; 4]) -> [u8; 6] {
    [0x01, 0x00, 0x5E, ip[1] & 0x7F, ip[2], ip[3]]
}

/// Zero-pad any outgoing Ethernet frame shorter than 60 bytes before submission.
pub fn send_padded<F: FpgaPort>(
    fpga: &mut F,
    port: Port,
    buf: &mut [u8; MAX_FRAME],
    len: usize,
) -> TxSubmit {
    if len == 0 || len > 1518 {
        return TxSubmit::Aborted;
    }
    let tx_len = if len < 60 {
        buf[len..60].fill(0);
        60
    } else {
        len
    };
    fpga.tx_send_ts(&buf[..tx_len], port, false)
}

fn encode_arp_announce(src_mac: [u8; 6], ip: [u8; 4], out: &mut [u8]) -> usize {
    out[..60].fill(0);
    out[0..6].fill(0xFF);
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_ARP.to_be_bytes());
    out[14..16].copy_from_slice(&1u16.to_be_bytes());
    out[16..18].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    out[18] = 6;
    out[19] = 4;
    out[20..22].copy_from_slice(&1u16.to_be_bytes());
    out[22..28].copy_from_slice(&src_mac);
    out[28..32].copy_from_slice(&ip);
    out[38..42].copy_from_slice(&ip);
    60
}

pub fn encode_dhcp_request(
    src_mac: [u8; 6],
    xid: u32,
    req_ip: [u8; 4],
    server_ip: [u8; 4],
    out: &mut [u8],
) -> usize {
    const BOOTP_LEN: usize = 240 + 24 + DHCP_OPT12_LEN;
    const UDP_LEN: usize = 8 + BOOTP_LEN;
    const IP_LEN: usize = 20 + UDP_LEN;
    const TOTAL: usize = 14 + IP_LEN;
    if out.len() < TOTAL {
        return 0;
    }

    out[..TOTAL].fill(0);
    out[0..6].fill(0xFF);
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    out[14] = 0x45;
    out[16..18].copy_from_slice(&(IP_LEN as u16).to_be_bytes());
    out[22] = 64;
    out[23] = 17;
    out[30..34].fill(0xFF);
    let csum = ipv4_header_checksum(&out[14..34]);
    out[24..26].copy_from_slice(&csum.to_be_bytes());
    out[34..36].copy_from_slice(&68u16.to_be_bytes());
    out[36..38].copy_from_slice(&67u16.to_be_bytes());
    out[38..40].copy_from_slice(&(UDP_LEN as u16).to_be_bytes());

    let b = &mut out[42..TOTAL];
    b[0] = 1;
    b[1] = 1;
    b[2] = 6;
    b[4..8].copy_from_slice(&xid.to_be_bytes());
    b[28..34].copy_from_slice(&src_mac);
    b[236..240].copy_from_slice(&[99, 130, 83, 99]);
    let mut p = 240;
    b[p..p + 3].copy_from_slice(&[53, 1, 3]); // DHCPREQUEST
    p += 3;
    b[p..p + 2].copy_from_slice(&[50, 4]);
    b[p + 2..p + 6].copy_from_slice(&req_ip);
    p += 6;
    if server_ip != [0; 4] {
        b[p..p + 2].copy_from_slice(&[54, 4]);
        b[p + 2..p + 6].copy_from_slice(&server_ip);
        p += 6;
    }
    p = write_dhcp_hostname_opt(b, p, src_mac);
    b[p] = 255;
    TOTAL
}

/// Build an RFC 2131 DHCPREQUEST for Renewing (unicast) or Rebinding (broadcast):
/// sets `ciaddr = src_ip` and omits Options 50 (Requested IP) and 54 (Server Identifier).
pub fn encode_dhcp_renew_request(
    src_mac: [u8; 6],
    dst_mac: [u8; 6],
    src_ip: [u8; 4],
    dst_ip: [u8; 4],
    xid: u32,
    out: &mut [u8],
) -> usize {
    const BOOTP_LEN: usize = 240 + 8 + DHCP_OPT12_LEN;
    const UDP_LEN: usize = 8 + BOOTP_LEN;
    const IP_LEN: usize = 20 + UDP_LEN;
    const TOTAL: usize = 14 + IP_LEN;
    if out.len() < TOTAL {
        return 0;
    }

    out[..TOTAL].fill(0);
    out[0..6].copy_from_slice(&dst_mac);
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    out[14] = 0x45;
    out[16..18].copy_from_slice(&(IP_LEN as u16).to_be_bytes());
    out[22] = 64;
    out[23] = 17;
    out[26..30].copy_from_slice(&src_ip);
    out[30..34].copy_from_slice(&dst_ip);
    let csum = ipv4_header_checksum(&out[14..34]);
    out[24..26].copy_from_slice(&csum.to_be_bytes());
    out[34..36].copy_from_slice(&68u16.to_be_bytes());
    out[36..38].copy_from_slice(&67u16.to_be_bytes());
    out[38..40].copy_from_slice(&(UDP_LEN as u16).to_be_bytes());

    let b = &mut out[42..TOTAL];
    b[0] = 1;
    b[1] = 1;
    b[2] = 6;
    b[4..8].copy_from_slice(&xid.to_be_bytes());
    b[12..16].copy_from_slice(&src_ip); // ciaddr = current bound IP
    b[28..34].copy_from_slice(&src_mac);
    b[236..240].copy_from_slice(&[99, 130, 83, 99]);
    b[240..243].copy_from_slice(&[53, 1, 3]); // DHCPREQUEST
    let p = write_dhcp_hostname_opt(b, 243, src_mac);
    b[p] = 255;
    TOTAL
}

pub fn encode_igmp_v2(
    src_mac: [u8; 6],
    src_ip: [u8; 4],
    igmp_type: u8,
    dst_ip: [u8; 4],
    group_ip: [u8; 4],
    out: &mut [u8],
) -> usize {
    // IPv4 header with 4-byte Router Alert option (IHL=6 -> 24 B) + 8 B IGMPv2 = 32 B IP packet.
    const IP_HDR_LEN: usize = 24;
    const IP_LEN: usize = IP_HDR_LEN + 8;
    const TOTAL: usize = 60;
    out[..TOTAL].fill(0);
    out[0..6].copy_from_slice(&mcast_mac_for_ipv4(dst_ip));
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    out[14] = 0x46; // IPv4, IHL = 6 (24 bytes)
    out[16..18].copy_from_slice(&(IP_LEN as u16).to_be_bytes());
    out[22] = 1; // TTL 1
    out[23] = 2; // IGMP
    out[26..30].copy_from_slice(&src_ip);
    out[30..34].copy_from_slice(&dst_ip);
    out[34..38].copy_from_slice(&[0x94, 0x04, 0x00, 0x00]); // RFC 2113 Router Alert option
    let csum = ipv4_header_checksum(&out[14..14 + IP_HDR_LEN]);
    out[24..26].copy_from_slice(&csum.to_be_bytes());

    let igmp_off = 14 + IP_HDR_LEN; // 38
    out[igmp_off] = igmp_type;
    out[igmp_off + 4..igmp_off + 8].copy_from_slice(&group_ip);
    let icsum = internet_checksum(&out[igmp_off..igmp_off + 8]);
    out[igmp_off + 2..igmp_off + 4].copy_from_slice(&icsum.to_be_bytes());
    TOTAL
}

struct BufWriter<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> BufWriter<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn push_bytes(&mut self, s: &[u8]) {
        let n = s.len().min(self.buf.len().saturating_sub(self.pos));
        self.buf[self.pos..self.pos + n].copy_from_slice(&s[..n]);
        self.pos += n;
    }

    fn push_str(&mut self, s: &str) {
        self.push_bytes(s.as_bytes());
    }

    fn push_u32(&mut self, mut v: u32) {
        let mut tmp = [0u8; 10];
        let mut n = 0;
        loop {
            tmp[n] = b'0' + (v % 10) as u8;
            n += 1;
            v /= 10;
            if v == 0 {
                break;
            }
        }
        while n > 0 {
            n -= 1;
            self.push_bytes(&[tmp[n]]);
        }
    }

    fn push_ip(&mut self, ip: [u8; 4]) {
        for (i, &b) in ip.iter().enumerate() {
            if i > 0 {
                self.push_bytes(b".");
            }
            self.push_u32(u32::from(b));
        }
    }

    fn push_hex_byte(&mut self, b: u8) {
        const HEX: &[u8; 16] = b"0123456789ABCDEF";
        self.push_bytes(&[HEX[(b >> 4) as usize], HEX[(b & 0xF) as usize]]);
    }
}

pub fn encode_sap_sdp(
    src_mac: [u8; 6],
    src_ip: [u8; 4],
    tx_cfg: &Aes67TxConfig,
    stream_idx: u8,
    gm_clock_id: [u8; 8],
    deletion: bool,
    out: &mut [u8; MAX_FRAME],
) -> usize {
    let mut mcast = tx_cfg.base_mcast;
    mcast[3] = mcast[3].wrapping_add(stream_idx);

    let payload_start = 14 + 20 + 8;
    let sap_hdr_len = 8;
    out[payload_start] = if deletion { 0x24 } else { 0x20 }; // SAPv1 IPv4 announce/delete
    out[payload_start + 1] = 0;
    let hash = u16::from_be_bytes([src_mac[4], src_mac[5]]).wrapping_add(u16::from(stream_idx));
    out[payload_start + 2..payload_start + 4].copy_from_slice(&hash.to_be_bytes());
    out[payload_start + 4..payload_start + 8].copy_from_slice(&src_ip);

    let mut w = BufWriter::new(&mut out[payload_start + sap_hdr_len..]);
    w.push_bytes(b"application/sdp\0");
    w.push_str("v=0\r\no=- ");
    w.push_u32(1000 + u32::from(stream_idx));
    w.push_str(" 1 IN IP4 ");
    w.push_ip(src_ip);
    w.push_str("\r\ns=S32flex-Ch");
    w.push_u32(u32::from(stream_idx) * 8 + 1);
    w.push_str("-");
    w.push_u32(u32::from(stream_idx) * 8 + 8);
    w.push_str("\r\nc=IN IP4 ");
    w.push_ip(mcast);
    w.push_str("/32\r\nt=0 0\r\nm=audio ");
    w.push_u32(u32::from(tx_cfg.udp_port));
    w.push_str(" RTP/AVP ");
    w.push_u32(u32::from(tx_cfg.pt));
    w.push_str("\r\na=rtpmap:");
    w.push_u32(u32::from(tx_cfg.pt));
    w.push_str(" L24/48000/8\r\na=ptime:1\r\na=ts-refclk:ptp=IEEE1588-2008:");
    for (i, &b) in gm_clock_id.iter().enumerate() {
        if i > 0 {
            w.push_str("-");
        }
        w.push_hex_byte(b);
    }
    w.push_str(":0\r\na=mediaclk:direct=0\r\n");

    let sap_len = sap_hdr_len + w.pos;
    let udp_len = 8 + sap_len;
    let ip_len = 20 + udp_len;
    let total = 14 + ip_len;

    out[0..6].copy_from_slice(&mcast_mac_for_ipv4(SAP_MCAST_IP));
    out[6..12].copy_from_slice(&src_mac);
    out[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    out[14..34].fill(0);
    out[14] = 0x45;
    out[16..18].copy_from_slice(&(ip_len as u16).to_be_bytes());
    out[22] = 32;
    out[23] = 17;
    out[26..30].copy_from_slice(&src_ip);
    out[30..34].copy_from_slice(&SAP_MCAST_IP);
    let csum = ipv4_header_checksum(&out[14..34]);
    out[24..26].copy_from_slice(&csum.to_be_bytes());

    out[34..36].copy_from_slice(&SAP_PORT.to_be_bytes());
    out[36..38].copy_from_slice(&SAP_PORT.to_be_bytes());
    out[38..40].copy_from_slice(&(udp_len as u16).to_be_bytes());
    out[40..42].fill(0);
    total
}
