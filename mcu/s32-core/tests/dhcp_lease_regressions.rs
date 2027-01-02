//! Standalone offline regression and `S32App` integration tests for DHCP/AutoIP lease
//! preservation, conflict detection, cross-port LAG offers, `MAC_S` isolation, and
//! `SmartPort`/`NetStack` XID coordination.
//! No hardware, network, serial, USB, or ASIO access is performed.

use s32_core::app::{Board, MuteState, S32App};
use s32_core::config::{DeviceConfig, IpConfig, PortPolicy};
use s32_core::fpga::{
    BeaconCfg, FpgaPort, HwRxStream, HwTxStream, LinkStatus, Port, PortMode, RxMeta, TxDesc,
    TxSubmit, MAX_FRAME, METER_SLOTS,
};
use s32_core::identity::DsproS32;
use s32_core::net::{IpSource, NetStack};
use s32_core::preamp;
use s32_core::regs::{
    BCAST_BRIDGE_IDLE, BCAST_ETH_SEEN_A, BCAST_ETH_SEEN_B, REG_CAP_TRI_V1, SMART_PLL_LOCKED,
};
use s32_core::smart_port::{
    encode_arp_probe, ipv4_header_checksum, slave_mac, DhcpOfferInfo, EffectivePortRole,
    ETHERTYPE_ARP, ETHERTYPE_IPV4,
};
use soundflex_protocol::eth::Mac;

const MAC_M: Mac = Mac([0x02, 0x53, 0x11, 0x22, 0x33, 0x44]);
const SRV1_MAC: [u8; 6] = [0xAA, 0x11, 0x22, 0x33, 0x44, 0x01];
const SRV2_MAC: [u8; 6] = [0xAA, 0x11, 0x22, 0x33, 0x44, 0x02];
const OTHER_MAC: [u8; 6] = [0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01];
const SRV1_IP: [u8; 4] = [10, 1, 2, 1];
const SRV2_IP: [u8; 4] = [10, 1, 2, 2];
const RELAY_IP: [u8; 4] = [10, 1, 2, 254];
const ASSIGNED_IP: [u8; 4] = [10, 1, 2, 3];
const ASSIGNED_IP_2: [u8; 4] = [10, 1, 2, 4];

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

struct MockTriFpga {
    tick: u64,
    st: u32,
    links: LinkStatus,
    smart_stat: u32,
    smart_bcast: u32,
    ctrl_drops: u32,
    aes67_src_ip: [u8; 4],
    rx_queue: Vec<(RxMeta, Vec<u8>)>,
    tx_sent: Vec<(Port, Vec<u8>)>,
    tx_submit_result: TxSubmit,
    tx_attempts: usize,
}

impl MockTriFpga {
    fn new(links: LinkStatus) -> Self {
        let mut smart_bcast = BCAST_BRIDGE_IDLE;
        if links.a_up {
            smart_bcast |= BCAST_ETH_SEEN_A;
        }
        if links.b_up {
            smart_bcast |= BCAST_ETH_SEEN_B;
        }
        Self {
            tick: 49_152_000,
            st: 1_000,
            links,
            smart_stat: SMART_PLL_LOCKED,
            smart_bcast,
            ctrl_drops: 0,
            aes67_src_ip: [0; 4],
            rx_queue: Vec::new(),
            tx_sent: Vec::new(),
            tx_submit_result: TxSubmit::Sent,
            tx_attempts: 0,
        }
    }

    fn push_rx(&mut self, port: Port, frame: Vec<u8>) {
        self.rx_queue
            .push((RxMeta { len: frame.len(), port, ts_tick: self.tick }, frame));
    }
}

impl FpgaPort for MockTriFpga {
    fn cap_id(&mut self) -> u32 {
        REG_CAP_TRI_V1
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
        let (meta, data) = self.rx_queue.remove(0);
        let n = data.len().min(buf.len());
        buf[..n].copy_from_slice(&data[..n]);
        Some(RxMeta { len: n, ..meta })
    }
    fn tx_send(&mut self, frame: &[u8], desc: TxDesc) -> bool {
        self.tx_sent.push((desc.port, frame.to_vec()));
        true
    }
    fn tx_send_ts(&mut self, frame: &[u8], port: Port, _tx_ts_arm: bool) -> TxSubmit {
        self.tx_attempts += 1;
        if self.tx_submit_result == TxSubmit::Sent {
            self.tx_sent.push((port, frame.to_vec()));
        }
        self.tx_submit_result
    }
    fn ctrl_drop_count(&mut self) -> u32 {
        self.ctrl_drops
    }
    fn set_beacon(&mut self, _cfg: BeaconCfg) {}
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
    fn poll_link_step(&mut self) -> LinkStatus {
        self.links
    }
    fn set_port_mode(&mut self, _mode: PortMode) {}
    fn set_mac(&mut self, _mac: [u8; 6]) {}
    fn set_shadow_token(&mut self, _token: u32) {}
    fn write_tx_stream(&mut self, _idx: usize, _s: &HwTxStream) {}
    fn write_rx_stream(&mut self, _idx: usize, _s: &HwRxStream) {}
    fn arm_stream_swap(&mut self, _at_st: Option<u32>) {}
    fn commit_gain(&mut self, _ch: usize, _target_q420: u32, _delta_q420: u32) {}
    fn read_smart_stat(&mut self) -> u32 {
        self.smart_stat
    }
    fn read_smart_bcast(&mut self) -> u32 {
        self.smart_bcast
    }
    fn write_aes67_src_ip(&mut self, ip: [u8; 4]) {
        self.aes67_src_ip = ip;
    }
}

struct ParsedDhcp {
    msg_type: u8,
    xid: u32,
    ciaddr: [u8; 4],
    chaddr: [u8; 6],
    has_opt12: bool,
    opt50: Option<[u8; 4]>,
    opt54: Option<[u8; 4]>,
}

fn parse_dhcp_client_frame(frame: &[u8]) -> Option<ParsedDhcp> {
    if frame.len() < 42 + 244
        || frame[12..14] != ETHERTYPE_IPV4.to_be_bytes()
        || frame[23] != 17
        || u16::from_be_bytes([frame[34], frame[35]]) != 68
        || u16::from_be_bytes([frame[36], frame[37]]) != 67
    {
        return None;
    }
    let b = &frame[42..];
    if b[0] != 1 || b[236..240] != [99, 130, 83, 99] {
        return None;
    }
    let xid = u32::from_be_bytes([b[4], b[5], b[6], b[7]]);
    let mut ciaddr = [0u8; 4];
    ciaddr.copy_from_slice(&b[12..16]);
    let mut chaddr = [0u8; 6];
    chaddr.copy_from_slice(&b[28..34]);
    let mut msg_type = 0u8;
    let mut has_opt12 = false;
    let mut opt50 = None;
    let mut opt54 = None;
    let mut p = 240usize;
    while p < b.len() {
        let opt = b[p];
        if opt == 255 {
            break;
        }
        if opt == 0 {
            p += 1;
            continue;
        }
        if p + 1 >= b.len() {
            break;
        }
        let olen = usize::from(b[p + 1]);
        if p + 2 + olen > b.len() {
            break;
        }
        let val = &b[p + 2..p + 2 + olen];
        match (opt, olen) {
            (53, 1) => msg_type = val[0],
            (12, _) => has_opt12 = true,
            (50, 4) => opt50 = Some([val[0], val[1], val[2], val[3]]),
            (54, 4) => opt54 = Some([val[0], val[1], val[2], val[3]]),
            _ => {}
        }
        p += 2 + olen;
    }
    Some(ParsedDhcp {
        msg_type,
        xid,
        ciaddr,
        chaddr,
        has_opt12,
        opt50,
        opt54,
    })
}

#[allow(clippy::too_many_arguments)]
fn build_dhcp_reply(
    dst_mac: [u8; 6],
    srv_mac: [u8; 6],
    ip_src: [u8; 4],
    opt54_srv: [u8; 4],
    yiaddr: [u8; 4],
    chaddr: [u8; 6],
    xid: u32,
    msg_type: u8,
    lease_s: u32,
) -> Vec<u8> {
    let mut f = vec![0u8; 320];
    f[0..6].copy_from_slice(&dst_mac);
    f[6..12].copy_from_slice(&srv_mac);
    f[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    let ip_len = (f.len() - 14) as u16;
    f[14] = 0x45;
    f[16..18].copy_from_slice(&ip_len.to_be_bytes());
    f[22] = 64;
    f[23] = 17;
    f[26..30].copy_from_slice(&ip_src);
    f[30..34].copy_from_slice(if dst_mac == [0xFF; 6] {
        &[255, 255, 255, 255]
    } else {
        &yiaddr
    });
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
    let mut p = 240;
    b[p..p + 3].copy_from_slice(&[53, 1, msg_type]);
    p += 3;
    b[p..p + 2].copy_from_slice(&[54, 4]);
    b[p + 2..p + 6].copy_from_slice(&opt54_srv);
    p += 6;
    b[p..p + 6].copy_from_slice(&[1, 4, 255, 255, 255, 0]);
    p += 6;
    b[p..p + 2].copy_from_slice(&[3, 4]);
    b[p + 2..p + 6].copy_from_slice(&opt54_srv);
    p += 6;
    b[p..p + 2].copy_from_slice(&[51, 4]);
    b[p + 2..p + 6].copy_from_slice(&lease_s.to_be_bytes());
    p += 6;
    b[p] = 255;
    f
}

fn build_arp(oper: u16, sha: [u8; 6], spa: [u8; 4], tha: [u8; 6], tpa: [u8; 4]) -> Vec<u8> {
    let mut f = vec![0u8; 60];
    f[0..6].fill(0xFF);
    f[6..12].copy_from_slice(&sha);
    f[12..14].copy_from_slice(&ETHERTYPE_ARP.to_be_bytes());
    f[14..16].copy_from_slice(&1u16.to_be_bytes());
    f[16..18].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    f[18] = 6;
    f[19] = 4;
    f[20..22].copy_from_slice(&oper.to_be_bytes());
    f[22..28].copy_from_slice(&sha);
    f[28..32].copy_from_slice(&spa);
    f[32..38].copy_from_slice(&tha);
    f[38..42].copy_from_slice(&tpa);
    f
}

fn reach_autoip_bound(
    fpga: &mut MockTriFpga,
    tx_buf: &mut [u8; MAX_FRAME],
) -> (NetStack, [u8; 4]) {
    let mut net = NetStack::new();
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    net.init(MAC_M.0, IpConfig::DEFAULT, 0);
    for t in [0u32, 1_500, 3_000, 4_500, 4_900, 5_300, 5_700, 6_100] {
        net.poll(t, role, &tx_cfg, [0; 8], fpga, tx_buf);
    }
    assert_eq!(net.source(), IpSource::AutoIp);
    let autoip = net.ip();
    assert_eq!(&autoip[..2], &[169, 254]);
    assert!(net.take_ip_changed());
    fpga.tx_sent.clear();
    (net, autoip)
}

fn app_tick(app: &mut S32App, fpga: &mut MockTriFpga, board: &mut MockBoard, ms: u32) {
    board.ms = ms;
    fpga.tick = fpga.tick.wrapping_add(480 * 1024);
    fpga.st = fpga.st.wrapping_add(480);
    app.poll(fpga, board);
}

#[test]
fn autoip_bound_offer_no_ack_preserves_ip_and_retries() {
    let mut fpga = MockTriFpga::new(LinkStatus { a_up: true, b_up: false });
    let mut tx_buf = [0u8; MAX_FRAME];
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    let (mut net, autoip) = reach_autoip_bound(&mut fpga, &mut tx_buf);

    // Zero-yiaddr Offer must be ignored while AutoIpBound.
    net.on_smart_port_dhcp_offer(
        6_500,
        DhcpOfferInfo {
            yiaddr: [0; 4],
            server_ip: SRV1_IP,
            mask: [255, 255, 255, 0],
            gw: SRV1_IP,
            lease_s: 3600,
            xid: 0x1111_2222,
        },
    );
    net.poll(6_500, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    assert!(fpga.tx_sent.is_empty());
    assert_eq!(net.ip(), autoip);

    // Valid Offer enters Selecting with keep_autoip, retries 3 times, then restores AutoIpBound.
    let offer_xid = 0x1234_5678;
    net.on_smart_port_dhcp_offer(
        7_000,
        DhcpOfferInfo {
            yiaddr: ASSIGNED_IP,
            server_ip: SRV1_IP,
            mask: [255, 255, 255, 0],
            gw: SRV1_IP,
            lease_s: 3600,
            xid: offer_xid,
        },
    );
    let mut req_count = 0usize;
    for t in [7_000u32, 8_500, 10_000, 11_500] {
        fpga.tx_sent.clear();
        net.poll(t, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
        assert_eq!(net.ip(), autoip);
        assert_eq!(net.source(), IpSource::AutoIp);
        assert!(!net.take_ip_changed());
        for (_, frame) in &fpga.tx_sent {
            if let Some(d) = parse_dhcp_client_frame(frame) {
                assert_eq!(d.msg_type, 3);
                assert_eq!(d.xid, offer_xid);
                assert_eq!(d.ciaddr, [0; 4]);
                assert_eq!(d.opt50, Some(ASSIGNED_IP));
                assert_eq!(d.opt54, Some(SRV1_IP));
                assert!(d.has_opt12);
                assert_eq!(&frame[0..6], &[0xFF; 6]);
                req_count += 1;
            }
        }
    }
    assert_eq!(req_count, 3, "expected exactly 3 Selecting DHCPREQUEST attempts");

    // A stale ACK for the abandoned XID must not overwrite the preserved AutoIP.
    let stale_ack = build_dhcp_reply(
        MAC_M.0,
        SRV1_MAC,
        SRV1_IP,
        SRV1_IP,
        ASSIGNED_IP,
        MAC_M.0,
        offer_xid,
        5,
        60,
    );
    net.on_rx_frame(12_000, Port::A, &stale_ack, role, &mut fpga, &mut tx_buf);
    assert_eq!(net.ip(), autoip);
    assert_eq!(net.source(), IpSource::AutoIp);
    assert!(!net.take_ip_changed());
}

#[test]
fn autoip_bound_offer_nak_preserves_ip_then_new_offer_ack_binds_dhcp() {
    let mut fpga = MockTriFpga::new(LinkStatus { a_up: true, b_up: false });
    let mut tx_buf = [0u8; MAX_FRAME];
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    let (mut net, autoip) = reach_autoip_bound(&mut fpga, &mut tx_buf);

    let xid1 = 0x2222_3333;
    net.on_smart_port_dhcp_offer(
        7_000,
        DhcpOfferInfo {
            yiaddr: ASSIGNED_IP,
            server_ip: SRV1_IP,
            mask: [255, 255, 255, 0],
            gw: SRV1_IP,
            lease_s: 60,
            xid: xid1,
        },
    );
    net.poll(7_000, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let nak = build_dhcp_reply(
        [0xFF; 6],
        SRV1_MAC,
        SRV1_IP,
        SRV1_IP,
        [0; 4],
        MAC_M.0,
        xid1,
        6,
        0,
    );
    net.on_rx_frame(7_050, Port::A, &nak, role, &mut fpga, &mut tx_buf);
    assert_eq!(net.ip(), autoip);
    assert_eq!(net.source(), IpSource::AutoIp);
    assert!(!net.take_ip_changed());

    // Stale ACK for the NAK'd transaction is ignored.
    let stale_ack = build_dhcp_reply(
        MAC_M.0,
        SRV1_MAC,
        SRV1_IP,
        SRV1_IP,
        ASSIGNED_IP,
        MAC_M.0,
        xid1,
        5,
        60,
    );
    net.on_rx_frame(7_100, Port::A, &stale_ack, role, &mut fpga, &mut tx_buf);
    assert_eq!(net.ip(), autoip);
    assert_eq!(net.source(), IpSource::AutoIp);

    // Retry with a new Offer and final relayed ACK (backfills dhcp_server_mac for T1 renew).
    let xid2 = 0x3333_4444;
    net.on_smart_port_dhcp_offer(
        8_000,
        DhcpOfferInfo {
            yiaddr: ASSIGNED_IP_2,
            server_ip: SRV2_IP,
            mask: [255, 255, 255, 0],
            gw: SRV2_IP,
            lease_s: 60,
            xid: xid2,
        },
    );
    fpga.tx_sent.clear();
    net.poll(8_000, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let req2 = fpga
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f))
        .expect("expected DHCPREQUEST for second Offer");
    assert_eq!((req2.msg_type, req2.xid, req2.opt50), (3, xid2, Some(ASSIGNED_IP_2)));

    let ack2 = build_dhcp_reply(
        MAC_M.0,
        SRV2_MAC,
        RELAY_IP,
        SRV2_IP,
        ASSIGNED_IP_2,
        MAC_M.0,
        xid2,
        5,
        60,
    );
    net.on_rx_frame(8_050, Port::A, &ack2, role, &mut fpga, &mut tx_buf);
    assert_eq!(net.ip(), ASSIGNED_IP_2);
    assert_eq!(net.source(), IpSource::Dhcp);
    assert!(net.take_ip_changed());

    fpga.tx_sent.clear();
    net.poll(38_050, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let renew = fpga
        .tx_sent
        .iter()
        .find(|(_, f)| parse_dhcp_client_frame(f).is_some())
        .expect("expected T1 unicast renew");
    assert_eq!(&renew.1[0..6], &SRV2_MAC);
    assert_eq!(&renew.1[30..34], &SRV2_IP);
}

#[test]
fn autoip_bound_and_selecting_keep_conflict_detection() {
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    let mut tx_buf = [0u8; MAX_FRAME];

    // A: AutoIpBound ignores MAC_S loopback, defends third-party probe, re-probes on claim.
    let mut fpga_a = MockTriFpga::new(LinkStatus { a_up: true, b_up: false });
    let (mut net_a, autoip_a) = reach_autoip_bound(&mut fpga_a, &mut tx_buf);
    let mut self_probe = [0u8; MAX_FRAME];
    let sp_len = encode_arp_probe(slave_mac(MAC_M.0), autoip_a, &mut self_probe);
    net_a.on_rx_frame(6_200, Port::A, &self_probe[..sp_len], role, &mut fpga_a, &mut tx_buf);
    assert_eq!(net_a.ip(), autoip_a);
    assert!(fpga_a.tx_sent.is_empty());

    let mut peer_probe = [0u8; MAX_FRAME];
    let pp_len = encode_arp_probe(OTHER_MAC, autoip_a, &mut peer_probe);
    net_a.on_rx_frame(6_250, Port::A, &peer_probe[..pp_len], role, &mut fpga_a, &mut tx_buf);
    assert_eq!(net_a.ip(), autoip_a);
    assert_eq!(fpga_a.tx_sent.len(), 1);
    assert_eq!(fpga_a.tx_sent[0].1[21], 2, "bound host defends probe with ARP Reply");

    fpga_a.tx_sent.clear();
    let claim = build_arp(2, OTHER_MAC, autoip_a, [0xFF; 6], autoip_a);
    net_a.on_rx_frame(6_300, Port::A, &claim, role, &mut fpga_a, &mut tx_buf);
    assert_eq!(net_a.ip(), [0; 4]);
    assert_eq!(net_a.source(), IpSource::Unbound);
    for t in [6_700u32, 7_100, 7_500, 7_900] {
        net_a.poll(t, role, &tx_cfg, [0; 8], &mut fpga_a, &mut tx_buf);
    }
    assert_eq!(net_a.source(), IpSource::AutoIp);
    assert_ne!(net_a.ip(), autoip_a);

    // B: Selecting(keep_autoip) drops conflicted AutoIP immediately but still binds final ACK.
    let mut fpga_b = MockTriFpga::new(LinkStatus { a_up: true, b_up: false });
    let (mut net_b, autoip_b) = reach_autoip_bound(&mut fpga_b, &mut tx_buf);
    let xid_b = 0x4444_5555;
    net_b.on_smart_port_dhcp_offer(
        7_000,
        DhcpOfferInfo {
            yiaddr: ASSIGNED_IP,
            server_ip: SRV1_IP,
            mask: [255, 255, 255, 0],
            gw: SRV1_IP,
            lease_s: 60,
            xid: xid_b,
        },
    );
    net_b.poll(7_000, role, &tx_cfg, [0; 8], &mut fpga_b, &mut tx_buf);
    fpga_b.tx_sent.clear();
    let claim_b = build_arp(1, OTHER_MAC, autoip_b, [0; 6], autoip_b);
    net_b.on_rx_frame(7_050, Port::A, &claim_b, role, &mut fpga_b, &mut tx_buf);
    assert_eq!(net_b.ip(), [0; 4]);
    assert_eq!(net_b.source(), IpSource::Unbound);
    assert!(fpga_b.tx_sent.is_empty(), "must not reply for conflicted AutoIP");
    let ack_b = build_dhcp_reply(
        MAC_M.0,
        SRV1_MAC,
        SRV1_IP,
        SRV1_IP,
        ASSIGNED_IP,
        MAC_M.0,
        xid_b,
        5,
        60,
    );
    net_b.on_rx_frame(7_100, Port::A, &ack_b, role, &mut fpga_b, &mut tx_buf);
    assert_eq!(net_b.ip(), ASSIGNED_IP);
    assert_eq!(net_b.source(), IpSource::Dhcp);

    // C: Selecting(keep_autoip) conflict followed by timeout does not restore conflicted AutoIP.
    let mut fpga_c = MockTriFpga::new(LinkStatus { a_up: true, b_up: false });
    let (mut net_c, autoip_c) = reach_autoip_bound(&mut fpga_c, &mut tx_buf);
    net_c.on_smart_port_dhcp_offer(
        7_000,
        DhcpOfferInfo {
            yiaddr: ASSIGNED_IP,
            server_ip: SRV1_IP,
            mask: [255, 255, 255, 0],
            gw: SRV1_IP,
            lease_s: 60,
            xid: 0x5555_6666,
        },
    );
    net_c.poll(7_000, role, &tx_cfg, [0; 8], &mut fpga_c, &mut tx_buf);
    let claim_c = build_arp(2, OTHER_MAC, autoip_c, [0xFF; 6], autoip_c);
    net_c.on_rx_frame(7_050, Port::A, &claim_c, role, &mut fpga_c, &mut tx_buf);
    assert_eq!(net_c.ip(), [0; 4]);
    for t in [8_500u32, 10_000, 11_500] {
        net_c.poll(t, role, &tx_cfg, [0; 8], &mut fpga_c, &mut tx_buf);
    }
    assert_eq!(net_c.ip(), [0; 4]);
    assert_eq!(net_c.source(), IpSource::Unbound);
    for t in [13_000u32, 14_500, 16_000, 17_500, 17_900, 18_300, 18_700, 19_100] {
        net_c.poll(t, role, &tx_cfg, [0; 8], &mut fpga_c, &mut tx_buf);
    }
    assert_eq!(net_c.source(), IpSource::AutoIp);
    assert_ne!(net_c.ip(), autoip_c);
}

#[test]
fn s32app_dual_link_autosafe_single_mac_m_discover_and_mac_s_isolated() {
    let mac_s = slave_mac(MAC_M.0);
    let mut app = S32App::new_const();
    let mut fpga = MockTriFpga::new(LinkStatus { a_up: true, b_up: true });
    let mut board = MockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    // Drain LACP + MAC_M Discover + MAC_S Discover across multiple real S32App polls.
    for ms in [10u32, 20, 30, 40] {
        app_tick(&mut app, &mut fpga, &mut board, ms);
    }
    let mut mac_m_discs = Vec::new();
    let mut mac_s_discs = Vec::new();
    for (port, frame) in &fpga.tx_sent {
        if let Some(d) = parse_dhcp_client_frame(frame) {
            if d.msg_type == 1 && d.chaddr == MAC_M.0 {
                mac_m_discs.push((*port, d));
            } else if d.msg_type == 1 && d.chaddr == mac_s {
                mac_s_discs.push((*port, d));
            }
        }
    }
    assert_eq!(mac_m_discs.len(), 1, "S32App must emit exactly one MAC_M Discover");
    assert_eq!(mac_s_discs.len(), 1, "S32App must emit exactly one MAC_S Discover");
    let xid_m = mac_m_discs[0].1.xid;
    let xid_s = mac_s_discs[0].1.xid;
    assert_eq!(mac_m_discs[0].0, Port::A);
    assert!(mac_m_discs[0].1.has_opt12);
    assert_eq!(mac_s_discs[0].0, Port::B);
    assert!(!mac_s_discs[0].1.has_opt12);
    assert_ne!(xid_m, xid_s);

    // MAC_S Offer and spoofed dst=MAC_S Offer must never enter NetStack.
    fpga.tx_sent.clear();
    fpga.push_rx(
        Port::B,
        build_dhcp_reply(mac_s, SRV1_MAC, SRV1_IP, SRV1_IP, [10, 1, 2, 51], mac_s, xid_s, 2, 60),
    );
    fpga.push_rx(
        Port::A,
        build_dhcp_reply(mac_s, SRV1_MAC, SRV1_IP, SRV1_IP, [10, 1, 2, 99], MAC_M.0, xid_m, 2, 60),
    );
    app_tick(&mut app, &mut fpga, &mut board, 50);
    assert_eq!(app.net.source(), IpSource::Unbound);
    assert!(fpga.tx_sent.iter().all(|(_, f)| parse_dhcp_client_frame(f).is_none()));

    // Same-server MAC_M Offer triggers anonymous MAC_S followup and keeps NetStack on xid_m.
    fpga.tx_sent.clear();
    fpga.push_rx(
        Port::A,
        build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, xid_m, 2, 60),
    );
    app_tick(&mut app, &mut fpga, &mut board, 60);
    let mut main = fpga.tx_sent.iter().filter_map(|(p, f)| {
        let d = parse_dhcp_client_frame(f)?;
        (d.chaddr == MAC_M.0).then_some((*p, d))
    });
    let req = main.next().expect("expected DHCPREQUEST for MAC_M Offer");
    assert!(main.next().is_none(), "duplicate MAC_M transaction");
    assert_eq!((req.0, req.1.msg_type, req.1.xid), (Port::A, 3, xid_m));
    let followup = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            parse_dhcp_client_frame(f)
                .filter(|d| d.msg_type == 1 && d.chaddr == mac_s)
                .map(|d| (*p, d))
        })
        .expect("expected MAC_S followup Discover on Port A");
    assert_eq!(followup.0, Port::A);
    assert!(!followup.1.has_opt12);
    assert_ne!(followup.1.xid, xid_m);
    assert_ne!(followup.1.xid, xid_s);

    fpga.push_rx(
        Port::A,
        build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, xid_m, 5, 60),
    );
    app_tick(&mut app, &mut fpga, &mut board, 70);
    assert_eq!(app.net.ip(), ASSIGNED_IP);
    assert_eq!(app.net.source(), IpSource::Dhcp);
    assert_eq!(fpga.aes67_src_ip, ASSIGNED_IP);

    // ctrl_drops retry during DhcpDual must keep reusing NetStack's Discovering XID.
    let mut app2 = S32App::new_const();
    let mut fpga2 = MockTriFpga::new(LinkStatus { a_up: true, b_up: true });
    let mut board2 = MockBoard::new();
    app2.init(DsproS32::new(MAC_M), MAC_M, &mut fpga2, &mut board2);
    for ms in [10u32, 20, 30, 40] {
        app_tick(&mut app2, &mut fpga2, &mut board2, ms);
    }
    let first_xid = fpga2
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f).filter(|d| d.msg_type == 1 && d.chaddr == MAC_M.0).map(|d| d.xid))
        .expect("expected initial MAC_M Discover");
    fpga2.tx_sent.clear();
    fpga2.ctrl_drops = 1;
    for ms in [620u32, 630, 640, 650] {
        app_tick(&mut app2, &mut fpga2, &mut board2, ms);
    }
    let retry_xids: Vec<u32> = fpga2
        .tx_sent
        .iter()
        .filter_map(|(_, f)| parse_dhcp_client_frame(f).filter(|d| d.msg_type == 1 && d.chaddr == MAC_M.0).map(|d| d.xid))
        .collect();
    assert_eq!(retry_xids, vec![first_xid]);
}

#[test]
fn s32app_cross_port_offer_lag_accepted_and_non_lag_isolated() {
    // A: AutoSafe DhcpDual unicast cross-port Offer on Port B promotes StaticLag and binds via Port B ACK.
    let mut app = S32App::new_const();
    let mut fpga = MockTriFpga::new(LinkStatus { a_up: true, b_up: true });
    let mut board = MockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);
    for ms in [10u32, 20, 30, 40] {
        app_tick(&mut app, &mut fpga, &mut board, ms);
    }
    let xid_m = fpga
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f).filter(|d| d.msg_type == 1 && d.chaddr == MAC_M.0).map(|d| d.xid))
        .expect("expected MAC_M Discover");
    fpga.tx_sent.clear();
    fpga.push_rx(
        Port::B,
        build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, xid_m, 2, 60),
    );
    app_tick(&mut app, &mut fpga, &mut board, 50);
    assert_eq!(app.port_role(), EffectivePortRole::StaticLag { primary: Port::A });
    let req = fpga
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f))
        .expect("expected DHCPREQUEST after cross-port LAG Offer");
    assert_eq!((req.msg_type, req.xid), (3, xid_m));

    fpga.push_rx(
        Port::B,
        build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, xid_m, 5, 60),
    );
    app_tick(&mut app, &mut fpga, &mut board, 60);
    assert_eq!(app.net.ip(), ASSIGNED_IP);
    assert_eq!(app.net.source(), IpSource::Dhcp);
    assert_eq!(fpga.aes67_src_ip, ASSIGNED_IP);

    // B: AutoSafe DhcpDual broadcast cross-port Offer on Port B must not be accepted into NetStack.
    let mut app_bc = S32App::new_const();
    let mut fpga_bc = MockTriFpga::new(LinkStatus { a_up: true, b_up: true });
    let mut board_bc = MockBoard::new();
    app_bc.init(DsproS32::new(MAC_M), MAC_M, &mut fpga_bc, &mut board_bc);
    for ms in [10u32, 20, 30, 40] {
        app_tick(&mut app_bc, &mut fpga_bc, &mut board_bc, ms);
    }
    let xid_bc = fpga_bc
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f).filter(|d| d.msg_type == 1 && d.chaddr == MAC_M.0).map(|d| d.xid))
        .expect("expected MAC_M Discover");
    fpga_bc.tx_sent.clear();
    fpga_bc.push_rx(
        Port::B,
        build_dhcp_reply([0xFF; 6], SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, xid_bc, 2, 60),
    );
    app_tick(&mut app_bc, &mut fpga_bc, &mut board_bc, 50);
    assert_eq!(app_bc.net.source(), IpSource::Unbound);
    assert_ne!(app_bc.port_role(), EffectivePortRole::StaticLag { primary: Port::A });
    assert!(fpga_bc.tx_sent.iter().all(|(_, f)| parse_dhcp_client_frame(f).is_none()));

    // C: Non-LAG policies isolate Port B; explicit StaticLag accepts cross-port Offer and ACK.
    for (policy, expect_accept) in [
        (PortPolicy::DaisyChainSwitch, false),
        (PortPolicy::ActiveStandby, false),
        (PortPolicy::StaticLag, true),
    ] {
        let mut a = S32App::new_const();
        let mut f = MockTriFpga::new(LinkStatus { a_up: true, b_up: true });
        let mut b = MockBoard::new();
        a.init(DsproS32::new(MAC_M), MAC_M, &mut f, &mut b);
        let cfg = DeviceConfig { port_policy: policy, ..DeviceConfig::DEFAULT };
        a.set_device_config(cfg, &mut f, &mut b).expect("valid policy config");
        f.tx_sent.clear();
        app_tick(&mut a, &mut f, &mut b, 10);
        let xid = f
            .tx_sent
            .iter()
            .find_map(|(_, fr)| parse_dhcp_client_frame(fr).filter(|d| d.msg_type == 1).map(|d| d.xid))
            .expect("expected NetStack Discover");
        f.tx_sent.clear();
        f.push_rx(
            Port::B,
            build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, xid, 2, 60),
        );
        app_tick(&mut a, &mut f, &mut b, 20);
        let sent_req = f
            .tx_sent
            .iter()
            .any(|(_, fr)| parse_dhcp_client_frame(fr).is_some_and(|d| d.msg_type == 3 && d.xid == xid));
        assert_eq!(sent_req, expect_accept, "policy {policy:?} Offer handling mismatch");
        if expect_accept {
            f.push_rx(
                Port::B,
                build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, xid, 5, 60),
            );
            app_tick(&mut a, &mut f, &mut b, 30);
            assert_eq!(a.net.ip(), ASSIGNED_IP);
            assert_eq!(a.net.source(), IpSource::Dhcp);
            assert_eq!(f.aes67_src_ip, ASSIGNED_IP);
        } else {
            assert_eq!(a.net.source(), IpSource::Unbound);
        }
    }
}

#[test]
fn s32app_autoip_bound_then_dual_link_offer_without_ack_preserves_ip() {
    let mut app = S32App::new_const();
    let mut fpga = MockTriFpga::new(LinkStatus { a_up: true, b_up: false });
    let mut board = MockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);

    for ms in [10u32, 1_510, 3_010, 4_510, 4_910, 5_310, 5_710, 6_110] {
        app_tick(&mut app, &mut fpga, &mut board, ms);
    }
    assert_eq!(app.net.source(), IpSource::AutoIp);
    let autoip = app.net.ip();
    assert_eq!(fpga.aes67_src_ip, autoip);

    // Plug in Port B; SmartPort emits a single MAC_M Discover in DhcpDual.
    fpga.links = LinkStatus { a_up: true, b_up: true };
    fpga.smart_bcast = BCAST_BRIDGE_IDLE | BCAST_ETH_SEEN_A | BCAST_ETH_SEEN_B;
    fpga.tx_sent.clear();
    for ms in [7_000u32, 7_010, 7_020, 7_030] {
        app_tick(&mut app, &mut fpga, &mut board, ms);
    }
    let sp_xid_m = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::A)
                .then(|| parse_dhcp_client_frame(f))
                .flatten()
                .filter(|d| d.msg_type == 1 && d.chaddr == MAC_M.0)
                .map(|d| d.xid)
        })
        .expect("expected SmartPort MAC_M Discover after Port B plug-in");

    // Offer arrives without ACK: retries must keep AutoIP and ignore late stale ACK.
    fpga.push_rx(
        Port::A,
        build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, sp_xid_m, 2, 60),
    );
    for ms in [7_040u32, 8_540, 10_040, 11_540] {
        app_tick(&mut app, &mut fpga, &mut board, ms);
        assert_eq!(app.net.ip(), autoip);
        assert_eq!(app.net.source(), IpSource::AutoIp);
        assert_eq!(fpga.aes67_src_ip, autoip);
    }
    fpga.push_rx(
        Port::A,
        build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, sp_xid_m, 5, 60),
    );
    app_tick(&mut app, &mut fpga, &mut board, 12_000);
    assert_eq!(app.net.ip(), autoip);
    assert_eq!(app.net.source(), IpSource::AutoIp);
    assert_eq!(fpga.aes67_src_ip, autoip);
}

#[test]
fn autoip_bound_retries_dhcp_periodically_and_zero_link_defers_retries() {
    let mut fpga = MockTriFpga::new(LinkStatus { a_up: false, b_up: false });
    let mut board = MockBoard::new();
    let mut app = S32App::new_const();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);
    fpga.tx_sent.clear();
    // With zero links up, waiting 10 s must not burn DHCP Discover retries into AutoIP.
    for ms in (100u32..=10_000).step_by(500) {
        app_tick(&mut app, &mut fpga, &mut board, ms);
    }
    assert_eq!(app.net.source(), IpSource::Unbound);
    assert!(
        !fpga.tx_sent.iter().any(|(_, f)| parse_dhcp_client_frame(f).is_some()),
        "must not emit DHCP Discover while both links are down"
    );

    // Direct NetStack check: AutoIpBound preserves 169.254.x.x and retries Discover after 30 s.
    let mut tx_buf = [0u8; MAX_FRAME];
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    let (mut net, autoip) = reach_autoip_bound(&mut fpga, &mut tx_buf);
    net.poll(35_000, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    assert!(fpga.tx_sent.is_empty(), "must not retry before 30 s interval");
    net.poll(36_100, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let disc = fpga
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f).filter(|d| d.msg_type == 1))
        .expect("expected periodic DHCP Discover from AutoIpBound");
    assert!(disc.has_opt12);
    assert_eq!(net.ip(), autoip);
    assert_eq!(net.source(), IpSource::AutoIp);

    // Offer -> Request -> ACK seamlessly promotes AutoIP to DHCP.
    let offer = build_dhcp_reply(
        MAC_M.0,
        SRV1_MAC,
        SRV1_IP,
        SRV1_IP,
        ASSIGNED_IP,
        MAC_M.0,
        disc.xid,
        2,
        3600,
    );
    net.on_rx_frame(36_200, Port::A, &offer, role, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    net.poll(36_200, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    assert_eq!(net.ip(), autoip, "keep AutoIP until ACK");
    let req = fpga
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f).filter(|d| d.msg_type == 3))
        .expect("expected DHCPREQUEST after Offer in AutoIpBound");
    let ack = build_dhcp_reply(
        MAC_M.0,
        SRV1_MAC,
        SRV1_IP,
        SRV1_IP,
        ASSIGNED_IP,
        MAC_M.0,
        req.xid,
        5,
        3600,
    );
    net.on_rx_frame(36_250, Port::A, &ack, role, &mut fpga, &mut tx_buf);
    assert_eq!(net.source(), IpSource::Dhcp);
    assert_eq!(net.ip(), ASSIGNED_IP);
}

#[test]
fn autoip_bound_defers_to_dhcp_dual_and_handles_tx_failures() {
    // S32App in AutoIpBound plugs Port B right as the 30 s retry expires: only SmartPort emits MAC_M Discover.
    let mut app = S32App::new_const();
    let mut fpga = MockTriFpga::new(LinkStatus { a_up: true, b_up: false });
    let mut board = MockBoard::new();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);
    for ms in [10u32, 1_510, 3_010, 4_510, 4_910, 5_310, 5_710, 6_110] {
        app_tick(&mut app, &mut fpga, &mut board, ms);
    }
    assert_eq!(app.net.source(), IpSource::AutoIp);

    fpga.links = LinkStatus { a_up: true, b_up: true };
    fpga.smart_bcast = BCAST_BRIDGE_IDLE | BCAST_ETH_SEEN_A | BCAST_ETH_SEEN_B;
    fpga.tx_sent.clear();
    for ms in (36_200u32..=38_200).step_by(10) {
        app_tick(&mut app, &mut fpga, &mut board, ms);
    }
    let mac_m_discovers: Vec<u32> = fpga
        .tx_sent
        .iter()
        .filter_map(|(_, f)| parse_dhcp_client_frame(f))
        .filter(|d| d.msg_type == 1 && d.chaddr == MAC_M.0)
        .map(|d| d.xid)
        .collect();
    assert_eq!(
        mac_m_discovers.len(),
        1,
        "AutoIpBound must not emit a delayed duplicate Discover after DhcpDual finishes"
    );
    // A late Offer for SmartPort's MAC_M XID arriving after DhcpDual ended still promotes to DHCP.
    let late_sp_xid = mac_m_discovers[0];
    fpga.tx_sent.clear();
    fpga.push_rx(
        Port::A,
        build_dhcp_reply(MAC_M.0, SRV1_MAC, SRV1_IP, SRV1_IP, ASSIGNED_IP, MAC_M.0, late_sp_xid, 2, 60),
    );
    app_tick(&mut app, &mut fpga, &mut board, 38_250);
    assert!(
        fpga.tx_sent.iter().any(|(_, f)| parse_dhcp_client_frame(f).is_some_and(|d| d.msg_type == 3 && d.xid == late_sp_xid)),
        "NetStack must track SmartPort Discover XID in AutoIpBound"
    );

    // Busy must not mutate dhcp_xid (late Offer for the previous Discover stays matchable).
    let mut tx_buf = [0u8; MAX_FRAME];
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    let (mut net, _autoip) = reach_autoip_bound(&mut fpga, &mut tx_buf);
    net.poll(36_100, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let prev_xid = fpga
        .tx_sent
        .iter()
        .find_map(|(_, f)| parse_dhcp_client_frame(f).filter(|d| d.msg_type == 1).map(|d| d.xid))
        .unwrap();
    fpga.tx_sent.clear();
    fpga.tx_attempts = 0;
    fpga.tx_submit_result = TxSubmit::Busy;
    net.poll(66_200, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    assert_eq!(fpga.tx_attempts, 1);
    assert!(fpga.tx_sent.is_empty());
    fpga.tx_submit_result = TxSubmit::Sent;
    let late_offer = build_dhcp_reply(
        MAC_M.0,
        SRV1_MAC,
        SRV1_IP,
        SRV1_IP,
        ASSIGNED_IP,
        MAC_M.0,
        prev_xid,
        2,
        3600,
    );
    net.on_rx_frame(66_250, Port::A, &late_offer, role, &mut fpga, &mut tx_buf);
    net.poll(66_250, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    assert!(
        fpga.tx_sent.iter().any(|(_, f)| parse_dhcp_client_frame(f).is_some_and(|d| d.msg_type == 3 && d.xid == prev_xid)),
        "Busy retry must preserve previous dhcp_xid"
    );

    // Aborted must back off for DHCP_AUTOIP_RETRY_MS instead of retrying every poll.
    let (mut net2, _autoip2) = reach_autoip_bound(&mut fpga, &mut tx_buf);
    fpga.tx_attempts = 0;
    fpga.tx_submit_result = TxSubmit::Aborted;
    for ms in [36_100u32, 36_200, 37_000, 65_000] {
        net2.poll(ms, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    }
    assert_eq!(fpga.tx_attempts, 1, "Aborted retry must back off until next interval");
    fpga.tx_submit_result = TxSubmit::Sent;
    net2.poll(66_200, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    assert_eq!(fpga.tx_attempts, 2);
}
