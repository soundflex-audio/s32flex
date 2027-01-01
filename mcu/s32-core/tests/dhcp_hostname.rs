//! Targeted regression tests for DHCP Option 12 hostname encoding.
//! Offline only: no hardware, network, serial, USB, or ASIO access.

use s32_core::config::{DeviceConfig, IpConfig, PortPolicy};
use s32_core::fpga::{
    BeaconCfg, FpgaPort, HwRxStream, HwTxStream, LinkStatus, Port, PortMode, RxMeta, TxDesc,
    TxSubmit, MAX_FRAME, METER_SLOTS,
};
use s32_core::net::{encode_dhcp_renew_request, encode_dhcp_request, IpSource, NetStack};
use s32_core::regs::{BCAST_BRIDGE_IDLE, BCAST_ETH_SEEN_A, BCAST_ETH_SEEN_B, SMART_PLL_LOCKED};
use s32_core::smart_port::{
    encode_dhcp_discover, ipv4_header_checksum, slave_mac, EffectivePortRole, PortHwState,
    SmartPortManager, ETHERTYPE_IPV4,
};

const MAC_M: [u8; 6] = [0x02, 0x53, 0x11, 0x22, 0xAB, 0xCD];
const MAC_HIGH_BIT: [u8; 6] = [0x02, 0xD3, 0x00, 0x00, 0x0A, 0x0F];
const SRV_MAC: [u8; 6] = [0xAA, 0x11, 0x22, 0x33, 0x44, 0x01];
const SRV_IP: [u8; 4] = [10, 0, 0, 1];
const ASSIGNED_IP: [u8; 4] = [10, 0, 0, 50];

const DISCOVER_ANON_LEN: usize = 298;
const DISCOVER_NAMED_LEN: usize = 314;
const REQUEST_LEN: usize = 322;
const RENEW_LEN: usize = 306;

struct MockFpga {
    tx_sent: Vec<(Port, Vec<u8>)>,
}

impl MockFpga {
    fn new() -> Self {
        Self { tx_sent: Vec::new() }
    }
}

impl FpgaPort for MockFpga {
    fn ticks(&mut self) -> u64 {
        0
    }
    fn sample_time(&mut self) -> u32 {
        0
    }
    fn load_sample_time(&mut self, _at_tick: u64, _st: u32) {}
    fn rx_pop(&mut self, _buf: &mut [u8]) -> Option<RxMeta> {
        None
    }
    fn tx_send(&mut self, frame: &[u8], desc: TxDesc) -> bool {
        self.tx_sent.push((desc.port, frame.to_vec()));
        true
    }
    fn tx_send_ts(&mut self, frame: &[u8], port: Port, _tx_ts_arm: bool) -> TxSubmit {
        self.tx_sent.push((port, frame.to_vec()));
        TxSubmit::Sent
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
        LinkStatus { a_up: true, b_up: true }
    }
    fn set_port_mode(&mut self, _mode: PortMode) {}
    fn set_mac(&mut self, _mac: [u8; 6]) {}
    fn set_shadow_token(&mut self, _token: u32) {}
    fn write_tx_stream(&mut self, _idx: usize, _s: &HwTxStream) {}
    fn write_rx_stream(&mut self, _idx: usize, _s: &HwRxStream) {}
    fn arm_stream_swap(&mut self, _at_st: Option<u32>) {}
    fn commit_gain(&mut self, _ch: usize, _target_q420: u32, _delta_q420: u32) {}
}

struct ParsedDhcp {
    msg_type: u8,
    xid: u32,
    ciaddr: [u8; 4],
    chaddr: [u8; 6],
    opts: Vec<(u8, Vec<u8>)>,
}

fn parse_and_validate_dhcp(frame: &[u8]) -> Option<ParsedDhcp> {
    if frame.len() < 42 + 240 || frame[12..14] != ETHERTYPE_IPV4.to_be_bytes() || frame[23] != 17 {
        return None;
    }
    let src_port = u16::from_be_bytes([frame[34], frame[35]]);
    let dst_port = u16::from_be_bytes([frame[36], frame[37]]);
    if src_port != 68 || dst_port != 67 {
        return None;
    }
    assert!(frame.len() >= 60, "Ethernet frame must be >= 60 bytes");
    assert_eq!(frame[14], 0x45, "IPv4 header must have version 4 and IHL 5");
    assert_eq!(
        usize::from(u16::from_be_bytes([frame[16], frame[17]])),
        frame.len() - 14,
        "IPv4 total length mismatch"
    );
    assert_eq!(
        ipv4_header_checksum(&frame[14..34]),
        0,
        "IPv4 header checksum invalid"
    );
    assert_eq!(
        usize::from(u16::from_be_bytes([frame[38], frame[39]])),
        frame.len() - 34,
        "UDP length mismatch"
    );

    let b = &frame[42..];
    assert_eq!(b[0], 1, "BOOTP op must be BOOTREQUEST");
    assert_eq!(b[236..240], [99, 130, 83, 99], "DHCP magic cookie mismatch");

    let xid = u32::from_be_bytes([b[4], b[5], b[6], b[7]]);
    let mut ciaddr = [0u8; 4];
    ciaddr.copy_from_slice(&b[12..16]);
    let mut chaddr = [0u8; 6];
    chaddr.copy_from_slice(&b[28..34]);

    let mut opts = Vec::new();
    let mut msg_type = 0u8;
    let mut pos = 240usize;
    let mut saw_end = false;
    while pos < b.len() {
        let opt = b[pos];
        if opt == 255 {
            saw_end = true;
            assert!(
                b[pos + 1..].iter().all(|&pad| pad == 0),
                "bytes after Option 255 End must be zero padding"
            );
            break;
        }
        if opt == 0 {
            pos += 1;
            continue;
        }
        assert!(pos + 1 < b.len(), "truncated DHCP option header");
        let olen = usize::from(b[pos + 1]);
        assert!(pos + 2 + olen <= b.len(), "truncated DHCP option payload");
        let val = b[pos + 2..pos + 2 + olen].to_vec();
        if opt == 53 && olen == 1 {
            msg_type = val[0];
        }
        opts.push((opt, val));
        pos += 2 + olen;
    }
    assert!(saw_end, "DHCP options must terminate with Option 255 End");
    Some(ParsedDhcp { msg_type, xid, ciaddr, chaddr, opts })
}

fn opt_values(opts: &[(u8, Vec<u8>)], code: u8) -> Vec<&[u8]> {
    opts.iter()
        .filter_map(|(k, v)| (*k == code).then_some(v.as_slice()))
        .collect()
}

fn assert_opt12(opts: &[(u8, Vec<u8>)], expected: &[u8]) {
    assert_eq!(opt_values(opts, 12), vec![expected]);
}

fn build_dhcp_reply(
    dst_mac: [u8; 6],
    yiaddr: [u8; 4],
    chaddr: [u8; 6],
    xid: u32,
    msg_type: u8,
    lease_s: u32,
) -> Vec<u8> {
    let mut f = vec![0u8; 312];
    f[0..6].copy_from_slice(&dst_mac);
    f[6..12].copy_from_slice(&SRV_MAC);
    f[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    let ip_len = (f.len() - 14) as u16;
    f[14] = 0x45;
    f[16..18].copy_from_slice(&ip_len.to_be_bytes());
    f[22] = 64;
    f[23] = 17;
    f[26..30].copy_from_slice(&SRV_IP);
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
    b[28..34].copy_from_slice(&chaddr);
    b[236..240].copy_from_slice(&[99, 130, 83, 99]);
    let mut p = 240;
    b[p..p + 3].copy_from_slice(&[53, 1, msg_type]);
    p += 3;
    b[p..p + 6].copy_from_slice(&[54, 4, SRV_IP[0], SRV_IP[1], SRV_IP[2], SRV_IP[3]]);
    p += 6;
    b[p..p + 6].copy_from_slice(&[1, 4, 255, 255, 255, 0]);
    p += 6;
    b[p..p + 6].copy_from_slice(&[3, 4, SRV_IP[0], SRV_IP[1], SRV_IP[2], SRV_IP[3]]);
    p += 6;
    b[p..p + 2].copy_from_slice(&[51, 4]);
    b[p + 2..p + 6].copy_from_slice(&lease_s.to_be_bytes());
    p += 6;
    b[p] = 255;
    f
}

fn dual_hw() -> PortHwState {
    PortHwState {
        links: LinkStatus { a_up: true, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_A | BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    }
}

fn drain_probes(sp: &mut SmartPortManager, fpga: &mut MockFpga, tx_buf: &mut [u8; MAX_FRAME]) {
    for _ in 0..8 {
        if !sp.flush_tx(fpga, tx_buf) {
            break;
        }
    }
}

#[test]
fn dhcp_option12_main_mac_all_stages() {
    let mut net = NetStack::new();
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    let expected = b"S32flex-22ABCD";
    net.init(MAC_M, IpConfig::DEFAULT, 0);

    // Discover
    net.poll(0, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let disc_frame = fpga
        .tx_sent
        .iter()
        .map(|(_, f)| f.as_slice())
        .find(|f| f.len() >= 282 && f[12..14] == ETHERTYPE_IPV4.to_be_bytes() && f[23] == 17)
        .expect("expected NetStack DHCP Discover");
    assert_eq!(disc_frame.len(), DISCOVER_NAMED_LEN);
    assert_eq!(&disc_frame[6..12], &MAC_M);
    let disc = parse_and_validate_dhcp(disc_frame).expect("valid Discover");
    assert_eq!(disc.msg_type, 1);
    assert_eq!(disc.chaddr, MAC_M);
    assert_opt12(&disc.opts, expected);
    assert_eq!(opt_values(&disc.opts, 55), vec![&[1, 3][..]]);

    // Offer -> Selecting Request
    let offer = build_dhcp_reply(MAC_M, ASSIGNED_IP, MAC_M, disc.xid, 2, 60);
    net.on_rx_frame(100, Port::A, &offer, role, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    net.poll(200, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let req_frame = fpga.tx_sent[0].1.as_slice();
    assert_eq!(req_frame.len(), REQUEST_LEN);
    assert_eq!(&req_frame[0..6], &[0xFF; 6]);
    assert_eq!(&req_frame[6..12], &MAC_M);
    let req = parse_and_validate_dhcp(req_frame).expect("valid Request");
    assert_eq!(req.msg_type, 3);
    assert_eq!(req.ciaddr, [0; 4]);
    assert_eq!(req.chaddr, MAC_M);
    assert_eq!(opt_values(&req.opts, 50), vec![&ASSIGNED_IP[..]]);
    assert_eq!(opt_values(&req.opts, 54), vec![&SRV_IP[..]]);
    assert_opt12(&req.opts, expected);

    // ACK (lease = 60s -> T1 = 30s, T2 = 52.5s) -> Renew (T1) and retry
    let ack = build_dhcp_reply(MAC_M, ASSIGNED_IP, MAC_M, req.xid, 5, 60);
    net.on_rx_frame(300, Port::A, &ack, role, &mut fpga, &mut tx_buf);
    assert_eq!(net.source(), IpSource::Dhcp);
    for ts in [30_400, 31_900] {
        fpga.tx_sent.clear();
        net.poll(ts, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
        let renew_frame = fpga
            .tx_sent
            .iter()
            .find_map(|(_, f)| (f[23] == 17 && u16::from_be_bytes([f[36], f[37]]) == 67).then_some(f.as_slice()))
            .expect("expected DHCP T1 Renew Request");
        assert_eq!(renew_frame.len(), RENEW_LEN);
        assert_eq!(&renew_frame[0..6], &SRV_MAC);
        assert_eq!(&renew_frame[6..12], &MAC_M);
        assert_eq!(&renew_frame[30..34], &SRV_IP);
        let renew = parse_and_validate_dhcp(renew_frame).expect("valid Renew");
        assert_eq!(renew.msg_type, 3);
        assert_eq!(renew.ciaddr, ASSIGNED_IP);
        assert_eq!(renew.chaddr, MAC_M);
        assert!(opt_values(&renew.opts, 50).is_empty() && opt_values(&renew.opts, 54).is_empty());
        assert_opt12(&renew.opts, expected);
    }

    // Rebind (T2) and retry
    for ts in [52_900, 54_400] {
        fpga.tx_sent.clear();
        net.poll(ts, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
        let rebind_frame = fpga
            .tx_sent
            .iter()
            .find_map(|(_, f)| (f[23] == 17 && u16::from_be_bytes([f[36], f[37]]) == 67).then_some(f.as_slice()))
            .expect("expected DHCP T2 Rebind Request");
        assert_eq!(rebind_frame.len(), RENEW_LEN);
        assert_eq!(&rebind_frame[0..6], &[0xFF; 6]);
        assert_eq!(&rebind_frame[6..12], &MAC_M);
        assert_eq!(&rebind_frame[30..34], &[255, 255, 255, 255]);
        let rebind = parse_and_validate_dhcp(rebind_frame).expect("valid Rebind");
        assert_eq!(rebind.msg_type, 3);
        assert_eq!(rebind.ciaddr, ASSIGNED_IP);
        assert_eq!(rebind.chaddr, MAC_M);
        assert!(opt_values(&rebind.opts, 50).is_empty() && opt_values(&rebind.opts, 54).is_empty());
        assert_opt12(&rebind.opts, expected);
    }
}

#[test]
fn smart_port_mac_m_has_option12_and_mac_s_stays_anonymous() {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::AutoSafe, false);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let hw = dual_hw();
    let mac_s = slave_mac(MAC_M);

    let _ = sp.poll(100, hw);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);

    let (frame_m, disc_m) = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::A)
                .then(|| parse_and_validate_dhcp(f).map(|d| (f.as_slice(), d)))
                .flatten()
                .filter(|(_, d)| d.chaddr == MAC_M)
        })
        .expect("expected MAC_M discover on Port A");
    assert_eq!(frame_m.len(), DISCOVER_NAMED_LEN);
    assert_eq!(&frame_m[6..12], &MAC_M);
    assert_eq!(disc_m.msg_type, 1);
    assert_opt12(&disc_m.opts, b"S32flex-22ABCD");

    let (frame_s, disc_s) = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::B)
                .then(|| parse_and_validate_dhcp(f).map(|d| (f.as_slice(), d)))
                .flatten()
                .filter(|(_, d)| d.chaddr == mac_s)
        })
        .expect("expected MAC_S discover on Port B");
    assert_eq!(frame_s.len(), DISCOVER_ANON_LEN);
    assert_eq!(&frame_s[6..12], &mac_s);
    assert_eq!(disc_s.msg_type, 1);
    assert!(opt_values(&disc_s.opts, 12).is_empty(), "MAC_S probe must remain anonymous");

    // Same-server unicast Offers trigger DhcpFollowup on Port A using MAC_S; it must stay anonymous too.
    let xid_m = disc_m.xid;
    let xid_s = disc_s.xid;
    let offer_m = build_dhcp_reply(MAC_M, ASSIGNED_IP, MAC_M, xid_m, 2, 60);
    let offer_s = build_dhcp_reply(mac_s, [10, 0, 0, 51], mac_s, xid_s, 2, 60);
    let _ = sp.on_rx_frame(120, Port::A, &offer_m, hw);
    let _ = sp.on_rx_frame(130, Port::B, &offer_s, hw);
    fpga.tx_sent.clear();
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);

    let (followup_frame, followup) = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::A)
                .then(|| parse_and_validate_dhcp(f).map(|d| (f.as_slice(), d)))
                .flatten()
                .filter(|(_, d)| d.chaddr == mac_s && d.xid != xid_s)
        })
        .expect("expected MAC_S followup discover on Port A");
    assert_eq!(followup_frame.len(), DISCOVER_ANON_LEN);
    assert_eq!(&followup_frame[6..12], &mac_s);
    assert!(opt_values(&followup.opts, 12).is_empty(), "MAC_S followup must remain anonymous");
}

#[test]
fn hostname_uppercase_leading_zeros_and_public_api_compat() {
    let mut buf = [0xA5u8; MAX_FRAME];
    let expected = b"S32flex-000A0F";

    // NetStack Discover must use main MAC bytes regardless of bit 39 in byte 1.
    let mut net = NetStack::new();
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    net.init(MAC_HIGH_BIT, IpConfig::DEFAULT, 0);
    net.poll(0, EffectivePortRole::Single(Port::A), &DeviceConfig::DEFAULT.aes67_tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    let disc_main = parse_and_validate_dhcp(&fpga.tx_sent[0].1).expect("valid main Discover");
    assert_eq!(fpga.tx_sent[0].1.len(), DISCOVER_NAMED_LEN);
    assert_opt12(&disc_main.opts, expected);

    // Public encode_dhcp_discover keeps signature and anonymous behavior.
    let n_disc = encode_dhcp_discover(MAC_HIGH_BIT, 0x1122_3344, &mut buf);
    assert_eq!(n_disc, DISCOVER_ANON_LEN);
    let disc_pub = parse_and_validate_dhcp(&buf[..n_disc]).expect("valid public Discover");
    assert!(opt_values(&disc_pub.opts, 12).is_empty());

    // Public encode_dhcp_request with and without server_ip.
    let n_req_srv = encode_dhcp_request(MAC_HIGH_BIT, 0x1122_3345, ASSIGNED_IP, SRV_IP, &mut buf);
    assert_eq!(n_req_srv, REQUEST_LEN);
    let req_srv = parse_and_validate_dhcp(&buf[..n_req_srv]).expect("valid Request with server_ip");
    assert_eq!(opt_values(&req_srv.opts, 54), vec![&SRV_IP[..]]);
    assert_opt12(&req_srv.opts, expected);

    let n_req_nosrv = encode_dhcp_request(MAC_HIGH_BIT, 0x1122_3346, ASSIGNED_IP, [0; 4], &mut buf);
    assert_eq!(n_req_nosrv, REQUEST_LEN);
    let req_nosrv = parse_and_validate_dhcp(&buf[..n_req_nosrv]).expect("valid Request without server_ip");
    assert!(opt_values(&req_nosrv.opts, 54).is_empty());
    assert_opt12(&req_nosrv.opts, expected);

    // Public encode_dhcp_renew_request.
    let n_renew = encode_dhcp_renew_request(MAC_HIGH_BIT, SRV_MAC, ASSIGNED_IP, SRV_IP, 0x1122_3347, &mut buf);
    assert_eq!(n_renew, RENEW_LEN);
    let renew = parse_and_validate_dhcp(&buf[..n_renew]).expect("valid Renew");
    assert_opt12(&renew.opts, expected);
}

#[test]
fn dhcp_encoders_reject_undersized_buffers_without_panicking() {
    let mut small_disc = [0xA5u8; DISCOVER_ANON_LEN - 1];
    assert_eq!(encode_dhcp_discover(MAC_M, 1, &mut small_disc), 0);
    assert!(small_disc.iter().all(|&b| b == 0xA5));
    let mut exact_disc = [0xA5u8; DISCOVER_ANON_LEN];
    assert_eq!(encode_dhcp_discover(MAC_M, 1, &mut exact_disc), DISCOVER_ANON_LEN);
    assert!(parse_and_validate_dhcp(&exact_disc).is_some());

    let mut small_req = [0xA5u8; REQUEST_LEN - 1];
    assert_eq!(encode_dhcp_request(MAC_M, 2, ASSIGNED_IP, SRV_IP, &mut small_req), 0);
    assert!(small_req.iter().all(|&b| b == 0xA5));
    let mut exact_req = [0xA5u8; REQUEST_LEN];
    assert_eq!(encode_dhcp_request(MAC_M, 2, ASSIGNED_IP, SRV_IP, &mut exact_req), REQUEST_LEN);
    assert!(parse_and_validate_dhcp(&exact_req).is_some());

    let mut small_renew = [0xA5u8; RENEW_LEN - 1];
    assert_eq!(encode_dhcp_renew_request(MAC_M, SRV_MAC, ASSIGNED_IP, SRV_IP, 3, &mut small_renew), 0);
    assert!(small_renew.iter().all(|&b| b == 0xA5));
    let mut exact_renew = [0xA5u8; RENEW_LEN];
    assert_eq!(encode_dhcp_renew_request(MAC_M, SRV_MAC, ASSIGNED_IP, SRV_IP, 3, &mut exact_renew), RENEW_LEN);
    assert!(parse_and_validate_dhcp(&exact_renew).is_some());
}
