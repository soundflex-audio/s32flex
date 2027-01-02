//! Smart port classification, failover and AutoIP regression tests.
//! No hardware, network, serial, USB, or ASIO access is performed.

use s32_core::config::{DeviceConfig, IpConfig, PortPolicy};
use s32_core::fpga::{
    BeaconCfg, FpgaPort, HwRxStream, HwTxStream, LinkStatus, Port, PortMode, RxMeta, TxDesc,
    TxSubmit, MAX_FRAME, METER_SLOTS,
};
use s32_core::net::{IpSource, NetStack};
use s32_core::regs::{
    BCAST_BRIDGE_IDLE, BCAST_ETH_SEEN_A, BCAST_ETH_SEEN_B, BCAST_PROBE_ECHO_LOCK,
    SMART_DUP_BCAST_ALERT, SMART_PLL_LOCKED, SMART_SW_FLAP_ALERT,
};
use s32_core::smart_port::{
    encode_arp_probe, ipv4_header_checksum, slave_mac, EffectivePortRole, PortHwState,
    SmartPortManager, StandbyReason, ETHERTYPE_ARP, ETHERTYPE_IPV4,
};

const MAC_M: [u8; 6] = [0x02, 0x53, 0x11, 0x22, 0x33, 0x44];
const SRV1_MAC: [u8; 6] = [0xAA, 0x11, 0x22, 0x33, 0x44, 0x01];
const SRV2_MAC: [u8; 6] = [0xAA, 0x11, 0x22, 0x33, 0x44, 0x02];
const OTHER_MAC: [u8; 6] = [0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01];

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

fn parse_dhcp_discover(frame: &[u8]) -> Option<(u32, [u8; 6])> {
    if frame.len() < 42 + 240 || frame[12..14] != ETHERTYPE_IPV4.to_be_bytes() || frame[23] != 17 {
        return None;
    }
    if u16::from_be_bytes([frame[36], frame[37]]) != 67 {
        return None;
    }
    let b = &frame[42..];
    if b[0] != 1 || b[236..240] != [99, 130, 83, 99] {
        return None;
    }
    let xid = u32::from_be_bytes([b[4], b[5], b[6], b[7]]);
    let chaddr = [b[28], b[29], b[30], b[31], b[32], b[33]];
    Some((xid, chaddr))
}

fn build_dhcp_offer(
    dst_mac: [u8; 6],
    srv_mac: [u8; 6],
    srv_ip: [u8; 4],
    yiaddr: [u8; 4],
    chaddr: [u8; 6],
    xid: u32,
) -> Vec<u8> {
    let mut f = vec![0u8; 312];
    f[0..6].copy_from_slice(&dst_mac);
    f[6..12].copy_from_slice(&srv_mac);
    f[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    f[14] = 0x45;
    let ip_len = (f.len() - 14) as u16;
    f[16..18].copy_from_slice(&ip_len.to_be_bytes());
    f[22] = 64;
    f[23] = 17;
    f[26..30].copy_from_slice(&srv_ip);
    f[30..34].copy_from_slice(&if dst_mac == [0xFF; 6] { [255; 4] } else { yiaddr });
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
    b[240..243].copy_from_slice(&[53, 1, 2]);
    b[243..245].copy_from_slice(&[54, 4]);
    b[245..249].copy_from_slice(&srv_ip);
    b[249..255].copy_from_slice(&[1, 4, 255, 255, 255, 0]);
    b[255..257].copy_from_slice(&[3, 4]);
    b[257..261].copy_from_slice(&srv_ip);
    b[261..263].copy_from_slice(&[51, 4]);
    b[263..267].copy_from_slice(&3600u32.to_be_bytes());
    b[267] = 255;
    f
}

fn build_arp_reply(
    dst_mac: [u8; 6],
    sha: [u8; 6],
    spa: [u8; 4],
    tha: [u8; 6],
    tpa: [u8; 4],
) -> Vec<u8> {
    let mut f = vec![0u8; 60];
    f[0..6].copy_from_slice(&dst_mac);
    f[6..12].copy_from_slice(&sha);
    f[12..14].copy_from_slice(&ETHERTYPE_ARP.to_be_bytes());
    f[14..16].copy_from_slice(&1u16.to_be_bytes());
    f[16..18].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
    f[18] = 6;
    f[19] = 4;
    f[20..22].copy_from_slice(&2u16.to_be_bytes());
    f[22..28].copy_from_slice(&sha);
    f[28..32].copy_from_slice(&spa);
    f[32..38].copy_from_slice(&tha);
    f[38..42].copy_from_slice(&tpa);
    f
}

fn extract_autoip_cand(frame: &[u8]) -> Option<[u8; 4]> {
    if frame.len() < 42 || frame[12..14] != ETHERTYPE_ARP.to_be_bytes() {
        return None;
    }
    let oper = u16::from_be_bytes([frame[20], frame[21]]);
    if oper == 1 && frame[28..32] == [0; 4] && frame[38] == 169 && frame[39] == 254 {
        return Some([frame[38], frame[39], frame[40], frame[41]]);
    }
    None
}

fn start_dhcp_dual(
    primary: Port,
    hw: PortHwState,
) -> (SmartPortManager, MockFpga, u32, u32) {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::AutoSafe, false);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let _ = sp.poll(100, hw);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    let mac_s = slave_mac(MAC_M);
    let mut xid_m = 0u32;
    let mut xid_s = 0u32;
    for (port, frame) in &fpga.tx_sent {
        if let Some((xid, chaddr)) = parse_dhcp_discover(frame) {
            if *port == primary && chaddr == MAC_M {
                xid_m = xid;
            } else if *port == primary.other() && chaddr == mac_s {
                xid_s = xid;
            }
        }
    }
    assert!(xid_m != 0 && xid_s != 0, "expected dual DHCP discovers");
    (sp, fpga, xid_m, xid_s)
}

fn enter_dhcp_followup(hw: PortHwState) -> (SmartPortManager, u32) {
    let (mut sp, mut fpga, xid_m, xid_s) = start_dhcp_dual(Port::A, hw);
    let mac_s = slave_mac(MAC_M);
    let srv = [192, 168, 10, 1];
    let off_m = build_dhcp_offer(MAC_M, SRV1_MAC, srv, [192, 168, 10, 50], MAC_M, xid_m);
    let off_s = build_dhcp_offer(mac_s, SRV1_MAC, srv, [192, 168, 10, 51], mac_s, xid_s);
    let _ = sp.on_rx_frame(120, Port::A, &off_m, hw);
    let _ = sp.on_rx_frame(125, Port::B, &off_s, hw);
    fpga.tx_sent.clear();
    let mut tx_buf = [0u8; MAX_FRAME];
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    let fxid = fpga
        .tx_sent
        .iter()
        .find_map(|(port, f)| {
            parse_dhcp_discover(f)
                .and_then(|(xid, ch)| (*port == Port::A && ch == mac_s).then_some(xid))
        })
        .expect("expected MAC_S followup discover on Port A");
    (sp, fxid)
}

fn enter_arp_sec(hw: PortHwState, target_ip: [u8; 4]) -> (SmartPortManager, MockFpga) {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::AutoSafe, false);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    sp.record_overheard_peer(Port::A, target_ip);
    let _ = sp.poll(100, hw);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    let _ = sp.poll(700, hw);
    fpga.tx_sent.clear();
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    assert!(
        fpga.tx_sent.iter().any(|(p, f)| {
            *p == Port::B && f.len() >= 42 && f[12..14] == ETHERTYPE_ARP.to_be_bytes()
        }),
        "expected ARP probe on secondary port B"
    );
    (sp, fpga)
}

#[test]
fn dhcp_filters_and_breaker_races() {
    let hw = dual_hw();
    let mac_s = slave_mac(MAC_M);
    let srv1 = [192, 168, 10, 1];
    let srv2 = [192, 168, 20, 1];

    // DhcpDual rejects wrong chaddr / wrong unicast dst, and still allows two distinct DHCP servers to bridge.
    let (mut sp_dual, _, xid_m, xid_s) = start_dhcp_dual(Port::A, hw);
    let bad_ch_s = build_dhcp_offer(mac_s, SRV1_MAC, srv1, [192, 168, 10, 51], OTHER_MAC, xid_s);
    let bad_dst_s = build_dhcp_offer(OTHER_MAC, SRV1_MAC, srv1, [192, 168, 10, 51], mac_s, xid_s);
    let _ = sp_dual.on_rx_frame(110, Port::A, &bad_ch_s, hw);
    let _ = sp_dual.on_rx_frame(115, Port::A, &bad_dst_s, hw);
    assert_eq!(sp_dual.role(), EffectivePortRole::Probing { active: Port::A });
    let off_m = build_dhcp_offer(MAC_M, SRV1_MAC, srv1, [192, 168, 10, 50], MAC_M, xid_m);
    let off_s = build_dhcp_offer(mac_s, SRV2_MAC, srv2, [192, 168, 20, 50], mac_s, xid_s);
    let _ = sp_dual.on_rx_frame(120, Port::A, &off_m, hw);
    let _ = sp_dual.on_rx_frame(125, Port::B, &off_s, hw);
    assert_eq!(sp_dual.role(), EffectivePortRole::DaisyChainSwitch { primary: Port::A });

    // DhcpFollowup ignores broadcast, wrong chaddr, and wrong unicast dst; preserves valid unicast.
    let (mut sp_fu, fxid) = enter_dhcp_followup(hw);
    let bcast = build_dhcp_offer([0xFF; 6], SRV1_MAC, srv1, [192, 168, 10, 52], mac_s, fxid);
    let bad_ch = build_dhcp_offer(mac_s, SRV1_MAC, srv1, [192, 168, 10, 52], OTHER_MAC, fxid);
    let bad_dst = build_dhcp_offer(OTHER_MAC, SRV1_MAC, srv1, [192, 168, 10, 52], mac_s, fxid);
    let _ = sp_fu.on_rx_frame(140, Port::B, &bcast, hw);
    let _ = sp_fu.on_rx_frame(142, Port::B, &bad_ch, hw);
    let _ = sp_fu.on_rx_frame(144, Port::B, &bad_dst, hw);
    let _ = sp_fu.on_rx_frame(146, Port::A, &bad_ch, hw);
    assert_eq!(sp_fu.role(), EffectivePortRole::Probing { active: Port::A });
    let ok_sec = build_dhcp_offer(mac_s, SRV1_MAC, srv1, [192, 168, 10, 52], mac_s, fxid);
    let _ = sp_fu.on_rx_frame(150, Port::B, &ok_sec, hw);
    assert_eq!(sp_fu.role(), EffectivePortRole::StaticLag { primary: Port::A });

    // Valid unicast on active port in DhcpFollowup locks PortIsolation.
    let (mut sp_iso, fxid_iso) = enter_dhcp_followup(hw);
    let ok_act = build_dhcp_offer(mac_s, SRV1_MAC, srv1, [192, 168, 10, 52], mac_s, fxid_iso);
    let _ = sp_iso.on_rx_frame(150, Port::A, &ok_act, hw);
    assert_eq!(
        sp_iso.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::PortIsolation,
        }
    );

    // Hardware breaker alerts arriving before poll() lock standby instead of promoting StaticLag.
    for (stat, bcast_bits, expected) in [
        (SMART_PLL_LOCKED | SMART_DUP_BCAST_ALERT, hw.smart_bcast, StandbyReason::DupBcast),
        (SMART_PLL_LOCKED, hw.smart_bcast | BCAST_PROBE_ECHO_LOCK, StandbyReason::LoopEcho),
        (SMART_PLL_LOCKED | SMART_SW_FLAP_ALERT, hw.smart_bcast, StandbyReason::SwFlap),
    ] {
        let (mut sp_race, fxid_race) = enter_dhcp_followup(hw);
        let hw_alert = PortHwState { smart_stat: stat, smart_bcast: bcast_bits, ..hw };
        let offer = build_dhcp_offer(mac_s, SRV1_MAC, srv1, [192, 168, 10, 52], mac_s, fxid_race);
        let _ = sp_race.on_rx_frame(150, Port::B, &offer, hw_alert);
        assert!(sp_race.breaker_locked());
        assert_eq!(
            sp_race.role(),
            EffectivePortRole::ActiveStandby {
                active: Port::A,
                reason: expected,
            }
        );
    }
}

#[test]
fn arp_filters_and_breaker_race() {
    let hw = dual_hw();
    let mac_s = slave_mac(MAC_M);
    let target = [192, 168, 10, 1];
    let garp = build_arp_reply([0xFF; 6], SRV1_MAC, target, [0xFF; 6], target);
    let bcast_to_s = build_arp_reply([0xFF; 6], SRV1_MAC, target, mac_s, [0; 4]);
    let self_sha = build_arp_reply(mac_s, MAC_M, target, mac_s, [0; 4]);
    let bad_tha = build_arp_reply(mac_s, SRV1_MAC, target, [0; 6], [0; 4]);
    let valid = build_arp_reply(mac_s, SRV1_MAC, target, mac_s, [0; 4]);

    // ArpSec ignores broadcast, gratuitous, wrong THA, and self-source replies; verifies timeout path.
    let (mut sp_ver, _) = enter_arp_sec(hw, target);
    sp_ver.on_rx_frame(710, Port::B, &garp, hw);
    sp_ver.on_rx_frame(712, Port::B, &bcast_to_s, hw);
    sp_ver.on_rx_frame(714, Port::B, &self_sha, hw);
    sp_ver.on_rx_frame(716, Port::B, &bad_tha, hw);
    assert_eq!(sp_ver.role(), EffectivePortRole::Probing { active: Port::A });
    let _ = sp_ver.poll(880, hw); // ArpActiveVerify
    sp_ver.on_rx_frame(890, Port::A, &garp, hw);
    assert_eq!(sp_ver.role(), EffectivePortRole::Probing { active: Port::A });
    sp_ver.on_rx_frame(895, Port::A, &valid, hw);
    assert_eq!(sp_ver.role(), EffectivePortRole::DaisyChainSwitch { primary: Port::A });

    // ArpActiveFollowup ignores broadcast/bad-THA replies and promotes on valid unicast.
    let (mut sp_fu, mut fpga_fu) = enter_arp_sec(hw, target);
    let mut tx_buf = [0u8; MAX_FRAME];
    sp_fu.on_rx_frame(710, Port::B, &valid, hw);
    assert_eq!(sp_fu.role(), EffectivePortRole::Probing { active: Port::A });
    drain_probes(&mut sp_fu, &mut fpga_fu, &mut tx_buf);
    sp_fu.on_rx_frame(720, Port::B, &garp, hw);
    sp_fu.on_rx_frame(722, Port::B, &bcast_to_s, hw);
    sp_fu.on_rx_frame(724, Port::B, &bad_tha, hw);
    assert_eq!(sp_fu.role(), EffectivePortRole::Probing { active: Port::A });
    sp_fu.on_rx_frame(730, Port::B, &valid, hw);
    assert_eq!(sp_fu.role(), EffectivePortRole::StaticLag { primary: Port::A });

    // ArpActiveFollowup locks standby on SMART_DUP_BCAST_ALERT race.
    let (mut sp_race, mut fpga_race) = enter_arp_sec(hw, target);
    sp_race.on_rx_frame(710, Port::B, &valid, hw);
    drain_probes(&mut sp_race, &mut fpga_race, &mut tx_buf);
    let hw_alert = PortHwState {
        smart_stat: SMART_PLL_LOCKED | SMART_DUP_BCAST_ALERT,
        ..hw
    };
    sp_race.on_rx_frame(720, Port::B, &valid, hw_alert);
    assert!(sp_race.breaker_locked());
    assert_eq!(
        sp_race.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::DupBcast,
        }
    );

    // Valid unicast reply in ArpSec arriving on active port promotes StaticLag.
    let (mut sp_act, _) = enter_arp_sec(hw, target);
    sp_act.on_rx_frame(710, Port::A, &valid, hw);
    assert_eq!(sp_act.role(), EffectivePortRole::StaticLag { primary: Port::A });
}

#[test]
fn autoip_ignores_mac_s_loopback_and_conflicts_on_peer() {
    let role = EffectivePortRole::Single(Port::A);
    let tx_cfg = DeviceConfig::DEFAULT.aes67_tx_cfg;
    let mut tx_buf = [0u8; MAX_FRAME];

    let probe_start = |fpga: &mut MockFpga, tx_buf: &mut [u8; MAX_FRAME]| {
        let mut net = NetStack::new();
        net.init(MAC_M, IpConfig::DEFAULT, 0);
        for t in [0u32, 1_500, 3_000, 4_500] {
            net.poll(t, role, &tx_cfg, [0; 8], fpga, tx_buf);
        }
        fpga.tx_sent.clear();
        net.poll(4_900, role, &tx_cfg, [0; 8], fpga, tx_buf);
        let cand = fpga
            .tx_sent
            .iter()
            .find_map(|(_, f)| extract_autoip_cand(f))
            .expect("expected first AutoIP ARP probe");
        (net, cand)
    };

    let mut fpga = MockFpga::new();
    let (mut net, cand) = probe_start(&mut fpga, &mut tx_buf);
    let mut loopback = [0u8; MAX_FRAME];
    let len = encode_arp_probe(slave_mac(MAC_M), cand, &mut loopback);
    net.on_rx_frame(5_000, Port::A, &loopback[..len], role, &mut fpga, &mut tx_buf);
    for t in [5_400u32, 5_800, 6_200] {
        net.poll(t, role, &tx_cfg, [0; 8], &mut fpga, &mut tx_buf);
    }
    assert_eq!(net.source(), IpSource::AutoIp);
    assert_eq!(net.ip(), cand);
    // Bound stack must not reply to its own looped-back MAC_S probe.
    fpga.tx_sent.clear();
    net.on_rx_frame(6_300, Port::A, &loopback[..len], role, &mut fpga, &mut tx_buf);
    assert!(fpga.tx_sent.is_empty());

    let mut fpga_peer = MockFpga::new();
    let (mut net_peer, cand_peer) = probe_start(&mut fpga_peer, &mut tx_buf);
    let mut peer_probe = [0u8; MAX_FRAME];
    let plen = encode_arp_probe(OTHER_MAC, cand_peer, &mut peer_probe);
    net_peer.on_rx_frame(5_000, Port::A, &peer_probe[..plen], role, &mut fpga_peer, &mut tx_buf);
    for t in [5_400u32, 5_800, 6_200, 6_600] {
        net_peer.poll(t, role, &tx_cfg, [0; 8], &mut fpga_peer, &mut tx_buf);
    }
    assert_eq!(net_peer.source(), IpSource::AutoIp);
    assert_ne!(net_peer.ip(), cand_peer);
}

#[test]
fn locks_survive_secondary_flap_primary_switch_and_dual_down_reset() {
    let hw_both = dual_hw();
    let hw_a = PortHwState {
        links: LinkStatus { a_up: true, b_up: false },
        smart_bcast: BCAST_ETH_SEEN_A | BCAST_BRIDGE_IDLE,
        ..hw_both
    };
    let hw_b = PortHwState {
        links: LinkStatus { a_up: false, b_up: true },
        smart_bcast: BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ..hw_both
    };
    let hw_none = PortHwState {
        links: LinkStatus { a_up: false, b_up: false },
        smart_bcast: BCAST_BRIDGE_IDLE,
        ..hw_both
    };
    let hw_dup = PortHwState {
        smart_stat: SMART_PLL_LOCKED | SMART_DUP_BCAST_ALERT,
        ..hw_both
    };
    let mac_s = slave_mac(MAC_M);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];

    // AutoSafe: secondary flap keeps ever_running; primary drop switches to B keeping lock;
    // breaker trip survives secondary flap and blocks inferred bridge upgrade; dual down resets all.
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::AutoSafe, false);
    let _ = sp.poll(100, hw_both);
    sp.mark_running();
    let _ = sp.poll(200, hw_a);
    let _ = sp.poll(300, hw_both);
    assert!(sp.ever_running());

    let _ = sp.poll(400, hw_b);
    assert_eq!(sp.role(), EffectivePortRole::Single(Port::B));
    assert!(sp.ever_running());
    let _ = sp.poll(500, hw_both);
    let _ = sp.poll(600, hw_b);
    let _ = sp.poll(700, hw_both);
    assert!(sp.ever_running());

    let _ = sp.poll(750, hw_dup);
    assert!(sp.breaker_locked());
    assert_eq!(
        sp.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::B,
            reason: StandbyReason::DupBcast,
        }
    );
    let _ = sp.poll(800, hw_b);
    let dir = sp.poll(850, hw_both);
    assert!(sp.breaker_locked());
    assert!(!dir.switch_fwd_en);
    fpga.tx_sent.clear();
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    let xid_m = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::B).then(|| parse_dhcp_discover(f)).flatten().filter(|x| x.1 == MAC_M).map(|x| x.0)
        })
        .expect("MAC_M discover on primary B");
    let xid_s = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::A).then(|| parse_dhcp_discover(f)).flatten().filter(|x| x.1 == mac_s).map(|x| x.0)
        })
        .expect("MAC_S discover on secondary A");
    let off_b = build_dhcp_offer(MAC_M, SRV1_MAC, [10, 10, 0, 1], [10, 10, 0, 50], MAC_M, xid_m);
    let off_a = build_dhcp_offer(mac_s, SRV2_MAC, [10, 20, 0, 1], [10, 20, 0, 50], mac_s, xid_s);
    let _ = sp.on_rx_frame(860, Port::B, &off_b, hw_both);
    let _ = sp.on_rx_frame(865, Port::A, &off_a, hw_both);
    assert_eq!(
        sp.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::B,
            reason: StandbyReason::UpgradeLocked,
        }
    );

    // Dual down clears locks and active_fixed so B can be elected fresh and distinct DHCPs can bridge.
    let _ = sp.poll(900, hw_none);
    assert!(!sp.ever_running());
    assert!(!sp.breaker_locked());
    let hw_fresh_b = PortHwState {
        smart_bcast: BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ..hw_both
    };
    let _ = sp.poll(1_000, hw_fresh_b);
    fpga.tx_sent.clear();
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    let fx_m = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::B).then(|| parse_dhcp_discover(f)).flatten().filter(|x| x.1 == MAC_M).map(|x| x.0)
        })
        .expect("fresh MAC_M discover on B");
    let fx_s = fpga
        .tx_sent
        .iter()
        .find_map(|(p, f)| {
            (*p == Port::A).then(|| parse_dhcp_discover(f)).flatten().filter(|x| x.1 == mac_s).map(|x| x.0)
        })
        .expect("fresh MAC_S discover on A");
    let foff_b = build_dhcp_offer(MAC_M, SRV1_MAC, [10, 10, 0, 1], [10, 10, 0, 50], MAC_M, fx_m);
    let foff_a = build_dhcp_offer(mac_s, SRV2_MAC, [10, 20, 0, 1], [10, 20, 0, 50], mac_s, fx_s);
    let _ = sp.on_rx_frame(1_010, Port::B, &foff_b, hw_fresh_b);
    let _ = sp.on_rx_frame(1_015, Port::A, &foff_a, hw_fresh_b);
    assert_eq!(sp.role(), EffectivePortRole::DaisyChainSwitch { primary: Port::B });

    // Explicit DaisyChainSwitch policy keeps breaker_locked across secondary flap and resets on dual down.
    let mut sp_sw = SmartPortManager::new();
    sp_sw.init(MAC_M, PortPolicy::DaisyChainSwitch, false);
    assert!(sp_sw.poll(100, hw_both).switch_fwd_en);
    let d_trip = sp_sw.poll(200, hw_dup);
    assert!(sp_sw.breaker_locked());
    assert!(!d_trip.switch_fwd_en);
    assert_eq!(
        sp_sw.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::DupBcast,
        }
    );
    let _ = sp_sw.poll(300, hw_a);
    let d_replug = sp_sw.poll(400, hw_both);
    assert!(sp_sw.breaker_locked());
    assert!(!d_replug.switch_fwd_en);
    assert_eq!(
        sp_sw.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::DupBcast,
        }
    );
    let _ = sp_sw.poll(500, hw_none);
    assert!(!sp_sw.breaker_locked());
    assert!(sp_sw.poll(600, hw_both).switch_fwd_en);
}

#[test]
fn autosafe_failover_while_replugged_secondary_is_still_probing() {
    for (primary, seen) in [(Port::A, BCAST_ETH_SEEN_A), (Port::B, BCAST_ETH_SEEN_B)] {
        let mut sp = SmartPortManager::new();
        sp.init(MAC_M, PortPolicy::AutoSafe, false);
        let mut hw = dual_hw();
        hw.smart_bcast = BCAST_BRIDGE_IDLE | seen;
        let first = LinkStatus { a_up: primary == Port::A, b_up: primary == Port::B };
        let second = LinkStatus { a_up: !first.a_up, b_up: !first.b_up };
        hw.links = first;
        sp.poll(100, hw);
        sp.mark_running();
        hw.links = dual_hw().links;
        sp.poll(200, hw);
        hw.links = first;
        sp.poll(300, hw);
        hw.links = dual_hw().links;
        sp.poll(400, hw);
        assert_eq!(sp.role(), EffectivePortRole::Probing { active: primary });
        hw.links = second;
        let dir = sp.poll(425, hw);
        assert_eq!(sp.role(), EffectivePortRole::Single(primary.other()));
        assert_eq!((dir.a_tx, dir.b_tx), (second.a_up, second.b_up));
        assert!(!dir.switch_fwd_en);
        // Old ETH_SEEN can remain latched while the survivor is quiet.
        hw.links = dual_hw().links;
        sp.poll(475, hw);
        assert_eq!(sp.role().primary_eth(), primary.other());
    }
}

fn build_partner_lacpdu(
    partner_sys: [u8; 6],
    key: u16,
    port_num: u16,
    state: u8,
    our_sys: [u8; 6],
    our_port: u16,
) -> Vec<u8> {
    let mut f = vec![0u8; 124];
    f[0..6].copy_from_slice(&s32_core::smart_port::LACP_DST_MAC);
    f[6..12].copy_from_slice(&partner_sys);
    f[12..14].copy_from_slice(&s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes());
    f[14] = 0x01;
    f[15] = 0x01;
    f[16] = 0x01;
    f[17] = 20;
    f[18..20].copy_from_slice(&0x8000u16.to_be_bytes());
    f[20..26].copy_from_slice(&partner_sys);
    f[26..28].copy_from_slice(&key.to_be_bytes());
    f[28..30].copy_from_slice(&0x8000u16.to_be_bytes());
    f[30..32].copy_from_slice(&port_num.to_be_bytes());
    f[32] = state;
    f[36] = 0x02;
    f[37] = 20;
    f[38..40].copy_from_slice(&0x8000u16.to_be_bytes());
    f[40..46].copy_from_slice(&our_sys);
    f[46..48].copy_from_slice(&1u16.to_be_bytes());
    f[48..50].copy_from_slice(&0x8000u16.to_be_bytes());
    f[50..52].copy_from_slice(&our_port.to_be_bytes());
    f[52] = 0x3F;
    f[56] = 0x03;
    f[57] = 16;
    f
}

#[test]
fn lacp_fixed_actor_port_and_surviving_member_keepalive() {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::AutoSafe, false);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let partner = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01];
    let mac_s = slave_mac(MAC_M);

    // Start with Port B only so active_port becomes B; Actor Port Number must still be 2 on B and 1 on A.
    let hw_b = PortHwState {
        links: LinkStatus { a_up: false, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    };
    let hw_both = dual_hw();
    let _ = sp.poll(100, hw_b);
    let _ = sp.poll(200, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    for (port, frame) in &fpga.tx_sent {
        if frame[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes() {
            let exp_port = if *port == Port::A { 1u16 } else { 2u16 };
            let exp_src = if *port == Port::A { MAC_M } else { mac_s };
            assert_eq!(&frame[6..12], &exp_src);
            assert_eq!(u16::from_be_bytes([frame[30], frame[31]]), exp_port);
        }
    }

    // Complete 2-step handshake echoing fixed Actor Port 1 (A) and 2 (B) while active_port is B.
    let p_a = build_partner_lacpdu(partner, 7, 11, 0x1F, MAC_M, 1);
    let p_b = build_partner_lacpdu(partner, 7, 12, 0x1F, MAC_M, 2);
    let _ = sp.on_rx_frame(300, Port::A, &p_a, hw_both);
    let _ = sp.on_rx_frame(300, Port::B, &p_b, hw_both);
    let _ = sp.poll(310, hw_both);
    assert_eq!(sp.role(), EffectivePortRole::Lacp { primary: Port::B });

    // Unplug Port A: surviving Port B MUST keep sending periodic LACPDUs with Sync+Collecting+Distributing.
    fpga.tx_sent.clear();
    let _ = sp.poll(400, hw_b);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    let _ = sp.poll(1_500, hw_b);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    assert!(
        fpga.tx_sent.iter().any(|(p, f)| {
            *p == Port::B
                && f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes()
                && u16::from_be_bytes([f[30], f[31]]) == 2
                && (f[32] & 0x38) == 0x38
        }),
        "expected surviving Port B periodic LACPDU with port_num=2 and Sync|Collect|Distrib"
    );
    assert!(!fpga.tx_sent.iter().any(|(p, _)| *p == Port::A));

    // Re-plug A and drop Sync on B only: role falls back to ActiveStandby(LacpLost) on surviving A,
    // B drops Sync|Collect|Distrib while confirmed A keeps them.
    let _ = sp.poll(1_600, hw_both);
    let _ = sp.on_rx_frame(1_650, Port::A, &p_a, hw_both);
    let _ = sp.on_rx_frame(1_650, Port::B, &p_b, hw_both);
    let _ = sp.poll(1_660, hw_both);
    assert_eq!(sp.role(), EffectivePortRole::Lacp { primary: Port::B });
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    let p_b_drop = build_partner_lacpdu(partner, 7, 12, 0x07, MAC_M, 2);
    let _ = sp.on_rx_frame(1_700, Port::B, &p_b_drop, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    assert_eq!(
        sp.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::LacpLost,
        }
    );
    let state_a = fpga.tx_sent.iter().find_map(|(p, f)| (*p == Port::A).then_some(f[32])).unwrap();
    let state_b = fpga.tx_sent.iter().find_map(|(p, f)| (*p == Port::B).then_some(f[32])).unwrap();
    assert_eq!(state_a & 0x38, 0x38, "surviving Port A keeps Sync|Collect|Distrib");
    assert_eq!(state_b & 0x38, 0x00, "withdrawn Port B clears Sync|Collect|Distrib");

    // Two conflicting partner switches plugged simultaneously must both stay unselected.
    let mut sp_conflict = SmartPortManager::new();
    sp_conflict.init(MAC_M, PortPolicy::Lacp, false);
    let mut fpga_c = MockFpga::new();
    let _ = sp_conflict.poll(100, hw_both);
    let sw1 = [0xAA, 0x00, 0x00, 0x00, 0x00, 0x01];
    let sw2 = [0xAA, 0x00, 0x00, 0x00, 0x00, 0x02];
    let _ = sp_conflict.on_rx_frame(150, Port::A, &build_partner_lacpdu(sw1, 7, 1, 0x1F, MAC_M, 1), hw_both);
    let _ = sp_conflict.on_rx_frame(150, Port::B, &build_partner_lacpdu(sw2, 7, 1, 0x1F, MAC_M, 2), hw_both);
    drain_probes(&mut sp_conflict, &mut fpga_c, &mut tx_buf);
    assert_ne!(sp_conflict.role(), EffectivePortRole::Lacp { primary: Port::A });
    for (_, f) in fpga_c.tx_sent.iter().filter(|(_, f)| f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes()) {
        assert_eq!(f[32] & 0x38, 0x00, "conflicting switches must not assert Sync|Collect|Distrib");
    }
}

#[test]
fn lacp_active_port_short_timeout_fails_over_to_confirmed_peer() {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::AutoSafe, false);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let partner = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x02];
    let hw_b = PortHwState {
        links: LinkStatus { a_up: false, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    };
    let hw_both = dual_hw();
    let _ = sp.poll(100, hw_b);
    let _ = sp.poll(200, hw_both);
    let p_a = build_partner_lacpdu(partner, 7, 11, 0x1F, MAC_M, 1);
    let p_b = build_partner_lacpdu(partner, 7, 12, 0x1F, MAC_M, 2);
    let _ = sp.on_rx_frame(300, Port::A, &p_a, hw_both);
    let _ = sp.on_rx_frame(300, Port::B, &p_b, hw_both);
    let _ = sp.poll(310, hw_both);
    assert_eq!(sp.role(), EffectivePortRole::Lacp { primary: Port::B });

    // Refresh only Port A so Port B hits LACP_SHORT_TIMEOUT_MS (3000 ms).
    let _ = sp.on_rx_frame(2_000, Port::A, &p_a, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    let _ = sp.poll(3_400, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    assert_eq!(
        sp.role(),
        EffectivePortRole::ActiveStandby {
            active: Port::A,
            reason: StandbyReason::LacpLost,
        }
    );
    let state_a = fpga.tx_sent.iter().find_map(|(p, f)| (*p == Port::A && f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes()).then_some(f[32])).unwrap();
    let state_b = fpga.tx_sent.iter().find_map(|(p, f)| (*p == Port::B && f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes()).then_some(f[32])).unwrap();
    assert_eq!(state_a & 0x38, 0x38, "confirmed Port A keeps Sync|Collect|Distrib");
    assert_eq!(state_b & 0x38, 0x00, "timed-out Port B clears Sync|Collect|Distrib");
}

#[test]
fn lacp_step1_handshake_survives_poll_and_replug_preserves_surviving_distrib() {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::AutoSafe, false);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let partner = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x03];
    let hw_both = dual_hw();
    let hw_b = PortHwState {
        links: LinkStatus { a_up: false, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    };
    let _ = sp.poll(1, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();

    // Partner sends step-1 SYNC|AGG (0x0F, no COLLECT yet); poll() runs before flush_tx().
    let p_a1 = build_partner_lacpdu(partner, 7, 11, 0x0F, [0; 6], 0);
    let p_b1 = build_partner_lacpdu(partner, 7, 12, 0x0F, [0; 6], 0);
    let _ = sp.on_rx_frame(100, Port::A, &p_a1, hw_both);
    let _ = sp.on_rx_frame(100, Port::B, &p_b1, hw_both);
    let _ = sp.poll(101, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    let flags: Vec<(Port, u8)> = fpga
        .tx_sent
        .iter()
        .filter(|(_, f)| f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes())
        .map(|(p, f)| (*p, f[32]))
        .collect();
    assert!(
        flags.iter().any(|(p, s)| *p == Port::A && (*s & 0x38) == 0x18)
            && flags.iter().any(|(p, s)| *p == Port::B && (*s & 0x38) == 0x18),
        "step-1 LACPDU must keep SYNC|COLLECT (0x1F) across poll(): {flags:?}"
    );

    // Complete step-2 confirmation, unplug A, then replug A with step-1 0x0F:
    // surviving confirmed Port B must NOT lose DISTRIB while A finishes step-1.
    let p_a2 = build_partner_lacpdu(partner, 7, 11, 0x1F, MAC_M, 1);
    let p_b2 = build_partner_lacpdu(partner, 7, 12, 0x1F, MAC_M, 2);
    let _ = sp.on_rx_frame(150, Port::A, &p_a2, hw_both);
    let _ = sp.on_rx_frame(150, Port::B, &p_b2, hw_both);
    let _ = sp.poll(160, hw_both);
    assert_eq!(sp.role(), EffectivePortRole::Lacp { primary: Port::A });

    let _ = sp.poll(200, hw_b);
    assert_eq!(sp.role(), EffectivePortRole::Single(Port::B));
    let _ = sp.poll(300, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    let _ = sp.on_rx_frame(350, Port::A, &p_a1, hw_both);
    let _ = sp.poll(351, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    assert!(
        fpga.tx_sent.iter().any(|(p, f)| {
            *p == Port::A
                && f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes()
                && (f[32] & 0x38) == 0x18
        }),
        "replugged Port A must advertise SYNC|COLLECT"
    );
    // Surviving Port B periodic keepalive must still advertise SYNC|COLLECT|DISTRIB.
    fpga.tx_sent.clear();
    let _ = sp.poll(1_400, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    assert!(
        fpga.tx_sent.iter().any(|(p, f)| {
            *p == Port::B
                && f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes()
                && (f[32] & 0x38) == 0x38
        }),
        "surviving Port B must keep SYNC|COLLECT|DISTRIB while Port A handshakes"
    );
}

#[test]
fn forced_lacp_policy_unplug_primary_switches_to_single_and_reaggregates() {
    let mut sp = SmartPortManager::new();
    sp.init(MAC_M, PortPolicy::Lacp, false);
    let mut fpga = MockFpga::new();
    let mut tx_buf = [0u8; MAX_FRAME];
    let partner = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x04];
    let hw_both = dual_hw();
    let hw_b = PortHwState {
        links: LinkStatus { a_up: false, b_up: true },
        smart_stat: SMART_PLL_LOCKED,
        smart_bcast: BCAST_ETH_SEEN_B | BCAST_BRIDGE_IDLE,
        ctrl_drops: 0,
    };

    let _ = sp.poll(1, hw_both);
    let p_a = build_partner_lacpdu(partner, 7, 11, 0x1F, MAC_M, 1);
    let p_b = build_partner_lacpdu(partner, 7, 12, 0x1F, MAC_M, 2);
    let _ = sp.on_rx_frame(100, Port::A, &p_a, hw_both);
    let _ = sp.on_rx_frame(100, Port::B, &p_b, hw_both);
    let _ = sp.poll(101, hw_both);
    assert_eq!(sp.role(), EffectivePortRole::Lacp { primary: Port::A });

    // Unplug primary Port A: role must immediately drop to Single(Port::B), not stay Lacp(A).
    let _ = sp.poll(110, hw_b);
    assert_eq!(sp.role(), EffectivePortRole::Single(Port::B));
    let _ = sp.on_rx_frame(2_000, Port::B, &p_b, hw_b);
    let _ = sp.on_rx_frame(4_000, Port::B, &p_b, hw_b);
    let _ = sp.poll(5_200, hw_b);
    assert_eq!(sp.role(), EffectivePortRole::Single(Port::B));

    // Re-plug Port A: immediately enqueues LACPDUs and re-aggregates with B as primary.
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    fpga.tx_sent.clear();
    let _ = sp.poll(5_300, hw_both);
    drain_probes(&mut sp, &mut fpga, &mut tx_buf);
    assert!(fpga.tx_sent.iter().any(|(p, f)| {
        *p == Port::A && f[12..14] == s32_core::smart_port::ETHERTYPE_LACP.to_be_bytes()
    }));
    let _ = sp.on_rx_frame(5_350, Port::A, &p_a, hw_both);
    let _ = sp.on_rx_frame(5_350, Port::B, &p_b, hw_both);
    let _ = sp.poll(5_360, hw_both);
    assert_eq!(sp.role(), EffectivePortRole::Lacp { primary: Port::B });
}
