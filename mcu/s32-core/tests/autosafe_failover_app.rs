//! Standalone offline `S32App`-level regression tests for AutoSafe failover,
//! delayed secondary link-up, transient dual-down, A/B symmetry, AES50 probing,
//! Clause 22 MDIO sampling order, and stream/Beacon/mute routing.
//!
//! No hardware, network, serial, USB, or ASIO access is performed.

use s32_core::app::{Board, MuteState, S32App, MDIO_STEP_MS, UNMUTE_DELAY_MS};
use s32_core::config::ClockMode;
use s32_core::fpga::{
    BeaconCfg, Port, PortMode, RegFpga, SpiBus, HW_RX_STREAMS, HW_TX_STREAMS, MAX_FRAME,
};
use s32_core::identity::DsproS32;
use s32_core::leds::{LED_OFF, LED_RED, LED_YELLOW};
use s32_core::net::IpSource;
use s32_core::preamp;
use s32_core::regs::*;
use s32_core::smart_port::{ipv4_header_checksum, slave_mac, EffectivePortRole, ETHERTYPE_IPV4};
use soundflex_protocol::eth::{encode_eth_frame, parse_eth_frame, Mac};
use soundflex_protocol::header::{
    CommonHeader, DEV_PORT_BASE, HEADER_LEN, OP_CLOCK_ANNOUNCE_MASTER, OP_DEV_CLAIM,
    OP_STREAM_ACTIVATE_CONFIG, OP_STREAM_SET_CONFIG, PROTO_VERSION, SVC_CLOCK, SVC_DEV, SVC_STREAM,
    SVC_VER_CLOCK, SVC_VER_DEV, SVC_VER_STREAM,
};

const MAC_M: Mac = Mac([0x02, 0x53, 0x11, 0x22, 0x33, 0x44]);
const CTRL_MAC: Mac = Mac([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]);
const SGS_MAC: Mac = Mac([0x00, 0x22, 0x33, 0x44, 0x55, 0x66]);
const SRV_MAC: Mac = Mac([0xAA, 0x11, 0x22, 0x33, 0x44, 0x01]);

const TX_STREAM_ID: u16 = 7;
const RX_STREAM_ID: u16 = 5;

const DHCP_CLASSIFY_TIMEOUT_MS: u32 = 600;
const AES50_QUIET_DELAY_MS: u32 = 300;
const AES50_PASSIVE_TIMEOUT_MS: u32 = 500;
const DHCP_RETRY_MS: u32 = 1_500;

struct MockBoard {
    ms: u32,
}

impl MockBoard {
    fn new(start_ms: u32) -> Self {
        Self { ms: start_ms }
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

#[derive(Clone, Copy)]
struct PhyModel {
    addr: u8,
    reg16: u16,
    live_up: bool,
    latch_low: bool,
}

impl PhyModel {
    fn new(addr: u8, live_up: bool) -> Self {
        Self {
            addr,
            reg16: 0,
            live_up,
            latch_low: !live_up,
        }
    }

    fn set_link(&mut self, up: bool) {
        if !up {
            self.live_up = false;
            self.latch_low = true;
        } else {
            self.live_up = true;
        }
    }

    fn read_reg(&mut self, reg: u8) -> u16 {
        match reg {
            1 => {
                // IEEE 802.3 BSR bit 2 is latch-low.
                let bsr = if self.live_up && !self.latch_low { 0x0004 } else { 0x0000 };
                self.latch_low = !self.live_up;
                bsr
            }
            2 => 0x0022, // KSZ8081 PHYID1
            0x16 => self.reg16,
            _ => 0,
        }
    }

    fn write_reg(&mut self, reg: u8, val: u16) {
        if reg == 0x16 {
            self.reg16 = val;
        }
    }
}

#[derive(Clone, Copy)]
enum MdioState {
    Idle,
    Header { bits: u16, count: u8 },
    ReadTa { shift: u16 },
    ReadData { shift: u16, bits_left: u8 },
    ReadIdle,
    WriteTa { phy: u8, reg: u8, bits_left: u8 },
    WriteData { phy: u8, reg: u8, shift: u16, bits_left: u8 },
}

#[derive(Clone, Copy)]
struct TxSlotSnap {
    enable: bool,
    port: Port,
    dst_stream_id: u16,
}

impl TxSlotSnap {
    const EMPTY: Self = Self {
        enable: false,
        port: Port::A,
        dst_stream_id: 0,
    };
}

#[derive(Clone, Copy)]
struct RxSlotSnap {
    enable: bool,
    stream_id: u16,
}

impl RxSlotSnap {
    const EMPTY: Self = Self {
        enable: false,
        stream_id: 0,
    };
}

struct MockSpiBus {
    tick: u64,
    st: u32,
    ctrl: u32,
    tri_ctrl: u32,
    smart_stat: u32,
    smart_bcast: u32,
    ctrl_drops: u32,
    clear_eth_seen_on_w1c: bool,
    smart_clrs: Vec<u32>,

    beacon_trans_state: u32,
    beacon_trans_value: u32,
    beacon_trans_dirty: bool,
    beacon_log: Vec<BeaconCfg>,

    active_bank: usize,
    tx_banks: [[TxSlotSnap; HW_TX_STREAMS]; 2],
    rx_banks: [[RxSlotSnap; HW_RX_STREAMS]; 2],
    shadow_token: u32,
    active_token: u32,
    armed_at_st: Option<u32>,
    swap_count: u32,
    shadow_overwritten_while_armed: bool,

    rx_queue: Vec<(Port, u64, Vec<u8>)>,
    tx_staging: [u8; MAX_FRAME],
    tx_sent: Vec<(Port, Vec<u8>)>,

    phys: [PhyModel; 2],
    mdio_state: MdioState,
    mdio_prev_mdc: bool,
    mdio_out_bit: bool,
    mdio_log: Vec<(u8, u8, u16)>,
    poll_bsr_reads: usize,
}

impl MockSpiBus {
    fn new(a_up: bool, b_up: bool) -> Self {
        Self {
            tick: 49_152_000,
            st: 1_000,
            ctrl: CTRL_A_TX | CTRL_A_RX,
            tri_ctrl: 0,
            smart_stat: SMART_PLL_LOCKED,
            smart_bcast: BCAST_BRIDGE_IDLE,
            ctrl_drops: 0,
            clear_eth_seen_on_w1c: true,
            smart_clrs: Vec::new(),
            beacon_trans_state: 0,
            beacon_trans_value: 0,
            beacon_trans_dirty: false,
            beacon_log: Vec::new(),
            active_bank: 0,
            tx_banks: [[TxSlotSnap::EMPTY; HW_TX_STREAMS]; 2],
            rx_banks: [[RxSlotSnap::EMPTY; HW_RX_STREAMS]; 2],
            shadow_token: 0,
            active_token: 0,
            armed_at_st: None,
            swap_count: 0,
            shadow_overwritten_while_armed: false,
            rx_queue: Vec::new(),
            tx_staging: [0; MAX_FRAME],
            tx_sent: Vec::new(),
            phys: [PhyModel::new(0, a_up), PhyModel::new(1, b_up)],
            mdio_state: MdioState::Idle,
            mdio_prev_mdc: false,
            mdio_out_bit: true,
            mdio_log: Vec::new(),
            poll_bsr_reads: 0,
        }
    }

    fn set_link(&mut self, port: Port, up: bool) {
        self.phys[port as usize].set_link(up);
    }

    fn push_rx(&mut self, port: Port, frame: Vec<u8>) {
        self.rx_queue.push((port, self.tick, frame));
    }

    fn commit_armed_swap(&mut self) {
        if self.armed_at_st.take().is_some() {
            self.active_bank = 1 - self.active_bank;
            self.active_token = self.shadow_token;
            self.swap_count += 1;
        }
    }

    fn advance_ms(&mut self, ms: u32, auto_commit: bool) {
        self.tick = self.tick.wrapping_add(u64::from(ms) * 49_152);
        self.st = self.st.wrapping_add(ms * 48);
        if auto_commit {
            if let Some(at) = self.armed_at_st {
                if self.st.wrapping_sub(at) < 0x8000_0000 {
                    self.commit_armed_swap();
                }
            }
        }
    }

    fn port_enables(&self) -> (bool, bool, bool, bool) {
        (
            (self.ctrl & CTRL_A_TX) != 0,
            (self.ctrl & CTRL_B_TX) != 0,
            (self.ctrl & CTRL_A_RX) != 0,
            (self.ctrl & CTRL_B_RX) != 0,
        )
    }

    fn beacon_cfg(&self) -> BeaconCfg {
        BeaconCfg {
            enable: (self.ctrl & CTRL_BEACON_EN) != 0,
            vlan: (self.ctrl & CTRL_BEACON_VLAN) != 0,
            port: if (self.ctrl & CTRL_BEACON_PORT_B) != 0 { Port::B } else { Port::A },
            transition_state: self.beacon_trans_state,
            transition_value: self.beacon_trans_value,
        }
    }

    fn active_tx_port(&self, stream_id: u16) -> Option<Port> {
        self.tx_banks[self.active_bank]
            .iter()
            .find(|s| s.enable && s.dst_stream_id == stream_id)
            .map(|s| s.port)
    }

    fn active_rx_enabled(&self, stream_id: u16) -> bool {
        self.rx_banks[self.active_bank]
            .iter()
            .any(|s| s.enable && s.stream_id == stream_id)
    }

    fn mdio_read_phy(&mut self, phy: u8, reg: u8) -> u16 {
        let Some(model) = self.phys.iter_mut().find(|p| p.addr == phy) else {
            return 0xFFFF;
        };
        let val = model.read_reg(reg);
        if reg == 1 {
            self.poll_bsr_reads += 1;
        }
        self.mdio_log.push((phy, reg, val));
        val
    }

    fn mdio_write_phy(&mut self, phy: u8, reg: u8, val: u16) {
        if let Some(model) = self.phys.iter_mut().find(|p| p.addr == phy) {
            model.write_reg(reg, val);
        }
    }

    fn step_mdio(&mut self, val: u32) {
        let mdc = (val & 1) != 0;
        let out = (val & 2) != 0;
        let oe = (val & 4) != 0;
        let rising = !self.mdio_prev_mdc && mdc;
        self.mdio_prev_mdc = mdc;
        if !rising {
            return;
        }
        match self.mdio_state {
            MdioState::Idle => {
                if oe && !out {
                    self.mdio_state = MdioState::Header { bits: 0, count: 1 };
                }
            }
            MdioState::Header { bits, count } => {
                if !oe {
                    self.mdio_state = MdioState::Idle;
                    return;
                }
                let next = (bits << 1) | u16::from(out);
                let n = count + 1;
                if n == 14 {
                    let st = (next >> 12) & 0x3;
                    let op = (next >> 10) & 0x3;
                    let phy = ((next >> 5) & 0x1F) as u8;
                    let reg = (next & 0x1F) as u8;
                    if st == 1 && op == 2 {
                        let data = self.mdio_read_phy(phy, reg);
                        self.mdio_out_bit = false;
                        self.mdio_state = MdioState::ReadTa { shift: data };
                    } else if st == 1 && op == 1 {
                        self.mdio_state = MdioState::WriteTa { phy, reg, bits_left: 2 };
                    } else {
                        self.mdio_state = MdioState::Idle;
                    }
                } else {
                    self.mdio_state = MdioState::Header { bits: next, count: n };
                }
            }
            MdioState::ReadTa { shift } => {
                // First mdio_bit_in() is turnaround; data MSB is sampled on the next rising edge.
                self.mdio_out_bit = false;
                self.mdio_state = MdioState::ReadData { shift, bits_left: 16 };
            }
            MdioState::ReadData { shift, bits_left } => {
                self.mdio_out_bit = (shift & 0x8000) != 0;
                if bits_left == 1 {
                    self.mdio_state = MdioState::ReadIdle;
                } else {
                    self.mdio_state = MdioState::ReadData {
                        shift: shift << 1,
                        bits_left: bits_left - 1,
                    };
                }
            }
            MdioState::ReadIdle => {
                self.mdio_out_bit = true;
                self.mdio_state = MdioState::Idle;
            }
            MdioState::WriteTa { phy, reg, bits_left } => {
                if !oe {
                    self.mdio_state = MdioState::Idle;
                } else if bits_left == 1 {
                    self.mdio_state = MdioState::WriteData {
                        phy,
                        reg,
                        shift: 0,
                        bits_left: 16,
                    };
                } else {
                    self.mdio_state = MdioState::WriteTa {
                        phy,
                        reg,
                        bits_left: bits_left - 1,
                    };
                }
            }
            MdioState::WriteData { phy, reg, shift, bits_left } => {
                if !oe {
                    self.mdio_state = MdioState::Idle;
                    return;
                }
                let next = (shift << 1) | u16::from(out);
                if bits_left == 1 {
                    self.mdio_write_phy(phy, reg, next);
                    self.mdio_state = MdioState::Idle;
                } else {
                    self.mdio_state = MdioState::WriteData {
                        phy,
                        reg,
                        shift: next,
                        bits_left: bits_left - 1,
                    };
                }
            }
        }
    }
}

impl SpiBus for MockSpiBus {
    fn read32(&mut self, addr: u16) -> u32 {
        match addr {
            REG_ID => REG_ID_MAGIC,
            REG_CAP_ID => REG_CAP_TRI_V1,
            REG_CTRL => self.ctrl | CTRL_STAT_CS2000_DONE | CTRL_STAT_PLL_LOCK,
            REG_ST_NOW => self.st,
            REG_PHY_MDIO => u32::from(self.mdio_out_bit) << 4,
            REG_TX_CTRL => 0,
            REG_ACT_CTRL => {
                u32::from(self.armed_at_st.is_some())
                    | ((self.active_bank as u32) << 1)
                    | (self.swap_count << 16)
            }
            REG_ACTIVE_TOKEN => self.active_token,
            REG_CNT_CTRL_DROP => self.ctrl_drops,
            REG_TRI_CTRL => self.tri_ctrl,
            REG_SMART_STAT => self.smart_stat,
            REG_SMART_BCAST => self.smart_bcast,
            REG_GAIN_EXEC => 0,
            REG_PORT_ACT => 0,
            REG_AES50_FEC_CNT | REG_AES50_ERR_CNT | REG_AES50_AUX_RX => 0,
            _ => 0,
        }
    }

    fn write32(&mut self, addr: u16, val: u32) {
        match addr {
            REG_CTRL => {
                self.ctrl = val;
                if self.beacon_trans_dirty {
                    self.beacon_trans_dirty = false;
                    self.beacon_log.push(self.beacon_cfg());
                }
            }
            REG_SHADOW_TOKEN => {
                if self.armed_at_st.is_some() {
                    self.shadow_overwritten_while_armed = true;
                }
                self.shadow_token = val;
            }
            REG_ACT_CTRL => {
                if (val & ACT_CTRL_SWAP_NOW) != 0 {
                    self.active_bank = 1 - self.active_bank;
                    self.active_token = self.shadow_token;
                    self.swap_count += 1;
                }
            }
            REG_PHY_MDIO => self.step_mdio(val),
            REG_RX_CTRL => {
                if val == 1 && !self.rx_queue.is_empty() {
                    self.rx_queue.remove(0);
                }
            }
            REG_TX_CTRL => {
                let len = (val & 0x7FF) as usize;
                let port = if (val & TX_CTRL_PORT_B) != 0 { Port::B } else { Port::A };
                let n = len.min(self.tx_staging.len());
                self.tx_sent.push((port, self.tx_staging[..n].to_vec()));
            }
            REG_TRI_CTRL => {
                self.tri_ctrl = val & !TRI_RING_CLR_REQ;
            }
            REG_SMART_CLR => {
                self.smart_clrs.push(val);
                if (val & SMART_CLR_DUP_BCAST) != 0 {
                    self.smart_stat &= !SMART_DUP_BCAST_ALERT;
                }
                if (val & SMART_CLR_SW_FLAP) != 0 {
                    self.smart_stat &= !SMART_SW_FLAP_ALERT;
                }
                if (val & SMART_CLR_PROBE_ECHO) != 0 {
                    self.smart_bcast &= !BCAST_PROBE_ECHO_LOCK;
                }
                if (val & SMART_CLR_PLL_UNLOCK) != 0 {
                    self.smart_bcast &= !BCAST_PLL_UNLOCK_STICKY;
                }
                if self.clear_eth_seen_on_w1c && (val & SMART_CLR_ETH_SEEN_A) != 0 {
                    self.smart_bcast &= !BCAST_ETH_SEEN_A;
                }
                if self.clear_eth_seen_on_w1c && (val & SMART_CLR_ETH_SEEN_B) != 0 {
                    self.smart_bcast &= !BCAST_ETH_SEEN_B;
                }
                if (val & SMART_CLR_A50_CAND) != 0 {
                    self.smart_bcast &= !(BCAST_A50_CAND_A | BCAST_A50_CAND_B);
                }
            }
            _ => {}
        }
    }

    fn read_words(&mut self, start_addr: u16, out: &mut [u32]) {
        match start_addr {
            REG_TICK_LO => {
                if !out.is_empty() {
                    out[0] = self.tick as u32;
                }
                if out.len() >= 2 {
                    out[1] = (self.tick >> 32) as u32;
                }
                if out.len() >= 3 {
                    out[2] = self.st;
                }
            }
            REG_RX_CTRL => {
                out.fill(0);
                if let Some((port, ts, frame)) = self.rx_queue.first() {
                    let fill = self.rx_queue.len().min(15) as u32;
                    let hdr0 = (fill << 12) | ((*port as u32) << 11) | (frame.len() as u32 & 0x7FF);
                    if !out.is_empty() {
                        out[0] = hdr0;
                    }
                    if out.len() >= 2 {
                        out[1] = *ts as u32;
                    }
                    if out.len() >= 3 {
                        out[2] = (*ts >> 32) as u32;
                    }
                }
            }
            _ => out.fill(0),
        }
    }

    fn write_words(&mut self, start_addr: u16, data: &[u32]) {
        match start_addr {
            REG_ST_LOAD_TLO if data.len() >= 3 => {
                self.st = data[2];
            }
            REG_BEACON_TRANS if data.len() >= 2 => {
                self.beacon_trans_state = data[0];
                self.beacon_trans_value = data[1];
                self.beacon_trans_dirty = true;
            }
            REG_ACT_ST if data.len() >= 2 => {
                if (data[1] & ACT_CTRL_ARM) != 0 {
                    self.armed_at_st = Some(data[0]);
                }
            }
            addr if (REG_TX_TABLE_BASE..REG_RX_TABLE_BASE).contains(&addr)
                && (addr - REG_TX_TABLE_BASE) % 16 == 0
                && data.len() >= 3 =>
            {
                if self.armed_at_st.is_some() {
                    self.shadow_overwritten_while_armed = true;
                }
                let slot = ((addr - REG_TX_TABLE_BASE) / 16) as usize;
                let sb = 1 - self.active_bank;
                self.tx_banks[sb][slot] = TxSlotSnap {
                    enable: (data[0] & 1) != 0,
                    port: if (data[0] & 2) != 0 { Port::B } else { Port::A },
                    dst_stream_id: (data[2] & 0xFFFF) as u16,
                };
            }
            addr if (REG_RX_TABLE_BASE..REG_METER_BASE).contains(&addr)
                && (addr - REG_RX_TABLE_BASE) % 16 == 0
                && data.len() >= 3 =>
            {
                if self.armed_at_st.is_some() {
                    self.shadow_overwritten_while_armed = true;
                }
                let slot = ((addr - REG_RX_TABLE_BASE) / 16) as usize;
                let sb = 1 - self.active_bank;
                self.rx_banks[sb][slot] = RxSlotSnap {
                    enable: (data[0] & 1) != 0,
                    stream_id: (data[2] & 0xFFFF) as u16,
                };
            }
            _ => {}
        }
    }

    fn read_bytes(&mut self, start_addr: u16, out: &mut [u8]) {
        if start_addr == REG_RX_WIN_BASE {
            if let Some((_, _, frame)) = self.rx_queue.first() {
                let n = out.len().min(frame.len());
                out[..n].copy_from_slice(&frame[..n]);
            }
        }
    }

    fn write_bytes(&mut self, start_addr: u16, data: &[u8]) {
        if start_addr == REG_TX_WIN_BASE {
            let n = data.len().min(self.tx_staging.len());
            self.tx_staging[..n].copy_from_slice(&data[..n]);
        }
    }
}

fn eth_seen_bit(port: Port) -> u32 {
    match port {
        Port::A => BCAST_ETH_SEEN_A,
        Port::B => BCAST_ETH_SEEN_B,
    }
}

fn clear_eth_seen_bit(port: Port) -> u32 {
    match port {
        Port::A => SMART_CLR_ETH_SEEN_A,
        Port::B => SMART_CLR_ETH_SEEN_B,
    }
}

fn sg_mask_bit(port: Port) -> u32 {
    match port {
        Port::A => TRI_SG_RX_MASK_A,
        Port::B => TRI_SG_RX_MASK_B,
    }
}

fn probe_clk_bit(port: Port) -> u32 {
    match port {
        Port::A => TRI_A50A_PROBE_CLK_EN,
        Port::B => TRI_A50B_PROBE_CLK_EN,
    }
}

fn a50_clk2_echo_bit(port: Port) -> u32 {
    match port {
        Port::A => BCAST_A50A_CLK2_48K,
        Port::B => BCAST_A50B_CLK2_48K,
    }
}

fn led_color(mask: u32, port: Port) -> u8 {
    match port {
        Port::A => (mask & 0b11) as u8,
        Port::B => ((mask >> 2) & 0b11) as u8,
    }
}

fn expected_port_mode(primary: Port) -> PortMode {
    match primary {
        Port::A => PortMode::SingleA,
        Port::B => PortMode::SingleB,
    }
}

fn expected_enables(active: Port) -> (bool, bool, bool, bool) {
    (
        active == Port::A,
        active == Port::B,
        active == Port::A,
        active == Port::B,
    )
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

fn build_tx_rx_stream_config(token: u32) -> Vec<u8> {
    let mut b = Vec::new();
    b.extend_from_slice(&1u32.to_le_bytes());
    b.extend_from_slice(&token.to_le_bytes());
    b.extend_from_slice(&48_000u32.to_le_bytes());
    b.extend_from_slice(&MAC_M.0);
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&[0x33u8; 16]);
    b.extend_from_slice(&1u32.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes()); // tx_count
    b.extend_from_slice(&1u16.to_le_bytes()); // rx_count

    // TX[0]: id=7, fpp=16, 2 ch
    b.extend_from_slice(&SGS_MAC.0);
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&TX_STREAM_ID.to_le_bytes());
    b.extend_from_slice(&4u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(&32u16.to_le_bytes());
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&0u16.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());

    // RX[0]: id=5, fpp=16, latency=48, 2 ch
    b.extend_from_slice(&SGS_MAC.0);
    b.extend_from_slice(&RX_STREAM_ID.to_le_bytes());
    b.extend_from_slice(&4u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(&48u16.to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    for (stream_ch, local_ch) in [(0x0F00u16, 0u16), (0x0F01u16, 1u16)] {
        b.extend_from_slice(&stream_ch.to_le_bytes());
        b.extend_from_slice(&local_ch.to_le_bytes());
    }
    b
}

fn build_activate_body(token: u32) -> [u8; 6] {
    let mut b = [0u8; 6];
    b[0..4].copy_from_slice(&token.to_le_bytes());
    b
}

fn last_activate_reply_st(tx_sent: &[(Port, Vec<u8>)]) -> u32 {
    tx_sent
        .iter()
        .rev()
        .filter_map(|(_, f)| parse_eth_frame(f))
        .filter_map(|e| {
            let h = CommonHeader::decode(e.payload)?;
            (h.is_reply() && h.opcode == OP_STREAM_ACTIVATE_CONFIG).then(|| {
                u32::from_le_bytes(e.payload[HEADER_LEN + 4..HEADER_LEN + 8].try_into().unwrap())
            })
        })
        .next()
        .expect("ACTIVATE reply sample time")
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

fn step_poll(
    app: &mut S32App,
    fpga: &mut RegFpga<MockSpiBus>,
    board: &mut MockBoard,
    dt_ms: u32,
    auto_commit: bool,
) {
    board.ms = board.ms.wrapping_add(dt_ms);
    fpga.bus.advance_ms(dt_ms, auto_commit);
    app.poll(fpga, board);
}

fn pump_ms(
    app: &mut S32App,
    fpga: &mut RegFpga<MockSpiBus>,
    board: &mut MockBoard,
    total_ms: u32,
    slice_ms: u32,
    auto_commit: bool,
) {
    let mut rem = total_ms;
    while rem > 0 {
        let dt = rem.min(slice_ms);
        step_poll(app, fpga, board, dt, auto_commit);
        rem -= dt;
    }
}

fn align_mdio_step(
    app: &mut S32App,
    fpga: &mut RegFpga<MockSpiBus>,
    board: &mut MockBoard,
    target_step: usize,
) {
    for _ in 0..8 {
        if (fpga.bus.poll_bsr_reads & 3) == (target_step & 3) {
            return;
        }
        step_poll(app, fpga, board, MDIO_STEP_MS, true);
    }
    panic!("failed to align mdio_step to {target_step}");
}

fn wait_for_role(
    app: &mut S32App,
    fpga: &mut RegFpga<MockSpiBus>,
    board: &mut MockBoard,
    want: EffectivePortRole,
    max_steps: usize,
    auto_commit: bool,
) {
    for _ in 0..max_steps {
        step_poll(app, fpga, board, MDIO_STEP_MS, auto_commit);
        if app.port_role() == want {
            return;
        }
    }
    panic!("timed out waiting for role {want:?}, got {:?}", app.port_role());
}

fn build_tri_fpga(a_up: bool, b_up: bool) -> RegFpga<MockSpiBus> {
    let mut fpga = RegFpga::new(MockSpiBus::new(a_up, b_up));
    assert!(fpga.probe());
    assert!(fpga.tri_capable());
    fpga.scan_phys();
    fpga
}

fn setup_playing_master(primary: Port) -> (S32App, RegFpga<MockSpiBus>, MockBoard) {
    let mut fpga = build_tri_fpga(primary == Port::A, primary == Port::B);
    fpga.bus.smart_bcast = BCAST_BRIDGE_IDLE | eth_seen_bit(primary);
    let mut board = MockBoard::new(100);
    let mut app = S32App::new_const();
    app.init(DsproS32::new(MAC_M), MAC_M, &mut fpga, &mut board);
    fpga.bus.poll_bsr_reads = 0;
    fpga.bus.mdio_log.clear();

    // Keep AutoSafe + SoundGrid; Internal clock isolates S32App mute/Beacon/stream routing
    // from external soundflex-protocol MasterLost timers.
    let mut cfg = *app.config();
    cfg.clock_mode = ClockMode::Internal;
    app.set_device_config(cfg, &mut fpga, &mut board).unwrap();

    // First poll settles SmartPort role (important when primary == Port::B) and starts last_link_ms.
    app.poll(&mut fpga, &mut board);
    assert_eq!(app.port_role(), EffectivePortRole::Single(primary));

    fpga.bus.push_rx(
        primary,
        make_sg_frame(CTRL_MAC, MAC_M, ctrl_hdr(SVC_DEV, SVC_VER_DEV, OP_DEV_CLAIM, 1), &[]),
    );
    fpga.bus.push_rx(
        primary,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_CLOCK, SVC_VER_CLOCK, OP_CLOCK_ANNOUNCE_MASTER, 2),
            &build_clock_cmd(MAC_M, 48_000),
        ),
    );
    fpga.bus.push_rx(
        primary,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 3),
            &build_tx_rx_stream_config(100),
        ),
    );
    fpga.bus.push_rx(
        primary,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 4),
            &build_activate_body(100),
        ),
    );
    step_poll(&mut app, &mut fpga, &mut board, 10, true);
    pump_ms(&mut app, &mut fpga, &mut board, 1_000, 10, true);

    assert_eq!(app.port_role(), EffectivePortRole::Single(primary));
    assert_eq!(app.port_mode(), expected_port_mode(primary));
    assert_eq!(app.mute_state(), MuteState::Running);
    assert!(app.smart_port.ever_running());
    assert_eq!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);
    assert_eq!(fpga.bus.active_token, 100);
    assert!(fpga.bus.beacon_cfg().enable);
    assert_eq!(fpga.bus.beacon_cfg().port, primary);
    assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(primary));
    assert!(fpga.bus.active_rx_enabled(RX_STREAM_ID));
    assert_eq!(fpga.bus.port_enables(), expected_enables(primary));
    (app, fpga, board)
}

#[test]
fn app_autosafe_failover_mid_dhcp_dual_probe_both_directions() {
    for primary in [Port::A, Port::B] {
        let sec = primary.other();
        let (mut app, mut fpga, mut board) = setup_playing_master(primary);
        fpga.bus.clear_eth_seen_on_w1c = false;
        fpga.bus.smart_clrs.clear();
        fpga.bus.tx_sent.clear();

        // Replug secondary while primary carries playback; secondary has ETH_SEEN and is not red yet.
        fpga.bus.smart_bcast |= eth_seen_bit(sec);
        fpga.bus.set_link(sec, true);
        wait_for_role(
            &mut app,
            &mut fpga,
            &mut board,
            EffectivePortRole::Probing { active: primary },
            6,
            true,
        );
        // Probing { active: Port::B } maps to PortMode::SingleB.
        assert_eq!(app.port_mode(), expected_port_mode(primary));
        assert_eq!(fpga.bus.tri_ctrl & TRI_SWITCH_FWD_EN, 0);
        let leds_probe = app.poll_status_leds(board.ms, &mut fpga);
        assert_eq!(led_color(leds_probe, sec), LED_YELLOW);
        assert_eq!(led_color(leds_probe, primary), LED_YELLOW);

        // Drain queued probes (2 LACP + MAC_M DHCP Discover + MAC_S DHCP Discover).
        pump_ms(&mut app, &mut fpga, &mut board, 40, 10, true);
        assert!(fpga.bus.tx_sent.iter().any(|(p, f)| {
            *p == primary && parse_dhcp_discover(f).is_some_and(|(_, ch)| ch == MAC_M.0)
        }));
        assert!(fpga.bus.tx_sent.iter().any(|(p, f)| {
            *p == sec && parse_dhcp_discover(f).is_some_and(|(_, ch)| ch == slave_mac(MAC_M.0))
        }));

        // Drop primary before secondary turns red; never restore primary.
        // Keep stale ETH_SEEN(primary) latched to verify active_fixed retains the survivor.
        fpga.bus.set_link(primary, false);
        wait_for_role(
            &mut app,
            &mut fpga,
            &mut board,
            EffectivePortRole::Single(sec),
            6,
            true,
        );

        assert_eq!(app.port_mode(), expected_port_mode(sec));
        assert!(app.smart_port.ever_running());
        assert!(
            fpga.bus
                .smart_clrs
                .iter()
                .any(|m| (m & clear_eth_seen_bit(primary)) != 0)
        );
        assert_eq!(fpga.bus.port_enables(), expected_enables(sec));
        assert_eq!(
            fpga.bus.tri_ctrl & (TRI_SG_RX_MASK_A | TRI_SG_RX_MASK_B),
            sg_mask_bit(primary)
        );
        assert_eq!(fpga.bus.tri_ctrl & TRI_SWITCH_FWD_EN, 0);
        assert!(fpga.bus.beacon_cfg().enable);
        assert_eq!(fpga.bus.beacon_cfg().port, sec);
        assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(sec));
        assert!(fpga.bus.active_rx_enabled(RX_STREAM_ID));
        assert_eq!(app.mute_state(), MuteState::Running);
        assert_eq!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);

        let leds_after = app.poll_status_leds(board.ms, &mut fpga);
        assert_eq!(led_color(leds_after, primary), LED_OFF);
        assert_eq!(led_color(leds_after, sec), LED_YELLOW);

        // NetStack MAC_M DHCP Discover must not stay suppressed after SmartPort aborts probing.
        let tx_before = fpga.bus.tx_sent.len();
        pump_ms(&mut app, &mut fpga, &mut board, DHCP_RETRY_MS + 100, 25, true);
        assert_eq!(app.net.source(), IpSource::Unbound);
        assert!(fpga.bus.tx_sent[tx_before..].iter().any(|(p, f)| {
            *p == sec && parse_dhcp_discover(f).is_some_and(|(_, ch)| ch == MAC_M.0)
        }));
    }
}

#[test]
fn app_autosafe_failover_mid_dhcp_followup_preserves_breaker_lock_both_directions() {
    for primary in [Port::A, Port::B] {
        let sec = primary.other();
        let (mut app, mut fpga, mut board) = setup_playing_master(primary);
        fpga.bus.smart_clrs.clear();
        fpga.bus.tx_sent.clear();

        fpga.bus.smart_bcast |= eth_seen_bit(sec);
        fpga.bus.set_link(sec, true);
        wait_for_role(
            &mut app,
            &mut fpga,
            &mut board,
            EffectivePortRole::Probing { active: primary },
            6,
            true,
        );
        pump_ms(&mut app, &mut fpga, &mut board, 40, 10, true);

        let mac_s = slave_mac(MAC_M.0);
        let xid_m = fpga
            .bus
            .tx_sent
            .iter()
            .find_map(|(p, f)| {
                (*p == primary)
                    .then(|| parse_dhcp_discover(f))
                    .flatten()
                    .filter(|(_, ch)| *ch == MAC_M.0)
                    .map(|(xid, _)| xid)
            })
            .expect("MAC_M DHCP Discover on primary");
        let xid_s = fpga
            .bus
            .tx_sent
            .iter()
            .find_map(|(p, f)| {
                (*p == sec)
                    .then(|| parse_dhcp_discover(f))
                    .flatten()
                    .filter(|(_, ch)| *ch == mac_s)
                    .map(|(xid, _)| xid)
            })
            .expect("MAC_S DHCP Discover on secondary");

        // Same DHCP server answers both ports -> enters DhcpFollowup (still Probing, sec LED yellow).
        let srv_ip = [192, 168, 10, 1];
        fpga.bus.push_rx(
            primary,
            build_dhcp_offer(MAC_M.0, SRV_MAC.0, srv_ip, [192, 168, 10, 50], MAC_M.0, xid_m),
        );
        fpga.bus.push_rx(
            sec,
            build_dhcp_offer(mac_s, SRV_MAC.0, srv_ip, [192, 168, 10, 51], mac_s, xid_s),
        );
        step_poll(&mut app, &mut fpga, &mut board, 10, true);
        assert_eq!(
            app.port_role(),
            EffectivePortRole::Probing { active: primary }
        );
        assert_eq!(led_color(app.poll_status_leds(board.ms, &mut fpga), sec), LED_YELLOW);

        // Align right before primary's live BSR read so drop + breaker alert land on the same poll.
        let primary_live_step = if primary == Port::A { 1 } else { 3 };
        align_mdio_step(&mut app, &mut fpga, &mut board, primary_live_step);
        fpga.bus.set_link(primary, false);
        fpga.bus.smart_stat |= SMART_DUP_BCAST_ALERT;
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);

        // single-port failover retains ever_running and breaker_locked.
        assert_eq!(app.port_role(), EffectivePortRole::Single(sec));
        assert!(app.smart_port.ever_running());
        assert!(app.smart_port.breaker_locked());
        assert!(fpga.bus.smart_clrs.iter().any(|m| (m & SMART_CLR_DUP_BCAST) != 0));
        assert!(
            fpga.bus
                .smart_clrs
                .iter()
                .any(|m| (m & clear_eth_seen_bit(primary)) != 0)
        );
        assert_eq!(fpga.bus.port_enables(), expected_enables(sec));
        assert_eq!(
            fpga.bus.tri_ctrl & (TRI_SG_RX_MASK_A | TRI_SG_RX_MASK_B),
            sg_mask_bit(primary)
        );
        assert_eq!(fpga.bus.beacon_cfg().port, sec);
        assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(sec));
    }
}

#[test]
fn app_autosafe_delayed_secondary_link_and_dual_down_transition_both_directions() {
    for primary in [Port::A, Port::B] {
        let sec = primary.other();
        let (mut app, mut fpga, mut board) = setup_playing_master(primary);
        fpga.bus.smart_clrs.clear();

        // Primary drops while replugged secondary is still negotiating (physically down).
        let primary_live_step = if primary == Port::A { 1 } else { 3 };
        align_mdio_step(&mut app, &mut fpga, &mut board, primary_live_step);
        fpga.bus.set_link(primary, false);
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);

        // With both links down, clear the locks and select Single(Port::A)
        // in both directions (forward A->B points to dead A until B links up).
        assert!(!app.smart_port.ever_running());
        assert!(!app.smart_port.breaker_locked());
        assert!(fpga.bus.smart_clrs.iter().any(|m| {
            (m & (SMART_CLR_ETH_SEEN_A | SMART_CLR_ETH_SEEN_B))
                == (SMART_CLR_ETH_SEEN_A | SMART_CLR_ETH_SEEN_B)
        }));
        assert_eq!(app.port_role(), EffectivePortRole::Single(Port::A));
        assert_eq!(fpga.bus.beacon_cfg().port, Port::A);
        assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(Port::A));

        // Hold dual-down for 600 ms (no assumption primary returns), then let secondary link up.
        pump_ms(&mut app, &mut fpga, &mut board, DHCP_CLASSIFY_TIMEOUT_MS, MDIO_STEP_MS, true);
        let sec_dummy_step = if sec == Port::A { 0 } else { 2 };
        align_mdio_step(&mut app, &mut fpga, &mut board, sec_dummy_step);
        fpga.bus.smart_bcast = BCAST_BRIDGE_IDLE | eth_seen_bit(sec);
        fpga.bus.set_link(sec, true);
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true); // dummy clears latch-low
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true); // live samples sec up
        assert_eq!(app.port_role(), EffectivePortRole::Single(sec));

        assert_eq!(app.port_mode(), expected_port_mode(sec));
        assert_eq!(fpga.bus.port_enables(), expected_enables(sec));
        assert_eq!(
            fpga.bus.tri_ctrl & (TRI_SG_RX_MASK_A | TRI_SG_RX_MASK_B),
            sg_mask_bit(primary)
        );
        assert_eq!(fpga.bus.beacon_cfg().port, sec);
        assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(sec));
        assert!(fpga.bus.active_rx_enabled(RX_STREAM_ID));
        let leds = app.poll_status_leds(board.ms, &mut fpga);
        assert_eq!(led_color(leds, primary), LED_OFF);
        assert_eq!(led_color(leds, sec), LED_YELLOW);

        // Running persisted through the gap and must protect the recovered link.
        assert_eq!(app.mute_state(), MuteState::Running);
        assert!(app.smart_port.ever_running());
    }
}

#[test]
fn app_autosafe_mdio_sampling_order_and_latch_low_asymmetry() {
    // 1. scan_phys disables KSZ8081 broadcast-addr-0 on non-zero PHY 1 and polls A then B.
    let mut fpga = build_tri_fpga(true, false);
    assert_eq!(fpga.bus.phys[1].reg16, 1 << 9);
    let init_bsr: Vec<(u8, u8)> = fpga
        .bus
        .mdio_log
        .iter()
        .filter(|&&(_, reg, _)| reg == 1)
        .map(|&(phy, reg, _)| (phy, reg))
        .collect();
    assert_eq!(init_bsr, vec![(0, 1), (0, 1), (1, 1), (1, 1)]);

    // 2. Forward A->B: align right before step 1 (A live). Even if B is physically up when A drops,
    //    fixed A-then-B order produces a 50 ms transient (false, false) pointing at dead A.
    let (mut app_a, mut fpga_a, mut board_a) = setup_playing_master(Port::A);
    align_mdio_step(&mut app_a, &mut fpga_a, &mut board_a, 0);
    fpga_a.bus.mdio_log.clear();
    pump_ms(&mut app_a, &mut fpga_a, &mut board_a, 4 * MDIO_STEP_MS, MDIO_STEP_MS, true);
    let cycle: Vec<(u8, u8)> = fpga_a
        .bus
        .mdio_log
        .iter()
        .map(|&(phy, reg, _)| (phy, reg))
        .collect();
    assert_eq!(cycle, vec![(0, 1), (0, 1), (1, 1), (1, 1)]);

    align_mdio_step(&mut app_a, &mut fpga_a, &mut board_a, 1);
    fpga_a.bus.set_link(Port::B, true);
    fpga_a.bus.set_link(Port::A, false);
    // Step 1: live read A -> a_up=false, b_up still false.
    step_poll(&mut app_a, &mut fpga_a, &mut board_a, MDIO_STEP_MS, true);
    assert_eq!(app_a.port_role(), EffectivePortRole::Single(Port::A));
    assert!(!app_a.smart_port.ever_running());
    // Step 2: dummy read B clears latch-low; cached b_up is still false.
    step_poll(&mut app_a, &mut fpga_a, &mut board_a, MDIO_STEP_MS, true);
    assert_eq!(app_a.port_role(), EffectivePortRole::Single(Port::A));
    // Step 3: live read B -> b_up=true; switches to Single(B) 75 ms after simultaneous swap.
    step_poll(&mut app_a, &mut fpga_a, &mut board_a, MDIO_STEP_MS, true);
    assert_eq!(app_a.port_role(), EffectivePortRole::Single(Port::B));
    assert_eq!(fpga_a.bus.beacon_cfg().port, Port::B);
    assert_eq!(fpga_a.bus.active_tx_port(TX_STREAM_ID), Some(Port::B));

    // 3. Reverse B->A: align right before step 3 (B live). Transient (false, false) forces
    //    Single(Port::A), which happens to be the surviving port immediately.
    let (mut app_b, mut fpga_b, mut board_b) = setup_playing_master(Port::B);
    align_mdio_step(&mut app_b, &mut fpga_b, &mut board_b, 3);
    fpga_b.bus.set_link(Port::A, true);
    fpga_b.bus.set_link(Port::B, false);
    step_poll(&mut app_b, &mut fpga_b, &mut board_b, MDIO_STEP_MS, true);
    assert_eq!(app_b.port_role(), EffectivePortRole::Single(Port::A));
    assert!(!app_b.smart_port.ever_running());
    assert_eq!(fpga_b.bus.beacon_cfg().port, Port::A);
    assert_eq!(fpga_b.bus.active_tx_port(TX_STREAM_ID), Some(Port::A));

    // 4. Latch-low extra-cycle penalty: B links up after dummy read (step 2) saw B down ->
    //    step 3 still reads 0x0000, so B is not observed until the next cycle's step 3 (+100 ms).
    let (mut app_l, mut fpga_l, mut board_l) = setup_playing_master(Port::A);
    align_mdio_step(&mut app_l, &mut fpga_l, &mut board_l, 2);
    step_poll(&mut app_l, &mut fpga_l, &mut board_l, MDIO_STEP_MS, true); // step 2 dummy B (down)
    fpga_l.bus.set_link(Port::B, true);
    step_poll(&mut app_l, &mut fpga_l, &mut board_l, MDIO_STEP_MS, true); // step 3 live B (still latched 0)
    assert_eq!(app_l.port_role(), EffectivePortRole::Single(Port::A));
    step_poll(&mut app_l, &mut fpga_l, &mut board_l, MDIO_STEP_MS, true); // step 0 dummy A
    step_poll(&mut app_l, &mut fpga_l, &mut board_l, MDIO_STEP_MS, true); // step 1 live A
    step_poll(&mut app_l, &mut fpga_l, &mut board_l, MDIO_STEP_MS, true); // step 2 dummy B clears latch
    assert_eq!(app_l.port_role(), EffectivePortRole::Single(Port::A));
    step_poll(&mut app_l, &mut fpga_l, &mut board_l, MDIO_STEP_MS, true); // step 3 live B -> up
    assert_eq!(
        app_l.port_role(),
        EffectivePortRole::Probing { active: Port::A }
    );
}

#[test]
fn app_autosafe_active_aes50_probe_cancels_on_primary_drop_both_directions() {
    for primary in [Port::A, Port::B] {
        let sec = primary.other();
        let (mut app, mut fpga, mut board) = setup_playing_master(primary);

        // Replug quiet secondary (no ETH_SEEN, no passive 48k clock, no 0x88DD candidate).
        fpga.bus.set_link(sec, true);
        wait_for_role(
            &mut app,
            &mut fpga,
            &mut board,
            EffectivePortRole::Probing { active: primary },
            6,
            true,
        );
        // Wait AES50_QUIET_DELAY_MS (300 ms = 12 * 25 ms) so ActivePair starts on pair 0.
        pump_ms(&mut app, &mut fpga, &mut board, AES50_QUIET_DELAY_MS, MDIO_STEP_MS, true);
        assert_ne!(fpga.bus.tri_ctrl & probe_clk_bit(sec), 0);
        assert_eq!(fpga.bus.tri_ctrl & TRI_A50_PROBE_PAIR, 0);
        assert_eq!(fpga.bus.tri_ctrl & TRI_AES50_EN, 0);
        assert_eq!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);
        assert_eq!(app.mute_state(), MuteState::Running);

        // Physically drop primary; next 25 ms step is dummy read (still sees dual-up), advancing to pair 1.
        fpga.bus.set_link(primary, false);
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);
        assert_ne!(fpga.bus.tri_ctrl & probe_clk_bit(sec), 0);
        assert_ne!(fpga.bus.tri_ctrl & TRI_A50_PROBE_PAIR, 0);

        // Live read observes primary down -> cancels ActivePair immediately and fails over to sec.
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);
        assert_eq!(app.port_role(), EffectivePortRole::Single(sec));
        assert_eq!(fpga.bus.tri_ctrl & (TRI_A50A_PROBE_CLK_EN | TRI_A50B_PROBE_CLK_EN | TRI_A50_PROBE_PAIR), 0);
        assert_eq!(fpga.bus.tri_ctrl & TRI_AES50_EN, 0);
        assert_eq!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);
        assert_eq!(app.mute_state(), MuteState::Running);
        assert!(app.smart_port.ever_running());
        assert_eq!(fpga.bus.beacon_cfg().port, sec);
        assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(sec));
        assert_eq!(fpga.bus.port_enables(), expected_enables(sec));
        assert_eq!(
            fpga.bus.tri_ctrl & (TRI_SG_RX_MASK_A | TRI_SG_RX_MASK_B),
            sg_mask_bit(primary)
        );
    }
}

#[test]
fn app_autosafe_aes50_trial_master_echo_drop_mutes_and_unmutes_both_directions() {
    for primary in [Port::A, Port::B] {
        let sec = primary.other();
        let (mut app, mut fpga, mut board) = setup_playing_master(primary);

        fpga.bus.set_link(sec, true);
        wait_for_role(
            &mut app,
            &mut fpga,
            &mut board,
            EffectivePortRole::Probing { active: primary },
            6,
            true,
        );
        pump_ms(&mut app, &mut fpga, &mut board, AES50_QUIET_DELAY_MS, MDIO_STEP_MS, true);
        assert_ne!(fpga.bus.tri_ctrl & probe_clk_bit(sec), 0);

        // Opposite-pair 3.072 MHz echo after >= 20 ms dwell enters TrialMaster (forces DIG_MUTE + Muted).
        fpga.bus.smart_bcast |= a50_clk2_echo_bit(sec);
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);
        assert_eq!(
            app.port_role(),
            EffectivePortRole::Aes50 {
                aes50_port: sec,
                eth_port: primary,
                master: true,
                trial: true,
            }
        );
        assert_ne!(fpga.bus.tri_ctrl & TRI_AES50_EN, 0);
        assert_ne!(fpga.bus.tri_ctrl & TRI_AES50_MODE_MASTER, 0);
        assert_eq!((fpga.bus.tri_ctrl & TRI_AES50_PORT_B) != 0, sec == Port::B);
        assert_ne!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);
        assert_eq!(
            fpga.bus.tri_ctrl & (TRI_SG_RX_MASK_A | TRI_SG_RX_MASK_B),
            sg_mask_bit(sec)
        );
        assert_eq!(fpga.bus.beacon_cfg().port, primary);
        assert_eq!(app.mute_state(), MuteState::Muted);
        let leds_trial = app.poll_status_leds(board.ms, &mut fpga);
        assert_eq!(led_color(leds_trial, sec), LED_RED);
        assert_eq!(led_color(leds_trial, primary), LED_YELLOW);

        // Drop primary and clear echo (matches aes50_wrap.sv once probe clock turns off).
        // Detection happens in 50 ms, well before AES50_TRIAL_TIMEOUT_MS (200 ms).
        fpga.bus.set_link(primary, false);
        fpga.bus.smart_bcast &= !a50_clk2_echo_bit(sec);
        wait_for_role(
            &mut app,
            &mut fpga,
            &mut board,
            EffectivePortRole::Single(sec),
            4,
            true,
        );
        assert_eq!(fpga.bus.tri_ctrl & TRI_AES50_EN, 0);
        assert_eq!(fpga.bus.port_enables(), expected_enables(sec));
        assert_eq!(
            fpga.bus.tri_ctrl & (TRI_SG_RX_MASK_A | TRI_SG_RX_MASK_B),
            sg_mask_bit(primary)
        );
        assert_eq!(fpga.bus.beacon_cfg().port, sec);
        assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(sec));
        assert!(app.smart_port.ever_running());
        assert_eq!(app.mute_state(), MuteState::Muted);
        assert_ne!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);

        // Full UNMUTE_DELAY_MS (500 ms) stability window is required before unmuting.
        pump_ms(&mut app, &mut fpga, &mut board, UNMUTE_DELAY_MS - 10, 10, true);
        step_poll(&mut app, &mut fpga, &mut board, 9, true);
        assert_eq!(app.mute_state(), MuteState::Muted);
        assert_ne!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);
        step_poll(&mut app, &mut fpga, &mut board, 1, true);
        assert_eq!(app.mute_state(), MuteState::Running);
        assert_eq!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);
    }
}

#[test]
fn app_autosafe_sticky_a50_cand_cannot_recapture_sole_running_link() {
    let (mut app, mut fpga, mut board) = setup_playing_master(Port::A);
    fpga.bus.smart_clrs.clear();
    fpga.bus.smart_bcast |= BCAST_A50_CAND_B;
    fpga.bus.set_link(Port::B, true);

    wait_for_role(
        &mut app,
        &mut fpga,
        &mut board,
        EffectivePortRole::Aes50 {
            aes50_port: Port::B,
            eth_port: Port::A,
            master: false,
            trial: true,
        },
        6,
        true,
    );
    assert_eq!(app.mute_state(), MuteState::Muted);
    assert_ne!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);

    // Drop A while BCAST_A50_CAND_B stays latched and BCAST_ETH_SEEN_B stays 0.
    align_mdio_step(&mut app, &mut fpga, &mut board, 1);
    fpga.bus.set_link(Port::A, false);
    step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);
    assert_eq!(app.port_role(), EffectivePortRole::Single(Port::B));
    assert!(fpga.bus.smart_clrs.iter().any(|m| (m & SMART_CLR_A50_CAND) != 0));
    assert_eq!(fpga.bus.beacon_cfg().port, Port::B);
    assert_eq!(fpga.bus.tri_ctrl & TRI_SG_RX_MASK_B, 0);
    for _ in 0..(4 * AES50_PASSIVE_TIMEOUT_MS / MDIO_STEP_MS) {
        fpga.bus.smart_bcast |= BCAST_A50_CAND_B;
        step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);
        assert_eq!(app.port_role(), EffectivePortRole::Single(Port::B));
        assert_eq!(fpga.bus.tri_ctrl & (TRI_AES50_EN | TRI_A50B_PROBE_CLK_EN), 0);
    }
    assert_eq!(app.mute_state(), MuteState::Running);
    fpga.bus.smart_bcast |= BCAST_ETH_SEEN_B;
    step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, true);
    assert_eq!(app.port_role(), EffectivePortRole::Single(Port::B));
    assert_eq!(fpga.bus.beacon_cfg().port, Port::B);
    assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(Port::B));
    pump_ms(&mut app, &mut fpga, &mut board, UNMUTE_DELAY_MS, 10, true);
    assert_eq!(app.mute_state(), MuteState::Running);
    assert_eq!(fpga.bus.tri_ctrl & TRI_DIG_MUTE, 0);
}

#[test]
fn app_autosafe_failover_while_act_st_armed_defers_shadow_write_and_updates_beacon_port() {
    let (mut app, mut fpga, mut board) = setup_playing_master(Port::A);

    // Replug B so SmartPort enters Probing { active: Port::A }.
    fpga.bus.smart_bcast |= BCAST_ETH_SEEN_B;
    fpga.bus.set_link(Port::B, true);
    wait_for_role(
        &mut app,
        &mut fpga,
        &mut board,
        EffectivePortRole::Probing { active: Port::A },
        6,
        true,
    );
    align_mdio_step(&mut app, &mut fpga, &mut board, 1);

    // Arm token 200 without auto-committing ACT_ST, then drop A on the very next poll.
    fpga.bus.tx_sent.clear();
    fpga.bus.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_SET_CONFIG, 10),
            &build_tx_rx_stream_config(200),
        ),
    );
    fpga.bus.push_rx(
        Port::A,
        make_sg_frame(
            CTRL_MAC,
            MAC_M,
            ctrl_hdr(SVC_STREAM, SVC_VER_STREAM, OP_STREAM_ACTIVATE_CONFIG, 11),
            &build_activate_body(200),
        ),
    );
    step_poll(&mut app, &mut fpga, &mut board, 10, false);
    let at2 = last_activate_reply_st(&fpga.bus.tx_sent);
    assert_eq!(fpga.bus.armed_at_st, Some(at2));
    assert_eq!(
        fpga.bus.beacon_cfg(),
        BeaconCfg {
            enable: true,
            vlan: false,
            port: Port::A,
            transition_state: 5,
            transition_value: at2,
        }
    );

    // Drop A while ACT_ST is still armed: port enables, RX mask, and Beacon port switch immediately,
    // while transition_state=5/at2 is preserved and shadow stream tables are NOT overwritten.
    fpga.bus.shadow_overwritten_while_armed = false;
    fpga.bus.beacon_log.clear();
    fpga.bus.set_link(Port::A, false);
    step_poll(&mut app, &mut fpga, &mut board, MDIO_STEP_MS, false);
    assert_eq!(app.port_role(), EffectivePortRole::Single(Port::B));
    assert!(!fpga.bus.shadow_overwritten_while_armed);
    assert_eq!(fpga.bus.armed_at_st, Some(at2));
    assert_eq!(fpga.bus.port_enables(), expected_enables(Port::B));
    assert_eq!(
        fpga.bus.tri_ctrl & (TRI_SG_RX_MASK_A | TRI_SG_RX_MASK_B),
        TRI_SG_RX_MASK_A
    );
    let expected_armed_beacon = BeaconCfg {
        enable: true,
        vlan: false,
        port: Port::B,
        transition_state: 5,
        transition_value: at2,
    };
    assert_eq!(fpga.bus.beacon_cfg(), expected_armed_beacon);
    assert_eq!(fpga.bus.beacon_log.last(), Some(&expected_armed_beacon));
    assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(Port::A));

    // Advance past ACT_ST so the swap commits; deferred repack then moves token 200 TX stream to B
    // and clears Beacon transition state to (0, 1) while keeping port B.
    let mut swapped = false;
    for _ in 0..40 {
        step_poll(&mut app, &mut fpga, &mut board, 10, true);
        if fpga.bus.armed_at_st.is_none() {
            swapped = true;
            break;
        }
    }
    assert!(swapped, "expected ACT_ST swap to commit");
    // Step past TickClock's floored dt_us so node.clock().transition() also clears to (0, 1).
    step_poll(&mut app, &mut fpga, &mut board, 10, true);
    assert_eq!(fpga.bus.active_token, 200);
    assert_eq!(fpga.bus.active_tx_port(TX_STREAM_ID), Some(Port::B));
    assert!(fpga.bus.active_rx_enabled(RX_STREAM_ID));
    assert_eq!(
        fpga.bus.beacon_cfg(),
        BeaconCfg {
            enable: true,
            vlan: false,
            port: Port::B,
            transition_state: 0,
            transition_value: 1,
        }
    );
    assert_eq!(app.mute_state(), MuteState::Running);
}
