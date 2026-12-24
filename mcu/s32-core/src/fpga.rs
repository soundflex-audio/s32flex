//! MCU <-> FPGA SPI register interface (legacy SG + tri-protocol v1).

use crate::regs::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Port {
    A = 0,
    B = 1,
}

impl Port {
    pub const fn other(self) -> Port {
        match self {
            Port::A => Port::B,
            Port::B => Port::A,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortMode {
    SingleA,
    SingleB,
    ProbeA,
    Dual,
}

impl PortMode {
    pub const fn primary(self) -> Port {
        match self {
            PortMode::SingleB => Port::B,
            _ => Port::A,
        }
    }

    pub const fn can_tx(self, port: Port) -> bool {
        matches!(
            (self, port),
            (PortMode::SingleA | PortMode::ProbeA | PortMode::Dual, Port::A)
                | (PortMode::SingleB | PortMode::Dual, Port::B)
        )
    }
}

pub const METER_INPUTS: usize = 40;
pub const METER_OUTPUTS: usize = 28;
pub const METER_SLOTS: usize = METER_INPUTS + METER_OUTPUTS;
pub const HW_TX_STREAMS: usize = 8;
pub const HW_RX_STREAMS: usize = 8;
pub const MAX_FRAME: usize = 1536;
pub const MAX_STREAM_MAP: usize = 40;
pub const NO_CHANNEL: u8 = 0xFF;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxMeta {
    pub len: usize,
    pub port: Port,
    pub ts_tick: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxDesc {
    pub port: Port,
    pub patch_st_at: Option<u16>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TxSubmit {
    Sent,
    Busy,
    Aborted,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct LinkStatus {
    pub a_up: bool,
    pub b_up: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BeaconCfg {
    pub enable: bool,
    pub vlan: bool,
    pub port: Port,
    pub transition_state: u32,
    pub transition_value: u32,
}

impl BeaconCfg {
    pub const OFF: Self = Self {
        enable: false,
        vlan: false,
        port: Port::A,
        transition_state: 0,
        transition_value: 0,
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HwTxStream {
    pub enable: bool,
    pub port: Port,
    pub dst_mac: [u8; 6],
    pub dst_stream_id: u16,
    pub fpp: u16,
    pub ch_count: u8,
    pub ch_map: [u8; MAX_STREAM_MAP],
}

impl HwTxStream {
    pub const DISABLED: Self = Self {
        enable: false,
        port: Port::A,
        dst_mac: [0; 6],
        dst_stream_id: 0,
        fpp: 0,
        ch_count: 0,
        ch_map: [NO_CHANNEL; MAX_STREAM_MAP],
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HwRxStream {
    pub enable: bool,
    pub src_mac: [u8; 6],
    pub stream_id: u16,
    pub fpp: u16,
    pub latency: u16,
    pub ch_count: u8,
    pub ch_map: [u8; MAX_STREAM_MAP],
}

impl HwRxStream {
    pub const DISABLED: Self = Self {
        enable: false,
        src_mac: [0; 6],
        stream_id: 0,
        fpp: 0,
        latency: 0,
        ch_count: 0,
        ch_map: [NO_CHANNEL; MAX_STREAM_MAP],
    };
}

pub trait FpgaPort {
    fn ticks(&mut self) -> u64;
    fn sample_time(&mut self) -> u32;
    /// Read a tightly aligned `(ticks, sample_time)` pair so `rx_rtp_off` is not skewed
    /// by intervening SPI traffic.
    fn tick_and_st(&mut self) -> (u64, u32) {
        let st1 = self.sample_time();
        let t = self.ticks();
        let st2 = self.sample_time();
        if st1 == st2 {
            (t, st1)
        } else {
            let t2 = self.ticks();
            let st3 = self.sample_time();
            if st2 == st3 {
                (t2, st2)
            } else {
                (t2, st3)
            }
        }
    }
    fn load_sample_time(&mut self, at_tick: u64, st: u32);
    fn rx_pop(&mut self, buf: &mut [u8]) -> Option<RxMeta>;
    fn tx_send(&mut self, frame: &[u8], desc: TxDesc) -> bool;
    fn set_beacon(&mut self, cfg: BeaconCfg);
    fn set_nco_step(&mut self, step: u32);
    fn read_meters(&mut self, out: &mut [u32; METER_SLOTS]);
    fn rx_fill_error(&mut self) -> Option<i32>;
    fn link_status(&mut self) -> LinkStatus;
    fn set_port_mode(&mut self, mode: PortMode);
    fn set_mac(&mut self, mac: [u8; 6]);
    fn set_shadow_token(&mut self, token: u32);
    fn write_tx_stream(&mut self, idx: usize, s: &HwTxStream);
    fn write_rx_stream(&mut self, idx: usize, s: &HwRxStream);
    fn arm_stream_swap(&mut self, at_st: Option<u32>);
    fn commit_gain(&mut self, ch: usize, target_q420: u32, delta_q420: u32);

    // ---- Tri-protocol v1 extensions (graceful legacy defaults) ----

    fn cap_id(&mut self) -> u32 {
        0
    }

    fn is_tri_capable(&mut self) -> bool {
        self.cap_id() == REG_CAP_TRI_V1
    }

    fn poll_link_step(&mut self) -> LinkStatus {
        self.link_status()
    }

    fn set_port_enables(&mut self, a_tx: bool, b_tx: bool, a_rx: bool, b_rx: bool) {
        let mode = match (a_tx, b_tx, b_rx) {
            (true, true, _) => PortMode::Dual,
            (false, true, _) => PortMode::SingleB,
            (true, false, true) => PortMode::ProbeA,
            _ => PortMode::SingleA,
        };
        let _ = a_rx;
        self.set_port_mode(mode);
    }

    fn tx_status(&mut self) -> u32 {
        0
    }

    fn tx_send_ts(&mut self, frame: &[u8], port: Port, _tx_ts_arm: bool) -> TxSubmit {
        if self.tx_send(frame, TxDesc { port, patch_st_at: None }) {
            TxSubmit::Sent
        } else {
            TxSubmit::Busy
        }
    }

    fn read_tx_ts(&mut self) -> Option<(Port, u64)> {
        None
    }

    fn ctrl_drop_count(&mut self) -> u32 {
        0
    }

    fn read_tri_ctrl(&mut self) -> u32 {
        0
    }

    fn write_tri_ctrl(&mut self, _val: u32) {}

    fn read_smart_stat(&mut self) -> u32 {
        SMART_PLL_LOCKED
    }

    fn write_smart_clr(&mut self, _mask: u32) {}

    fn read_smart_bcast(&mut self) -> u32 {
        BCAST_BRIDGE_IDLE
    }

    fn read_act_ctrl(&mut self) -> u32 {
        0
    }

    fn read_active_token(&mut self) -> u32 {
        0
    }

    fn arm_stream_swap_ex(&mut self, at_st: Option<u32>, _apply_aes67_shadow: bool) {
        self.arm_stream_swap(at_st);
    }

    fn stage_gain(&mut self, ch: usize, target_q420: u32, delta_q420: u32) {
        self.commit_gain(ch, target_q420, delta_q420);
    }

    fn read_gain_exec(&mut self) -> (u16, bool, bool) {
        (0, false, false)
    }

    fn arm_gain_exec(&mut self, _target_phys_sample: u16, _arm_b0: bool, _arm_b1: bool) {}

    fn write_aes67_src_ip(&mut self, _ip: [u8; 4]) {}

    fn write_aes67_tx_cfg(&mut self, _en_mask: u8, _port_mask: u8, _pt: u8, _udp_port: u16) {}

    fn write_aes67_tx_shadow(&mut self, _en_mask: u8, _port_mask: u8) {}

    fn write_aes67_tx_mcast(&mut self, _base_ip: [u8; 4]) {}

    fn write_aes67_tx_ptp_off(&mut self, _off: u32) {}

    fn read_aes67_counts(&mut self) -> (u32, u32, u32) {
        (0, 0, 0)
    }

    #[allow(clippy::too_many_arguments)]
    fn write_aes67_rx_slot(
        &mut self,
        _slot: usize,
        _enable: bool,
        _mcast_ip: [u8; 4],
        _udp_port: u16,
        _base_ch: u8,
        _ch_count: u8,
        _lat_samples: u16,
        _pt: u8,
        _rtp_off: u32,
    ) {
    }

    fn write_aes67_rx_off(&mut self, _slot: usize, _rtp_off: u32) {}

    fn aes50_aux_tx_write(&mut self, _byte: u8, _commit: bool) {}

    fn aes50_aux_tx_abort(&mut self) {}

    fn aes50_aux_rx_peek(&mut self) -> u32 {
        0
    }

    fn aes50_aux_rx_pop(&mut self) {}

    fn read_aes50_counters(&mut self) -> (u16, u16, u16, u16) {
        (0, 0, 0, 0)
    }

    fn read_port_activity(&mut self) -> (u16, u16) {
        (0, 0)
    }
}

/// 100 MHz oversampled SPI transport.
pub trait SpiBus {
    fn read32(&mut self, addr: u16) -> u32;
    fn write32(&mut self, addr: u16, val: u32);
    fn read_words(&mut self, start_addr: u16, out: &mut [u32]);
    fn write_words(&mut self, start_addr: u16, data: &[u32]);
    fn read_bytes(&mut self, start_addr: u16, out: &mut [u8]);
    fn write_bytes(&mut self, start_addr: u16, data: &[u8]);
}

const fn fpp_code(fpp: u16) -> u32 {
    match fpp {
        8 => 0,
        16 => 1,
        32 => 2,
        _ => 3,
    }
}

const fn mac_hi_be(m: &[u8; 6]) -> u32 {
    u32::from_be_bytes([m[0], m[1], m[2], m[3]])
}

const fn mac_lo_be(m: &[u8; 6]) -> u32 {
    ((m[4] as u32) << 8) | (m[5] as u32)
}

fn pack_ch_map(map: &[u8; MAX_STREAM_MAP]) -> [u32; 10] {
    let mut words = [0xFFFF_FFFFu32; 10];
    let mut i = 0;
    while i < 10 {
        let b = i * 4;
        words[i] = u32::from_le_bytes([map[b], map[b + 1], map[b + 2], map[b + 3]]);
        i += 1;
    }
    words
}

/// Concrete [`FpgaPort`] over SPI registers and Clause 22 MDIO bit-bang.
pub struct RegFpga<B: SpiBus> {
    pub bus: B,
    ctrl: u32,
    tri_ctrl: u32,
    tri_capable: bool,
    aes67_rx_pt: u32,
    phy_addr_a: Option<u8>,
    phy_addr_b: Option<u8>,
    mdio_step: u8,
    cached_links: LinkStatus,
}

impl<B: SpiBus> RegFpga<B> {
    pub const fn new(bus: B) -> Self {
        Self {
            bus,
            ctrl: CTRL_A_TX | CTRL_A_RX,
            tri_ctrl: 0,
            tri_capable: false,
            aes67_rx_pt: 0,
            phy_addr_a: None,
            phy_addr_b: None,
            mdio_step: 0,
            cached_links: LinkStatus { a_up: false, b_up: false },
        }
    }

    pub fn probe(&mut self) -> bool {
        let ok = self.bus.read32(REG_ID) == REG_ID_MAGIC;
        if ok {
            self.tri_capable = self.bus.read32(REG_CAP_ID) == REG_CAP_TRI_V1;
        }
        ok
    }

    pub const fn tri_capable(&self) -> bool {
        self.tri_capable
    }

    /// True once FPGA finished configuring CS2000-CP and ECP5 main PLL is locked.
    pub fn cs2000_ready(&mut self) -> bool {
        let s = self.bus.read32(REG_CTRL);
        (s & (CTRL_STAT_CS2000_DONE | CTRL_STAT_PLL_LOCK))
            == (CTRL_STAT_CS2000_DONE | CTRL_STAT_PLL_LOCK)
    }

    /// Release converter resets (`AD_nRESET` / `DA_nRESET`); call only after `cs2000_ready()` and live ticks.
    pub fn release_converters(&mut self) {
        self.set_ctrl(CTRL_CODEC_NRST, 0);
    }

    /// Probe shared MDIO bus for up to two responding PHY addresses (0..=31).
    /// Disables KSZ8081 broadcast-address-0 response (`reg 0x16 bit 9`) on non-zero
    /// PHYs first so a PHY strapped at address 0 reads without bus contention.
    pub fn scan_phys(&mut self) {
        self.phy_addr_a = None;
        self.phy_addr_b = None;
        let mut non_zero = [None; 2];
        let mut nz_count = 0usize;
        for addr in 1u8..32 {
            let id1 = self.mdio_read(addr, 2);
            if id1 != 0x0000 && id1 != 0xFFFF {
                if id1 == 0x0022 {
                    let r16 = self.mdio_read(addr, 0x16);
                    self.mdio_write(addr, 0x16, r16 | (1 << 9));
                }
                if nz_count < 2 {
                    non_zero[nz_count] = Some(addr);
                    nz_count += 1;
                }
            }
        }
        let id0 = self.mdio_read(0, 2);
        if id0 != 0x0000 && id0 != 0xFFFF {
            self.phy_addr_a = Some(0);
            self.phy_addr_b = non_zero[0];
        } else {
            self.phy_addr_a = non_zero[0];
            self.phy_addr_b = non_zero[1];
        }
        self.cached_links = self.link_status();
    }

    fn mdio_bit_out(&mut self, bit: bool) {
        let base = 0x4u32 | if bit { 0x2 } else { 0x0 }; // OE=1, OUT=bit
        self.bus.write32(REG_PHY_MDIO, base);
        self.bus.write32(REG_PHY_MDIO, base | 0x1); // MDC=1
        self.bus.write32(REG_PHY_MDIO, base);       // MDC=0
    }

    fn mdio_bit_in(&mut self) -> bool {
        self.bus.write32(REG_PHY_MDIO, 0x0); // OE=0, MDC=0
        self.bus.write32(REG_PHY_MDIO, 0x1); // MDC=1
        let v = self.bus.read32(REG_PHY_MDIO);
        self.bus.write32(REG_PHY_MDIO, 0x0); // MDC=0
        (v & (1 << 4)) != 0
    }

    /// IEEE 802.3 Clause 22 MDIO register read via `REG_PHY_MDIO`.
    pub fn mdio_read(&mut self, phy: u8, reg: u8) -> u16 {
        for _ in 0..32 {
            self.mdio_bit_out(true);
        }
        // ST=01, OP=10 (read), PHY[4:0], REG[4:0]
        let hdr: u16 = 0b0110_0000_0000_00 | (u16::from(phy & 0x1F) << 5) | u16::from(reg & 0x1F);
        for shift in (0..14).rev() {
            self.mdio_bit_out(((hdr >> shift) & 1) != 0);
        }
        // Turnaround (2 clocks, OE=0)
        let _ = self.mdio_bit_in();
        let mut val = 0u16;
        for _ in 0..16 {
            val = (val << 1) | u16::from(self.mdio_bit_in());
        }
        let _ = self.mdio_bit_in(); // idle clock
        val
    }

    /// IEEE 802.3 Clause 22 MDIO register write via `REG_PHY_MDIO`.
    pub fn mdio_write(&mut self, phy: u8, reg: u8, val: u16) {
        for _ in 0..32 {
            self.mdio_bit_out(true);
        }
        // ST=01, OP=01 (write), PHY[4:0], REG[4:0], TA=10
        let hdr: u16 = 0b0101_0000_0000_0010
            | (u16::from(phy & 0x1F) << 7)
            | (u16::from(reg & 0x1F) << 2);
        for shift in (0..16).rev() {
            self.mdio_bit_out(((hdr >> shift) & 1) != 0);
        }
        for shift in (0..16).rev() {
            self.mdio_bit_out(((val >> shift) & 1) != 0);
        }
        let _ = self.mdio_bit_in(); // release MDIO and idle clock
    }

    fn set_ctrl(&mut self, set: u32, clear: u32) {
        self.ctrl = (self.ctrl & !clear) | set;
        self.bus.write32(REG_CTRL, self.ctrl);
    }

    fn submit_tx(&mut self, frame: &[u8], port: Port, patch_st_at: Option<u16>, tx_ts_arm: bool) -> TxSubmit {
        if frame.len() < 60 || frame.len() > 1518 {
            return TxSubmit::Aborted;
        }
        if (self.bus.read32(REG_TX_CTRL) & TX_CTRL_STAT_SENDING) != 0 {
            return TxSubmit::Busy;
        }
        if tx_ts_arm && self.tri_capable && (self.bus.read32(REG_SMART_STAT) & SMART_TX_TS_VALID) != 0 {
            return TxSubmit::Busy;
        }
        self.bus.write_bytes(REG_TX_WIN_BASE, frame);
        let mut w = (frame.len() as u32) | ((port as u32) << 11);
        if let Some(off) = patch_st_at {
            w |= TX_CTRL_PATCH_EN | ((u32::from(off) & 0x7FF) << 16);
        }
        if tx_ts_arm && self.tri_capable {
            w |= TX_CTRL_TS_ARM;
        }
        self.bus.write32(REG_TX_CTRL, w);
        if self.tri_capable {
            let st = self.bus.read32(REG_TX_CTRL);
            if (st & TX_CTRL_STAT_ABORTED) != 0 && (st & TX_CTRL_STAT_SENDING) == 0 {
                return TxSubmit::Aborted;
            }
        }
        TxSubmit::Sent
    }
}

impl<B: SpiBus> FpgaPort for RegFpga<B> {
    fn ticks(&mut self) -> u64 {
        let mut w = [0u32; 2];
        self.bus.read_words(REG_TICK_LO, &mut w);
        (u64::from(w[1]) << 32) | u64::from(w[0])
    }

    fn sample_time(&mut self) -> u32 {
        self.bus.read32(REG_ST_NOW)
    }

    fn tick_and_st(&mut self) -> (u64, u32) {
        let st1 = self.bus.read32(REG_ST_NOW);
        let t = self.ticks();
        let st2 = self.bus.read32(REG_ST_NOW);
        if st1 == st2 {
            return (t, st1);
        }
        // Retry once if ST ticked across `ticks()`; if ST crossed again (e.g. slow SPI),
        // read REG_TICK_LO..REG_ST_NOW in a single contiguous 3-word burst.
        let t2 = self.ticks();
        let st3 = self.bus.read32(REG_ST_NOW);
        if st2 == st3 {
            return (t2, st2);
        }
        let mut w = [0u32; 3];
        self.bus.read_words(REG_TICK_LO, &mut w);
        ((u64::from(w[1]) << 32) | u64::from(w[0]), w[2])
    }

    fn load_sample_time(&mut self, at_tick: u64, st: u32) {
        self.bus.write_words(
            REG_ST_LOAD_TLO,
            &[at_tick as u32, (at_tick >> 32) as u32, st],
        );
    }

    fn rx_pop(&mut self, buf: &mut [u8]) -> Option<RxMeta> {
        let mut hdr = [0u32; 3];
        self.bus.read_words(REG_RX_CTRL, &mut hdr);
        let fill = (hdr[0] >> 12) & 0xF;
        if fill == 0 {
            return None;
        }
        let len = (hdr[0] & 0x7FF) as usize;
        let port = if (hdr[0] & (1 << 11)) != 0 { Port::B } else { Port::A };
        let n = len.min(buf.len());
        self.bus.read_bytes(REG_RX_WIN_BASE, &mut buf[..n]);
        self.bus.write32(REG_RX_CTRL, 1);
        Some(RxMeta {
            len: n,
            port,
            ts_tick: (u64::from(hdr[2]) << 32) | u64::from(hdr[1]),
        })
    }

    fn tx_send(&mut self, frame: &[u8], desc: TxDesc) -> bool {
        self.submit_tx(frame, desc.port, desc.patch_st_at, false) == TxSubmit::Sent
    }

    fn tx_send_ts(&mut self, frame: &[u8], port: Port, tx_ts_arm: bool) -> TxSubmit {
        self.submit_tx(frame, port, None, tx_ts_arm)
    }

    fn tx_status(&mut self) -> u32 {
        self.bus.read32(REG_TX_CTRL)
    }

    fn read_tx_ts(&mut self) -> Option<(Port, u64)> {
        if !self.tri_capable {
            return None;
        }
        let st = self.bus.read32(REG_SMART_STAT);
        if (st & SMART_TX_TS_VALID) == 0 {
            return None;
        }
        let mut w = [0u32; 2];
        self.bus.read_words(REG_TX_TS_LO, &mut w);
        self.bus.write32(REG_SMART_CLR, SMART_CLR_TX_TS);
        let port = if (st & SMART_TX_TS_PORT_B) != 0 { Port::B } else { Port::A };
        Some((port, (u64::from(w[1]) << 32) | u64::from(w[0])))
    }

    fn ctrl_drop_count(&mut self) -> u32 {
        self.bus.read32(REG_CNT_CTRL_DROP)
    }

    fn set_beacon(&mut self, cfg: BeaconCfg) {
        self.bus.write_words(
            REG_BEACON_TRANS,
            &[cfg.transition_state, cfg.transition_value],
        );
        let mut set = 0u32;
        if cfg.enable {
            set |= CTRL_BEACON_EN;
        }
        if cfg.vlan {
            set |= CTRL_BEACON_VLAN;
        }
        if cfg.port == Port::B {
            set |= CTRL_BEACON_PORT_B;
        }
        self.set_ctrl(set, CTRL_BEACON_EN | CTRL_BEACON_VLAN | CTRL_BEACON_PORT_B);
    }

    fn set_nco_step(&mut self, step: u32) {
        self.bus.write32(REG_NCO_STEP, step);
    }

    fn read_meters(&mut self, out: &mut [u32; METER_SLOTS]) {
        self.bus.write32(REG_METER_CTRL, 1);
        for _ in 0..64 {
            let st = self.bus.read32(REG_METER_CTRL);
            if (st & 1) == ((st >> 1) & 1) {
                break;
            }
        }
        self.bus.read_words(REG_METER_BASE, out);
        for v in out.iter_mut() {
            // Convert sign-extended 24-bit signed peak to 24-bit magnitude for DSPro meter packing
            let s = *v as i32;
            *v = s.unsigned_abs().min(0x007F_FFFF);
        }
    }

    fn rx_fill_error(&mut self) -> Option<i32> {
        let v = self.bus.read32(REG_RX_FILL);
        ((v & (1 << 31)) != 0).then_some(i32::from(v as u16 as i16))
    }

    fn link_status(&mut self) -> LinkStatus {
        let read_link = |this: &mut Self, phy: Option<u8>| -> bool {
            let Some(p) = phy else { return false };
            // BSR bit 2 is latch-low: read twice per IEEE 802.3 to get live link state
            let _ = this.mdio_read(p, 1);
            (this.mdio_read(p, 1) & (1 << 2)) != 0
        };
        if self.phy_addr_a.is_none() && self.phy_addr_b.is_none() {
            return LinkStatus { a_up: true, b_up: false };
        }
        let a_up = read_link(self, self.phy_addr_a);
        let b_up = read_link(self, self.phy_addr_b);
        self.cached_links = LinkStatus { a_up, b_up };
        self.cached_links
    }

    fn poll_link_step(&mut self) -> LinkStatus {
        if self.phy_addr_a.is_none() && self.phy_addr_b.is_none() {
            return LinkStatus { a_up: true, b_up: false };
        }
        match self.mdio_step & 3 {
            0 => {
                if let Some(p) = self.phy_addr_a {
                    let _ = self.mdio_read(p, 1);
                } else {
                    self.cached_links.a_up = false;
                }
            }
            1 => {
                if let Some(p) = self.phy_addr_a {
                    self.cached_links.a_up = (self.mdio_read(p, 1) & (1 << 2)) != 0;
                }
            }
            2 => {
                if let Some(p) = self.phy_addr_b {
                    let _ = self.mdio_read(p, 1);
                } else {
                    self.cached_links.b_up = false;
                }
            }
            _ => {
                if let Some(p) = self.phy_addr_b {
                    self.cached_links.b_up = (self.mdio_read(p, 1) & (1 << 2)) != 0;
                }
            }
        }
        self.mdio_step = (self.mdio_step + 1) & 3;
        self.cached_links
    }

    fn set_port_mode(&mut self, mode: PortMode) {
        let bits = match mode {
            PortMode::SingleA => CTRL_A_TX | CTRL_A_RX,
            PortMode::SingleB => CTRL_B_TX | CTRL_B_RX,
            PortMode::ProbeA => CTRL_A_TX | CTRL_A_RX | CTRL_B_RX,
            PortMode::Dual => CTRL_A_TX | CTRL_B_TX | CTRL_A_RX | CTRL_B_RX,
        };
        self.set_ctrl(bits, CTRL_A_TX | CTRL_B_TX | CTRL_A_RX | CTRL_B_RX);
    }

    fn set_port_enables(&mut self, a_tx: bool, b_tx: bool, a_rx: bool, b_rx: bool) {
        let mut bits = 0u32;
        if a_tx {
            bits |= CTRL_A_TX;
        }
        if b_tx {
            bits |= CTRL_B_TX;
        }
        if a_rx {
            bits |= CTRL_A_RX;
        }
        if b_rx {
            bits |= CTRL_B_RX;
        }
        self.set_ctrl(bits, CTRL_A_TX | CTRL_B_TX | CTRL_A_RX | CTRL_B_RX);
    }

    fn set_mac(&mut self, mac: [u8; 6]) {
        self.bus.write_words(REG_MAC_HI, &[mac_hi_be(&mac), mac_lo_be(&mac)]);
    }

    fn set_shadow_token(&mut self, token: u32) {
        self.bus.write32(REG_SHADOW_TOKEN, token);
    }

    fn write_tx_stream(&mut self, idx: usize, s: &HwTxStream) {
        if idx >= HW_TX_STREAMS {
            return;
        }
        let base = REG_TX_TABLE_BASE + (idx as u16) * 16;
        let w0 = u32::from(s.enable)
            | ((s.port as u32) << 1)
            | (fpp_code(s.fpp) << 2)
            | (u32::from(s.ch_count.min(MAX_STREAM_MAP as u8)) << 4);
        let w1 = mac_hi_be(&s.dst_mac);
        let w2 = (mac_lo_be(&s.dst_mac) << 16) | u32::from(s.dst_stream_id);
        let map = pack_ch_map(&s.ch_map);
        let mut buf = [0u32; 14];
        buf[0] = w0;
        buf[1] = w1;
        buf[2] = w2;
        buf[3] = 0;
        buf[4..14].copy_from_slice(&map);
        self.bus.write_words(base, &buf);
    }

    fn write_rx_stream(&mut self, idx: usize, s: &HwRxStream) {
        if idx >= HW_RX_STREAMS {
            return;
        }
        let base = REG_RX_TABLE_BASE + (idx as u16) * 16;
        let max_lat = if self.tri_capable {
            240u16.saturating_sub(s.fpp)
        } else {
            112u16.saturating_sub(s.fpp / 2)
        };
        let lat = u32::from(s.latency.min(max_lat));
        let w0 = u32::from(s.enable)
            | (fpp_code(s.fpp) << 2)
            | (u32::from(s.ch_count.min(MAX_STREAM_MAP as u8)) << 4)
            | (lat << 10);
        let w1 = mac_hi_be(&s.src_mac);
        let w2 = (mac_lo_be(&s.src_mac) << 16) | u32::from(s.stream_id);
        let map = pack_ch_map(&s.ch_map);
        let mut buf = [0u32; 14];
        buf[0] = w0;
        buf[1] = w1;
        buf[2] = w2;
        buf[3] = 0;
        buf[4..14].copy_from_slice(&map);
        self.bus.write_words(base, &buf);
    }

    fn arm_stream_swap(&mut self, at_st: Option<u32>) {
        match at_st {
            Some(st) => self.bus.write_words(REG_ACT_ST, &[st, ACT_CTRL_ARM]),
            None => self.bus.write32(REG_ACT_CTRL, ACT_CTRL_SWAP_NOW),
        }
    }

    fn arm_stream_swap_ex(&mut self, at_st: Option<u32>, apply_aes67_shadow: bool) {
        let extra = if apply_aes67_shadow && self.tri_capable {
            ACT_CTRL_APPLY_AES67
        } else {
            0
        };
        match at_st {
            Some(st) => self.bus.write_words(REG_ACT_ST, &[st, ACT_CTRL_ARM | extra]),
            None => self.bus.write32(REG_ACT_CTRL, ACT_CTRL_SWAP_NOW | extra),
        }
    }

    fn commit_gain(&mut self, ch: usize, target_q420: u32, delta_q420: u32) {
        if ch < 32 {
            let commit = ((ch as u32) << 24) | (delta_q420 & 0x00FF_FFFF);
            self.bus.write_words(REG_GAIN_TARGET, &[target_q420 & 0x00FF_FFFF, commit]);
        }
    }

    fn stage_gain(&mut self, ch: usize, target_q420: u32, delta_q420: u32) {
        if ch < 32 {
            let flag = if self.tri_capable { GAIN_COMMIT_STAGED } else { 0 };
            let commit = flag | ((ch as u32) << 24) | (delta_q420 & 0x00FF_FFFF);
            self.bus.write_words(REG_GAIN_TARGET, &[target_q420 & 0x00FF_FFFF, commit]);
        }
    }

    fn read_gain_exec(&mut self) -> (u16, bool, bool) {
        if !self.tri_capable {
            return (0, false, false);
        }
        let v = self.bus.read32(REG_GAIN_EXEC);
        (
            (v & 0xFFFF) as u16,
            (v & GAIN_EXEC_ARM_B0) != 0,
            (v & GAIN_EXEC_ARM_B1) != 0,
        )
    }

    fn arm_gain_exec(&mut self, target_phys_sample: u16, arm_b0: bool, arm_b1: bool) {
        if !self.tri_capable {
            return;
        }
        let mut w = u32::from(target_phys_sample);
        if arm_b0 {
            w |= GAIN_EXEC_ARM_B0;
        }
        if arm_b1 {
            w |= GAIN_EXEC_ARM_B1;
        }
        self.bus.write32(REG_GAIN_EXEC, w);
    }

    fn cap_id(&mut self) -> u32 {
        let id = self.bus.read32(REG_CAP_ID);
        self.tri_capable = id == REG_CAP_TRI_V1;
        id
    }

    fn read_tri_ctrl(&mut self) -> u32 {
        if !self.tri_capable {
            return 0;
        }
        self.tri_ctrl = self.bus.read32(REG_TRI_CTRL);
        self.tri_ctrl
    }

    fn write_tri_ctrl(&mut self, val: u32) {
        if !self.tri_capable {
            return;
        }
        self.tri_ctrl = val & !TRI_RING_CLR_REQ;
        self.bus.write32(REG_TRI_CTRL, val);
    }

    fn read_smart_stat(&mut self) -> u32 {
        if !self.tri_capable {
            return SMART_PLL_LOCKED;
        }
        self.bus.read32(REG_SMART_STAT)
    }

    fn write_smart_clr(&mut self, mask: u32) {
        if self.tri_capable && mask != 0 {
            self.bus.write32(REG_SMART_CLR, mask);
        }
    }

    fn read_smart_bcast(&mut self) -> u32 {
        if !self.tri_capable {
            return BCAST_BRIDGE_IDLE;
        }
        self.bus.read32(REG_SMART_BCAST)
    }

    fn read_act_ctrl(&mut self) -> u32 {
        self.bus.read32(REG_ACT_CTRL)
    }

    fn read_active_token(&mut self) -> u32 {
        self.bus.read32(REG_ACTIVE_TOKEN)
    }

    fn write_aes67_src_ip(&mut self, ip: [u8; 4]) {
        if self.tri_capable {
            self.bus.write32(REG_AES67_SRC_IP, u32::from_be_bytes(ip));
        }
    }

    fn write_aes67_tx_cfg(&mut self, en_mask: u8, port_mask: u8, pt: u8, udp_port: u16) {
        if self.tri_capable {
            let w = u32::from(en_mask & 0x0F)
                | (u32::from(port_mask & 0x0F) << 4)
                | (u32::from(pt) << 8)
                | (u32::from(udp_port) << 16);
            self.bus.write32(REG_AES67_TX_CFG, w);
        }
    }

    fn write_aes67_tx_shadow(&mut self, en_mask: u8, port_mask: u8) {
        if self.tri_capable {
            let w = u32::from(en_mask & 0x0F) | (u32::from(port_mask & 0x0F) << 4);
            self.bus.write32(REG_AES67_TX_SH, w);
        }
    }

    fn write_aes67_tx_mcast(&mut self, base_ip: [u8; 4]) {
        if self.tri_capable {
            self.bus.write32(REG_AES67_TX_MCAST, u32::from_be_bytes(base_ip));
        }
    }

    fn write_aes67_tx_ptp_off(&mut self, off: u32) {
        if self.tri_capable {
            self.bus.write32(REG_AES67_TX_PTP_OFF, off);
        }
    }

    fn read_aes67_counts(&mut self) -> (u32, u32, u32) {
        if !self.tri_capable {
            return (0, 0, 0);
        }
        let mut w = [0u32; 3];
        self.bus.read_words(REG_AES67_TX_PKTS, &mut w);
        (w[0], w[1], w[2])
    }

    fn write_aes67_rx_slot(
        &mut self,
        slot: usize,
        enable: bool,
        mcast_ip: [u8; 4],
        udp_port: u16,
        base_ch: u8,
        ch_count: u8,
        lat_samples: u16,
        pt: u8,
        rtp_off: u32,
    ) {
        if !self.tri_capable || slot >= 4 {
            return;
        }
        let w0_addr = REG_AES67_RX_BASE + (slot as u16) * 2;
        let w1_addr = w0_addr + 1;
        // Write-order contract: disable Word 0 first -> write Word 1, RX_PT, RX_OFF -> enable Word 0.
        self.bus.write32(w0_addr, 0);
        let lat_q = ((lat_samples / 4).clamp(16, 63)) as u32;
        let w1 = u32::from(udp_port)
            | (u32::from(base_ch.min(27)) << 16)
            | (u32::from(ch_count.clamp(1, 8)) << 21)
            | (lat_q << 25);
        self.bus.write32(w1_addr, w1);
        let shift = (slot as u32) * 8;
        self.aes67_rx_pt = (self.aes67_rx_pt & !(0xFF << shift)) | (u32::from(pt) << shift);
        self.bus.write32(REG_AES67_RX_PT, self.aes67_rx_pt);
        self.bus.write32(REG_AES67_RX_OFF0 + slot as u16, rtp_off);
        if enable {
            self.bus.write32(w0_addr, u32::from_be_bytes(mcast_ip));
        }
    }

    fn write_aes67_rx_off(&mut self, slot: usize, rtp_off: u32) {
        if self.tri_capable && slot < 4 {
            self.bus.write32(REG_AES67_RX_OFF0 + slot as u16, rtp_off);
        }
    }

    fn aes50_aux_tx_write(&mut self, byte: u8, commit: bool) {
        if self.tri_capable {
            let w = u32::from(byte) | if commit { AUX_TX_COMMIT } else { 0 };
            self.bus.write32(REG_AES50_AUX_TX, w);
        }
    }

    fn aes50_aux_tx_abort(&mut self) {
        if self.tri_capable {
            self.bus.write32(REG_AES50_AUX_TX, AUX_TX_ABORT);
        }
    }

    fn aes50_aux_rx_peek(&mut self) -> u32 {
        if !self.tri_capable {
            return 0;
        }
        self.bus.read32(REG_AES50_AUX_RX)
    }

    fn aes50_aux_rx_pop(&mut self) {
        if self.tri_capable {
            self.bus.write32(REG_AES50_AUX_RX, 1);
        }
    }

    fn read_aes50_counters(&mut self) -> (u16, u16, u16, u16) {
        if !self.tri_capable {
            return (0, 0, 0, 0);
        }
        let fec = self.bus.read32(REG_AES50_FEC_CNT);
        let err = self.bus.read32(REG_AES50_ERR_CNT);
        (
            (fec & 0xFFFF) as u16,
            (fec >> 16) as u16,
            (err & 0xFFFF) as u16,
            (err >> 16) as u16,
        )
    }

    fn read_port_activity(&mut self) -> (u16, u16) {
        if !self.tri_capable {
            return (0, 0);
        }
        let v = self.bus.read32(REG_PORT_ACT);
        (v as u16, (v >> 16) as u16)
    }
}
