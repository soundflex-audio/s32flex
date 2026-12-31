//! Dual-page ping-pong persistent configuration storage (layout selected by the board).
//!
//! Record layout (little-endian):
//! `magic(4) | ver(2) | len(2) | seq(4) | payload(len) | crc32(4) | commit_word(4)`
//! where `commit_word = 0xA55A_5AA5` is programmed last as two 16-bit half-words after
//! payload + CRC readback verification.

pub const CONFIG_PAGE_A: u32 = 0x0803_F000;
pub const CONFIG_PAGE_B: u32 = 0x0803_F800;
pub const CONFIG_PAGE_SIZE: usize = 2048;
/// Keep existing GD32F303 configurations at their original addresses. For
/// 128 KiB units the last two 4 KiB regions are independently erasable even
/// with 1, 2 or 4 KiB pages. A record fits in the first 1 KiB of each region.
#[inline(always)]
pub const fn config_page_base(kib: u16, index: u8) -> Option<u32> {
    match (kib, index) {
        (128, 0) => Some(0x0801_E000),
        (128, 1) => Some(0x0801_F000),
        (256 | 384 | 512 | 768 | 1024, 0) => Some(CONFIG_PAGE_A),
        (256 | 384 | 512 | 768 | 1024, 1) => Some(CONFIG_PAGE_B),
        _ => None,
    }
}

/// Only the prefix guaranteed to be erased by one physical erase may be used.
pub const RECORD_AREA: usize = 1024;

pub const CONFIG_MAGIC: u32 = 0x4332_3353; // "S32C"
pub const CONFIG_VERSION: u16 = 1;
pub const COMMIT_WORD: u32 = 0xA55A_5AA5;
pub const MAX_PAYLOAD_LEN: usize = CONFIG_PAGE_SIZE - 20;

const HEADER_BYTES: usize = 12; // magic(4) + ver(2) + len(2) + seq(4)
const PAYLOAD_BYTES: usize = 72; // even byte count for 16-bit half-word Flash programming

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PrimaryProto {
    SoundGrid = 0,
    Aes67 = 1,
    Aes50 = 2,
}

impl PrimaryProto {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::SoundGrid),
            1 => Some(Self::Aes67),
            2 => Some(Self::Aes50),
            _ => None,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::SoundGrid => "sg",
            Self::Aes67 => "aes67",
            Self::Aes50 => "aes50",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ClockMode {
    Auto = 0,
    Internal = 1,
}

impl ClockMode {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Auto),
            1 => Some(Self::Internal),
            _ => None,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Internal => "internal",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PortPolicy {
    AutoSafe = 0,
    SingleA = 1,
    SingleB = 2,
    ActiveStandby = 3,
    Lacp = 4,
    StaticLag = 5,
    DaisyChainSwitch = 6,
    Aes50OnA = 7,
    Aes50OnB = 8,
}

impl PortPolicy {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::AutoSafe),
            1 => Some(Self::SingleA),
            2 => Some(Self::SingleB),
            3 => Some(Self::ActiveStandby),
            4 => Some(Self::Lacp),
            5 => Some(Self::StaticLag),
            6 => Some(Self::DaisyChainSwitch),
            7 => Some(Self::Aes50OnA),
            8 => Some(Self::Aes50OnB),
            _ => None,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::AutoSafe => "auto",
            Self::SingleA => "single_a",
            Self::SingleB => "single_b",
            Self::ActiveStandby => "standby",
            Self::Lacp => "lacp",
            Self::StaticLag => "static_lag",
            Self::DaisyChainSwitch => "switch",
            Self::Aes50OnA => "aes50_a",
            Self::Aes50OnB => "aes50_b",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum IpMode {
    DhcpAutoIp = 0,
    Static = 1,
}

impl IpMode {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::DhcpAutoIp),
            1 => Some(Self::Static),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IpConfig {
    pub mode: IpMode,
    pub ip: [u8; 4],
    pub mask: [u8; 4],
    pub gw: [u8; 4],
}

impl IpConfig {
    pub const DEFAULT: Self = Self {
        mode: IpMode::DhcpAutoIp,
        ip: [192, 168, 1, 32],
        mask: [255, 255, 255, 0],
        gw: [192, 168, 1, 1],
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aes67TxConfig {
    pub enable_mask: u8,
    pub port_mask: u8,
    pub pt: u8,
    pub udp_port: u16,
    pub base_mcast: [u8; 4],
}

impl Aes67TxConfig {
    pub const DEFAULT: Self = Self {
        enable_mask: 0,
        port_mask: 0,
        pt: 98,
        udp_port: 5004,
        base_mcast: [239, 69, 32, 1],
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aes67RxSlotConfig {
    pub enable: bool,
    pub mcast_ip: [u8; 4],
    pub udp_port: u16,
    pub base_ch: u8,
    pub ch_count: u8,
    pub latency_samples: u16,
    pub pt: u8,
}

impl Aes67RxSlotConfig {
    pub const DISABLED: Self = Self {
        enable: false,
        mcast_ip: [239, 69, 32, 11],
        udp_port: 5004,
        base_ch: 0,
        ch_count: 8,
        latency_samples: 96,
        pt: 0,
    };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceConfig {
    pub primary_proto: PrimaryProto,
    pub clock_mode: ClockMode,
    pub port_policy: PortPolicy,
    pub aes50_device_char: u8,
    pub aes50_master: bool,
    pub ip_cfg: IpConfig,
    pub aes67_tx_cfg: Aes67TxConfig,
    pub aes67_rx_slots: [Aes67RxSlotConfig; 4],
}

impl DeviceConfig {
    pub const DEFAULT: Self = Self {
        primary_proto: PrimaryProto::SoundGrid,
        clock_mode: ClockMode::Auto,
        port_policy: PortPolicy::AutoSafe,
        aes50_device_char: b'W',
        aes50_master: false,
        ip_cfg: IpConfig::DEFAULT,
        aes67_tx_cfg: Aes67TxConfig::DEFAULT,
        aes67_rx_slots: [
            Aes67RxSlotConfig {
                base_ch: 0,
                mcast_ip: [239, 69, 32, 11],
                ..Aes67RxSlotConfig::DISABLED
            },
            Aes67RxSlotConfig {
                base_ch: 8,
                mcast_ip: [239, 69, 32, 12],
                ..Aes67RxSlotConfig::DISABLED
            },
            Aes67RxSlotConfig {
                base_ch: 16,
                mcast_ip: [239, 69, 32, 13],
                ..Aes67RxSlotConfig::DISABLED
            },
            Aes67RxSlotConfig {
                base_ch: 24,
                mcast_ip: [239, 69, 32, 14],
                ..Aes67RxSlotConfig::DISABLED
            },
        ],
    };

    pub fn validate(&self) -> Result<(), ConfigError> {
        if !(b'W'..=b'Z').contains(&self.aes50_device_char) {
            return Err(ConfigError::InvalidAes50Char);
        }
        if self.ip_cfg.mode == IpMode::Static {
            if !is_valid_unicast_ipv4(self.ip_cfg.ip) {
                return Err(ConfigError::InvalidIp);
            }
            if !is_valid_subnet_mask(self.ip_cfg.mask) {
                return Err(ConfigError::InvalidMask);
            }
            if self.ip_cfg.gw != [0, 0, 0, 0] && !is_valid_unicast_ipv4(self.ip_cfg.gw) {
                return Err(ConfigError::InvalidGateway);
            }
        }
        if self.aes67_tx_cfg.enable_mask > 0x0F || self.aes67_tx_cfg.port_mask > 0x0F {
            return Err(ConfigError::InvalidAes67Tx);
        }
        if !(96..=127).contains(&self.aes67_tx_cfg.pt) || self.aes67_tx_cfg.udp_port < 1024 {
            return Err(ConfigError::InvalidAes67Tx);
        }
        if !is_valid_mcast_ipv4(self.aes67_tx_cfg.base_mcast) || self.aes67_tx_cfg.base_mcast[3] > 252 {
            return Err(ConfigError::InvalidAes67Tx);
        }
        for slot in &self.aes67_rx_slots {
            if slot.enable {
                if !is_valid_mcast_ipv4(slot.mcast_ip) || slot.udp_port < 1024 {
                    return Err(ConfigError::InvalidAes67Rx);
                }
            }
            if slot.base_ch >= 28
                || !(1..=8).contains(&slot.ch_count)
                || !(64..=252).contains(&slot.latency_samples)
                || (slot.latency_samples & 3) != 0
                || (slot.pt != 0 && !(96..=127).contains(&slot.pt))
            {
                return Err(ConfigError::InvalidAes67Rx);
            }
        }
        Ok(())
    }

    pub fn encode(&self, out: &mut [u8; PAYLOAD_BYTES]) {
        out.fill(0);
        out[0] = self.primary_proto as u8;
        out[1] = self.clock_mode as u8;
        out[2] = self.port_policy as u8;
        out[3] = self.aes50_device_char;
        out[4] = u8::from(self.aes50_master);
        out[5] = self.ip_cfg.mode as u8;
        out[6..10].copy_from_slice(&self.ip_cfg.ip);
        out[10..14].copy_from_slice(&self.ip_cfg.mask);
        out[14..18].copy_from_slice(&self.ip_cfg.gw);
        out[18] = self.aes67_tx_cfg.enable_mask;
        out[19] = self.aes67_tx_cfg.port_mask;
        out[20] = self.aes67_tx_cfg.pt;
        out[21] = 0;
        out[22..24].copy_from_slice(&self.aes67_tx_cfg.udp_port.to_le_bytes());
        out[24..28].copy_from_slice(&self.aes67_tx_cfg.base_mcast);
        for (i, slot) in self.aes67_rx_slots.iter().enumerate() {
            let b = 28 + i * 11;
            out[b] = u8::from(slot.enable);
            out[b + 1..b + 5].copy_from_slice(&slot.mcast_ip);
            out[b + 5..b + 7].copy_from_slice(&slot.udp_port.to_le_bytes());
            out[b + 7] = slot.base_ch;
            out[b + 8] = slot.ch_count;
            out[b + 9] = (slot.latency_samples / 4) as u8;
            out[b + 10] = slot.pt;
        }
    }

    pub fn decode(buf: &[u8]) -> Option<Self> {
        if buf.len() != PAYLOAD_BYTES {
            return None;
        }
        let primary_proto = PrimaryProto::from_u8(buf[0])?;
        let clock_mode = ClockMode::from_u8(buf[1])?;
        let port_policy = PortPolicy::from_u8(buf[2])?;
        let aes50_device_char = buf[3];
        let aes50_master = buf[4] != 0;
        let ip_mode = IpMode::from_u8(buf[5])?;
        let mut ip = [0u8; 4];
        let mut mask = [0u8; 4];
        let mut gw = [0u8; 4];
        ip.copy_from_slice(&buf[6..10]);
        mask.copy_from_slice(&buf[10..14]);
        gw.copy_from_slice(&buf[14..18]);
        let mut base_mcast = [0u8; 4];
        base_mcast.copy_from_slice(&buf[24..28]);
        let aes67_tx_cfg = Aes67TxConfig {
            enable_mask: buf[18],
            port_mask: buf[19],
            pt: buf[20],
            udp_port: u16::from_le_bytes([buf[22], buf[23]]),
            base_mcast,
        };
        let mut aes67_rx_slots = [Aes67RxSlotConfig::DISABLED; 4];
        for (i, slot) in aes67_rx_slots.iter_mut().enumerate() {
            let b = 28 + i * 11;
            let mut mcast_ip = [0u8; 4];
            mcast_ip.copy_from_slice(&buf[b + 1..b + 5]);
            *slot = Aes67RxSlotConfig {
                enable: buf[b] != 0,
                mcast_ip,
                udp_port: u16::from_le_bytes([buf[b + 5], buf[b + 6]]),
                base_ch: buf[b + 7],
                ch_count: buf[b + 8],
                latency_samples: u16::from(buf[b + 9]) * 4,
                pt: buf[b + 10],
            };
        }
        let cfg = Self {
            primary_proto,
            clock_mode,
            port_policy,
            aes50_device_char,
            aes50_master,
            ip_cfg: IpConfig { mode: ip_mode, ip, mask, gw },
            aes67_tx_cfg,
            aes67_rx_slots,
        };
        cfg.validate().ok()?;
        Some(cfg)
    }
}

impl Default for DeviceConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigError {
    InvalidAes50Char,
    InvalidIp,
    InvalidMask,
    InvalidGateway,
    InvalidAes67Tx,
    InvalidAes67Rx,
}

pub fn is_valid_unicast_ipv4(ip: [u8; 4]) -> bool {
    let first = ip[0];
    if first == 0 || first == 127 || first >= 224 {
        return false;
    }
    ip != [255, 255, 255, 255]
}

pub fn is_valid_mcast_ipv4(ip: [u8; 4]) -> bool {
    (224..=239).contains(&ip[0])
}

pub fn is_valid_subnet_mask(mask: [u8; 4]) -> bool {
    let v = u32::from_be_bytes(mask);
    if v == 0 || v == u32::MAX {
        return false;
    }
    let inv = !v;
    (inv & (inv.wrapping_add(1))) == 0
}

/// Bitwise IEEE 802.3 CRC-32 (`0xEDB8_8320`) with zero lookup table.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Low-level Flash persistence backend for the two 2 KiB config pages (`page_idx` 0 = A, 1 = B).
pub trait FlashStorage {
    fn read_page(&mut self, page_idx: u8, offset: usize, out: &mut [u8]) -> bool;
    fn erase_page(&mut self, page_idx: u8) -> bool;
    fn program_halfwords(&mut self, page_idx: u8, offset: usize, data: &[u16]) -> bool;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SaveStatus {
    Clean,
    Deferred,
    Saved,
    Failed,
}

#[derive(Clone, Copy, Debug)]
pub struct ConfigStore {
    active_page: Option<u8>,
    seq: u32,
    saved_cfg: DeviceConfig,
    applied_cfg: DeviceConfig,
    save_pending: bool,
    last_save_ok: bool,
}

const RECORD_NO_COMMIT_BYTES: usize = HEADER_BYTES + PAYLOAD_BYTES + 4;
const RECORD_TOTAL_BYTES: usize = RECORD_NO_COMMIT_BYTES + 4;
const _: () = assert!(RECORD_TOTAL_BYTES <= RECORD_AREA);

impl ConfigStore {
    pub const fn new() -> Self {
        Self {
            active_page: None,
            seq: 0,
            saved_cfg: DeviceConfig::DEFAULT,
            applied_cfg: DeviceConfig::DEFAULT,
            save_pending: false,
            last_save_ok: true,
        }
    }

    pub const fn applied(&self) -> &DeviceConfig {
        &self.applied_cfg
    }

    pub const fn saved(&self) -> &DeviceConfig {
        &self.saved_cfg
    }

    pub const fn seq(&self) -> u32 {
        self.seq
    }

    pub const fn active_page(&self) -> Option<u8> {
        self.active_page
    }

    pub const fn is_saved(&self) -> bool {
        !self.save_pending && self.last_save_ok
    }

    pub const fn last_save_ok(&self) -> bool {
        self.last_save_ok
    }

    pub const fn save_pending(&self) -> bool {
        self.save_pending
    }

    fn read_valid_page(flash: &mut impl FlashStorage, page_idx: u8) -> Option<(u32, DeviceConfig)> {
        let mut hdr = [0u8; HEADER_BYTES];
        if !flash.read_page(page_idx, 0, &mut hdr) {
            return None;
        }
        let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
        let ver = u16::from_le_bytes([hdr[4], hdr[5]]);
        let len = u16::from_le_bytes([hdr[6], hdr[7]]) as usize;
        let seq = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
        if magic != CONFIG_MAGIC || ver != CONFIG_VERSION || len != PAYLOAD_BYTES || len > MAX_PAYLOAD_LEN {
            return None;
        }
        let mut rec = [0u8; RECORD_TOTAL_BYTES];
        if !flash.read_page(page_idx, 0, &mut rec) {
            return None;
        }
        let stored_crc = u32::from_le_bytes([
            rec[HEADER_BYTES + PAYLOAD_BYTES],
            rec[HEADER_BYTES + PAYLOAD_BYTES + 1],
            rec[HEADER_BYTES + PAYLOAD_BYTES + 2],
            rec[HEADER_BYTES + PAYLOAD_BYTES + 3],
        ]);
        let commit = u32::from_le_bytes([
            rec[RECORD_NO_COMMIT_BYTES],
            rec[RECORD_NO_COMMIT_BYTES + 1],
            rec[RECORD_NO_COMMIT_BYTES + 2],
            rec[RECORD_NO_COMMIT_BYTES + 3],
        ]);
        if commit != COMMIT_WORD {
            return None;
        }
        let calc_crc = crc32(&rec[..HEADER_BYTES + PAYLOAD_BYTES]);
        if calc_crc != stored_crc {
            return None;
        }
        let cfg = DeviceConfig::decode(&rec[HEADER_BYTES..HEADER_BYTES + PAYLOAD_BYTES])?;
        Some((seq, cfg))
    }

    /// Scan both config pages and load the newest valid committed configuration.
    pub fn load(&mut self, flash: &mut impl FlashStorage) -> DeviceConfig {
        let a = Self::read_valid_page(flash, 0);
        let b = Self::read_valid_page(flash, 1);
        let chosen = match (a, b) {
            (Some((sa, ca)), Some((sb, cb))) => {
                if (sb.wrapping_sub(sa) as i32) > 0 {
                    Some((1u8, sb, cb))
                } else {
                    Some((0u8, sa, ca))
                }
            }
            (Some((sa, ca)), None) => Some((0u8, sa, ca)),
            (None, Some((sb, cb))) => Some((1u8, sb, cb)),
            (None, None) => None,
        };
        match chosen {
            Some((page, seq, cfg)) => {
                self.active_page = Some(page);
                self.seq = seq;
                self.saved_cfg = cfg;
                self.applied_cfg = cfg;
                self.save_pending = false;
                self.last_save_ok = true;
                cfg
            }
            None => {
                self.active_page = None;
                self.seq = 0;
                self.saved_cfg = DeviceConfig::DEFAULT;
                self.applied_cfg = DeviceConfig::DEFAULT;
                self.save_pending = false;
                self.last_save_ok = true;
                DeviceConfig::DEFAULT
            }
        }
    }

    /// Validate and stage a new runtime configuration; marks `save_pending` only if changed.
    pub fn apply(&mut self, cfg: DeviceConfig) -> Result<bool, ConfigError> {
        cfg.validate()?;
        let changed = cfg != self.applied_cfg;
        self.applied_cfg = cfg;
        if self.applied_cfg != self.saved_cfg {
            self.save_pending = true;
        } else {
            self.save_pending = false;
        }
        Ok(changed)
    }

    /// Persist pending changes in an idle/maintenance window (never while `pending_gain_active`).
    pub fn save_if_needed(
        &mut self,
        flash: &mut impl FlashStorage,
        pending_gain_active: bool,
    ) -> SaveStatus {
        if !self.save_pending || self.applied_cfg == self.saved_cfg {
            self.save_pending = false;
            return SaveStatus::Clean;
        }
        if pending_gain_active {
            return SaveStatus::Deferred;
        }
        let target_page = match self.active_page {
            Some(0) => 1u8,
            _ => 0u8,
        };
        let next_seq = self.seq.wrapping_add(1).max(1);
        let mut rec = [0u8; RECORD_NO_COMMIT_BYTES];
        rec[0..4].copy_from_slice(&CONFIG_MAGIC.to_le_bytes());
        rec[4..6].copy_from_slice(&CONFIG_VERSION.to_le_bytes());
        rec[6..8].copy_from_slice(&(PAYLOAD_BYTES as u16).to_le_bytes());
        rec[8..12].copy_from_slice(&next_seq.to_le_bytes());
        let mut payload = [0u8; PAYLOAD_BYTES];
        self.applied_cfg.encode(&mut payload);
        rec[HEADER_BYTES..HEADER_BYTES + PAYLOAD_BYTES].copy_from_slice(&payload);
        let crc = crc32(&rec[..HEADER_BYTES + PAYLOAD_BYTES]);
        rec[HEADER_BYTES + PAYLOAD_BYTES..RECORD_NO_COMMIT_BYTES].copy_from_slice(&crc.to_le_bytes());

        if !flash.erase_page(target_page) {
            self.last_save_ok = false;
            self.save_pending = false;
            return SaveStatus::Failed;
        }

        let mut halfwords = [0u16; RECORD_NO_COMMIT_BYTES / 2];
        for (i, hw) in halfwords.iter_mut().enumerate() {
            *hw = u16::from_le_bytes([rec[i * 2], rec[i * 2 + 1]]);
        }
        if !flash.program_halfwords(target_page, 0, &halfwords) {
            self.last_save_ok = false;
            self.save_pending = false;
            return SaveStatus::Failed;
        }

        // Read back full record (magic..crc32) before writing the commit marker.
        let mut verify = [0u8; RECORD_NO_COMMIT_BYTES];
        if !flash.read_page(target_page, 0, &mut verify) || verify != rec {
            self.last_save_ok = false;
            self.save_pending = false;
            return SaveStatus::Failed;
        }

        let commit_hw = [COMMIT_WORD as u16, (COMMIT_WORD >> 16) as u16];
        if !flash.program_halfwords(target_page, RECORD_NO_COMMIT_BYTES, &commit_hw) {
            self.last_save_ok = false;
            self.save_pending = false;
            return SaveStatus::Failed;
        }

        let mut verify_commit = [0u8; 4];
        if !flash.read_page(target_page, RECORD_NO_COMMIT_BYTES, &mut verify_commit)
            || u32::from_le_bytes(verify_commit) != COMMIT_WORD
        {
            self.last_save_ok = false;
            self.save_pending = false;
            return SaveStatus::Failed;
        }

        self.active_page = Some(target_page);
        self.seq = next_seq;
        self.saved_cfg = self.applied_cfg;
        self.save_pending = false;
        self.last_save_ok = true;
        SaveStatus::Saved
    }

    /// Erase both config pages and restore factory defaults.
    pub fn factory_reset(&mut self, flash: &mut impl FlashStorage) -> bool {
        let ok_a = flash.erase_page(0);
        let ok_b = flash.erase_page(1);
        self.active_page = None;
        self.seq = 0;
        self.applied_cfg = DeviceConfig::DEFAULT;
        self.saved_cfg = DeviceConfig::DEFAULT;
        self.save_pending = false;
        self.last_save_ok = ok_a && ok_b;
        self.last_save_ok
    }
}

impl Default for ConfigStore {
    fn default() -> Self {
        Self::new()
    }
}
