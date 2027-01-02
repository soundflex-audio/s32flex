//! Behringer S32 unified tri-protocol control loop
//! (SoundGrid `DSPro StageGrid 4000 v2`, AES67/PTPv2, AES50/Aux, Smart Dual-Port, Web UI).

use crate::aes50_aux::Aes50Aux;
use crate::config::{
    ClockMode, ConfigError, ConfigStore, DeviceConfig, FlashStorage, PortPolicy, PrimaryProto,
    SaveStatus,
};
use crate::fpga::{
    BeaconCfg, FpgaPort, HwRxStream, HwTxStream, LinkStatus, Port, PortMode, TxDesc,
    HW_RX_STREAMS, HW_TX_STREAMS, MAX_FRAME, MAX_STREAM_MAP, METER_INPUTS, METER_SLOTS,
};
use crate::gain::{self, GainCurve, UNITY_Q420};
use crate::identity::DsproS32;
use crate::lag::{self, LagSupervisor};
use crate::leds::{LedInput, StatusLeds};
use crate::net::{NetRxEvent, NetStack};
use crate::phantom::{PhantomRamp, DEFAULT_PER_SLOT, DEFAULT_SLOT_MS};
use crate::preamp::{self, PREAMP_PHANTOM};
use crate::ptp::{PtpEngine, PtpOutcome};
use crate::regs::*;
use crate::sched::{self, Assign, Plan, SchedCtx};
use crate::servo::{BeaconOutcome, ClockServo, ServoMode};
use crate::smart_port::{EffectivePortRole, PortHwDirectives, PortHwState, SmartPortManager};
use crate::timebase::{TickClock, TICKS_PER_100MS, TICKS_PER_100MS_44K1};
use crate::web::{ConfigApplyResult, WebCallbacks, WebServer, WebSnapshot};
use soundflex_protocol::clock::ClockEvent;
use soundflex_protocol::control::{SyncBeacon, ROUTED_RX_FLAGS};
use soundflex_protocol::eth::{parse_eth_frame, Mac, ETH_HEADER_LEN, ETH_VLAN_HEADER_LEN};
use soundflex_protocol::header::{
    CommonHeader, HEADER_LEN, OP_CLOCK_PROPERTY, OP_SYNC_03, OP_SYNC_BEACON, OP_SYNC_UNICAST,
    SVC_CLOCK, SVC_SYNC,
};
use soundflex_protocol::node::{CompactNodeCore, NodeEvent, TxFrame};
use soundflex_protocol::tunnel::{IoControlBackend, IoControlCommand};

pub const PREAMP_CHANNELS: usize = 32;
pub const MAX_RX_PER_POLL: usize = 4;
pub const UNMUTE_DELAY_MS: u32 = 500;
pub const LINK_POLL_MS: u32 = 100;
pub const MDIO_STEP_MS: u32 = 25;
pub const REBOOT_FLUSH_MS: u32 = 120;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MuteState {
    Running = 0,
    Muted = 1,
    MutedNoClock = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PreampTarget {
    Db(i8),
    DirectStep(u8),
}

pub trait Board {
    fn millis(&mut self) -> u32;
    fn preamp_write(&mut self, bank: u8, image: &[u8; preamp::IMAGE_BYTES]);
    fn set_mute(&mut self, state: MuteState);
    fn wait_for_fade(&mut self) {}
    fn set_sample_rate(&mut self, _hz: u32) {}
    /// Re-program on-board ADC/DAC control registers while analog outputs are muted.
    fn reinit_converters(&mut self, _hz: u32) {}
    fn set_identify(&mut self, on: bool);
    fn feed_watchdog(&mut self);
    fn mute_switch_active(&mut self) -> bool {
        false
    }

    fn flash_read_page(&mut self, _page_idx: u8, _offset: usize, _out: &mut [u8]) -> bool {
        false
    }
    fn flash_erase_page(&mut self, _page_idx: u8) -> bool {
        false
    }
    fn flash_program_halfwords(&mut self, _page_idx: u8, _offset: usize, _data: &[u16]) -> bool {
        false
    }
    fn request_reboot(&mut self) {}
}

struct BoardFlash<'a, B: Board>(&'a mut B);

impl<B: Board> FlashStorage for BoardFlash<'_, B> {
    fn read_page(&mut self, page_idx: u8, offset: usize, out: &mut [u8]) -> bool {
        self.0.flash_read_page(page_idx, offset, out)
    }
    fn erase_page(&mut self, page_idx: u8) -> bool {
        self.0.flash_erase_page(page_idx)
    }
    fn program_halfwords(&mut self, page_idx: u8, offset: usize, data: &[u16]) -> bool {
        self.0.flash_program_halfwords(page_idx, offset, data)
    }
}

#[derive(Clone, Debug)]
pub struct S32Backend {
    pub gain_db: [i8; PREAMP_CHANNELS],
    pub targets: [PreampTarget; PREAMP_CHANNELS],
    pub gain_dirty: u32,
    pub allow_sg_control: bool,
    pub phantom: PhantomRamp,
    pub meters_in: [u32; METER_INPUTS],
    pub meters_out: [u32; METER_SLOTS - METER_INPUTS],
    pub clip_level_db: i8,
    pub clip_hold: u8,
    pub digital_clock_port: u8,
    pub identify: Option<bool>,
}

impl S32Backend {
    pub const fn new() -> Self {
        Self {
            gain_db: [20; PREAMP_CHANNELS], // DefaultPreset.xml default = +20 dB
            targets: [PreampTarget::Db(20); PREAMP_CHANNELS],
            gain_dirty: u32::MAX,
            allow_sg_control: true,
            phantom: PhantomRamp::new(DEFAULT_SLOT_MS, DEFAULT_PER_SLOT),
            meters_in: [0; METER_INPUTS],
            meters_out: [0; METER_SLOTS - METER_INPUTS],
            clip_level_db: -3,
            clip_hold: 0,
            digital_clock_port: 0,
            identify: None,
        }
    }

    pub fn set_db(&mut self, ch: usize, db: i8) {
        if ch < PREAMP_CHANNELS {
            let clamped = db.clamp(gain::GAIN_MIN_DB, gain::GAIN_MAX_DB);
            self.gain_db[ch] = clamped;
            self.targets[ch] = PreampTarget::Db(clamped);
            self.gain_dirty |= 1 << ch;
        }
    }

    pub fn set_direct_step(&mut self, ch: usize, step: u8) {
        if ch < PREAMP_CHANNELS && step < gain::ANALOG_STEPS {
            self.targets[ch] = PreampTarget::DirectStep(step);
            let approx_db = (gain::ANALOG_BASE_HALF_DB + gain::ANALOG_STEP_HALF_DB * i16::from(step)) / 2;
            self.gain_db[ch] = approx_db.clamp(i16::from(gain::GAIN_MIN_DB), i16::from(gain::GAIN_MAX_DB)) as i8;
            self.gain_dirty |= 1 << ch;
        }
    }
}

impl Default for S32Backend {
    fn default() -> Self {
        Self::new()
    }
}

impl IoControlBackend for S32Backend {
    fn on_command(&mut self, cmd: IoControlCommand) {
        if !self.allow_sg_control {
            if let IoControlCommand::SetIdentifyLed { blink } = cmd {
                self.identify = Some(blink);
            }
            return;
        }
        match cmd {
            IoControlCommand::SetPreampGain { ch, tenth_db } => {
                let ch = usize::from(ch);
                if ch < PREAMP_CHANNELS {
                    let db = (i32::from(tenth_db) + if tenth_db >= 0 { 5 } else { -5 }) / 10;
                    self.set_db(ch, db.clamp(i32::from(gain::GAIN_MIN_DB), i32::from(gain::GAIN_MAX_DB)) as i8);
                }
            }
            IoControlCommand::SetPhantom48v { ch, on } => self.phantom.request(usize::from(ch), on),
            IoControlCommand::SetClipLevel { level_db } => self.clip_level_db = level_db,
            IoControlCommand::SetClipHoldTime { mode } => self.clip_hold = mode,
            IoControlCommand::SetDigitalClock { port } => self.digital_clock_port = port,
            IoControlCommand::SetIdentifyLed { blink } => self.identify = Some(blink),
            IoControlCommand::SetOutputHeadroom { .. } => {}
        }
    }

    fn input_meter_24bit(&self, ch: usize) -> u32 {
        self.meters_in.get(ch).copied().unwrap_or(0)
    }

    fn output_meter_24bit(&self, slot: usize) -> u32 {
        self.meters_out.get(slot).copied().unwrap_or(0)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub rx_frames: u32,
    pub tx_frames: u32,
    pub tx_dropped: u32,
    pub beacon_updates: u32,
    pub nco_writes: u32,
    pub phase_jams: u32,
    pub rejected_streams: u32,
    pub probes_sent: u32,
    pub meter_snapshots: u32,
}

struct Emit<'a, F: FpgaPort> {
    fpga: &'a mut F,
    buf: &'a mut [u8; MAX_FRAME],
    mac: Mac,
    port: Port,
    allow_beacon: bool,
    armed_beacon_st: Option<u32>,
    beacon_cfg: &'a mut BeaconCfg,
    stats: &'a mut Stats,
}

fn resolve_beacon_transition(
    armed_st: Option<u32>,
    trans_state: u32,
    trans_value: u32,
) -> (u32, u32) {
    if let Some(st) = armed_st {
        if trans_state == 5 || trans_state == 0 {
            return (5, st);
        }
    }
    (trans_state, trans_value)
}

fn write_beacon_cfg<F: FpgaPort>(
    beacon_cfg: &mut BeaconCfg,
    stats: &mut Stats,
    fpga: &mut F,
    next: BeaconCfg,
) {
    if next != *beacon_cfg {
        fpga.set_beacon(next);
        *beacon_cfg = next;
        stats.beacon_updates += 1;
    }
}

fn sync_opcode(payload: &[u8]) -> Option<u8> {
    let h = CommonHeader::decode(payload)?;
    (h.src_port == SVC_SYNC && h.dst_port == SVC_SYNC).then_some(h.opcode)
}

impl<F: FpgaPort> Emit<'_, F> {
    fn send(&mut self, tx: TxFrame<'_>) {
        let sync_op = sync_opcode(tx.payload);
        if sync_op == Some(OP_SYNC_BEACON) {
            if !self.allow_beacon {
                return;
            }
            if let Some(body) = tx.payload.get(HEADER_LEN..) {
                if let Some(b) = SyncBeacon::decode_body(body) {
                    let (transition_state, transition_value) = resolve_beacon_transition(
                        self.armed_beacon_st,
                        b.transition_state,
                        b.transition_value,
                    );
                    let next = BeaconCfg {
                        enable: true,
                        vlan: tx.vlan_tci.is_some(),
                        port: self.port,
                        transition_state,
                        transition_value,
                    };
                    write_beacon_cfg(self.beacon_cfg, self.stats, self.fpga, next);
                }
            }
            return;
        }
        let Some(len) = tx.encode_eth(self.mac, self.buf) else {
            self.stats.tx_dropped += 1;
            return;
        };
        let poff = if tx.vlan_tci.is_some() { ETH_VLAN_HEADER_LEN } else { ETH_HEADER_LEN };
        let patch_st_at = (sync_op == Some(OP_SYNC_03)).then_some((poff + HEADER_LEN + 20) as u16);
        if self.fpga.tx_send(&self.buf[..len], TxDesc { port: self.port, patch_st_at }) {
            self.stats.tx_frames += 1;
        } else {
            self.stats.tx_dropped += 1;
        }
    }
}

fn tunnel_request(payload: &[u8]) -> Option<(u32, u16)> {
    let h = CommonHeader::decode(payload)?;
    if !h.is_ctrl_to_dev() || h.src_port != SVC_CLOCK || h.opcode != OP_CLOCK_PROPERTY {
        return None;
    }
    let b = payload.get(HEADER_LEN..HEADER_LEN + 8)?;
    Some((u32::from_le_bytes([b[0], b[1], b[2], b[3]]), u16::from_le_bytes([b[6], b[7]])))
}

fn beacon_sample_time_and_rate(payload: &[u8]) -> Option<(u32, u32)> {
    let h = CommonHeader::decode(payload)?;
    if h.is_reply() || h.src_port != SVC_SYNC || h.dst_port != SVC_SYNC || h.opcode != OP_SYNC_BEACON {
        return None;
    }
    let beacon = SyncBeacon::decode_body(payload.get(HEADER_LEN..)?)?;
    Some((beacon.sample_time, beacon.sample_rate))
}

pub struct S32App {
    tri_capable: bool,
    node: CompactNodeCore,
    dev: Option<DsproS32>,
    pub backend: S32Backend,
    clock: TickClock,
    pub servo: ClockServo,
    servo_master: Option<Mac>,
    plan: Plan,
    pub lag: LagSupervisor,
    pub smart_port: SmartPortManager,
    pub ptp: PtpEngine,
    pub aes50_aux: Aes50Aux,
    pub net: NetStack,
    pub web: WebServer,
    pub config_store: ConfigStore,
    mode: PortMode,
    last_role: EffectivePortRole,
    last_links: LinkStatus,
    tri_ctrl_cache: u32,
    mac: Mac,
    pub curve: GainCurve,
    pub cal_half_db: i8,
    steps: [u8; PREAMP_CHANNELS],
    q420_applied: [u32; PREAMP_CHANNELS],
    // One validity bit per preamp. Payloads with a cleared bit are never read.
    pending_gain: [(u64, u32, u32); PREAMP_CHANNELS],
    pending_mask: u32,
    last_analog_ms: [u32; 2],
    images: [[u8; preamp::IMAGE_BYTES]; 2],
    images_valid: bool,
    tx_buf: [u8; MAX_FRAME],
    rx_buf: [u8; MAX_FRAME],
    streams_dirty: bool,
    aes67_shadow_dirty: bool,
    programmed_token: u32,
    programmed_activation: Option<(u32, u32)>,
    last_armed_activation: Option<(u32, u32)>,
    last_100ms_tick: u64,
    last_link_ms: u32,
    last_ptp_off_ms: u32,
    beacon_cfg: BeaconCfg,
    last_probe_ms: u32,
    last_probe_st: u32,
    frozen_probes: u8,
    pub clock_stalls: u32,
    unmute_since: Option<u32>,
    mute: MuteState,
    dig_mute: bool,
    in_mute: bool,
    sample_rate_hz: u32,
    conv_reinit_needed: bool,
    reboot_at_ms: Option<u32>,
    last_rx_len: u16,
    leds: StatusLeds,
    identify_on: bool,
    pll_fault_until_ms: Option<u32>,
    last_a50_fresh_ok: bool,
    last_pll_locked: bool,
    beacon_corr_samples: i32,
    sync_best_rtt: i32,
    sync_best_offset: i32,
    sync_good_samples: u8,
    last_sync_us: u64,
    pub stats: Stats,
}

impl S32App {
    pub const fn new_const() -> Self {
        Self {
            tri_capable: false,
            node: CompactNodeCore::new_unconfigured(),
            dev: None,
            backend: S32Backend::new(),
            clock: TickClock::new(),
            servo: ClockServo::new(),
            servo_master: None,
            plan: Plan::EMPTY,
            lag: LagSupervisor::new(),
            smart_port: SmartPortManager::new(),
            ptp: PtpEngine::new(),
            aes50_aux: Aes50Aux::new(),
            net: NetStack::new(),
            web: WebServer::new(),
            config_store: ConfigStore::new(),
            mode: PortMode::SingleA,
            last_role: EffectivePortRole::Single(Port::A),
            last_links: LinkStatus { a_up: false, b_up: false },
            tri_ctrl_cache: 0,
            mac: Mac::ZERO,
            curve: GainCurve::LiveSafe,
            cal_half_db: 0,
            steps: [0; PREAMP_CHANNELS],
            q420_applied: [UNITY_Q420; PREAMP_CHANNELS],
            // One validity bit per preamp. Payloads with a cleared bit are never read.
    pending_gain: [(0, 0, 0); PREAMP_CHANNELS],
            pending_mask: 0,
            last_analog_ms: [0; 2],
            images: [[0; preamp::IMAGE_BYTES]; 2],
            images_valid: false,
            tx_buf: [0; MAX_FRAME],
            rx_buf: [0; MAX_FRAME],
            streams_dirty: false,
            aes67_shadow_dirty: false,
            programmed_token: 0,
            programmed_activation: None,
            last_armed_activation: None,
            last_100ms_tick: 0,
            last_link_ms: 0,
            last_ptp_off_ms: 0,
            beacon_cfg: BeaconCfg::OFF,
            last_probe_ms: 0,
            last_probe_st: 0,
            frozen_probes: 0,
            clock_stalls: 0,
            unmute_since: None,
            mute: MuteState::MutedNoClock,
            dig_mute: true,
            in_mute: false,
            sample_rate_hz: 48_000,
            conv_reinit_needed: false,
            reboot_at_ms: None,
            last_rx_len: 0,
            leds: StatusLeds::new(),
            identify_on: false,
            pll_fault_until_ms: None,
            last_a50_fresh_ok: false,
            last_pll_locked: true,
            beacon_corr_samples: 0,
            sync_best_rtt: i32::MAX,
            sync_best_offset: 0,
            sync_good_samples: 0,
            last_sync_us: u64::MAX,
            stats: Stats {
                rx_frames: 0,
                tx_frames: 0,
                tx_dropped: 0,
                beacon_updates: 0,
                nco_writes: 0,
                phase_jams: 0,
                rejected_streams: 0,
                probes_sent: 0,
                meter_snapshots: 0,
            },
        }
    }

    pub const fn tri_capable(&self) -> bool {
        self.tri_capable
    }
    pub fn node(&self) -> &CompactNodeCore {
        &self.node
    }
    pub fn port_mode(&self) -> PortMode {
        self.mode
    }
    pub fn port_role(&self) -> EffectivePortRole {
        self.smart_port.role()
    }
    pub fn config(&self) -> &DeviceConfig {
        self.config_store.applied()
    }
    pub fn plan(&self) -> &Plan {
        &self.plan
    }
    pub fn mute_state(&self) -> MuteState {
        self.mute
    }
    pub const fn beacon_corr_samples(&self) -> i32 {
        self.beacon_corr_samples
    }
    fn reset_beacon_cal(&mut self) {
        self.beacon_corr_samples = 0;
        self.sync_best_rtt = i32::MAX;
        self.sync_best_offset = 0;
        self.sync_good_samples = 0;
        self.last_sync_us = u64::MAX;
    }
    fn armed_beacon_st(&self) -> Option<u32> {
        if self.tri_capable {
            self.programmed_activation.map(|(_, st)| st)
        } else {
            None
        }
    }
    fn sync_master_beacon<F: FpgaPort>(&mut self, fpga: &mut F, allow_new_five: bool) {
        let allow_beacon = !self.tri_capable
            || self.config_store.applied().primary_proto == PrimaryProto::SoundGrid;
        if !allow_beacon || !self.node.is_clock_master() || !self.beacon_cfg.enable {
            return;
        }
        let (raw_state, raw_value) = self.node.clock().transition();
        let armed_st = self.armed_beacon_st();
        if raw_state == 5 && !allow_new_five && armed_st.is_none() {
            return;
        }
        let port = if self.tri_capable {
            self.smart_port.role().primary_eth()
        } else {
            self.mode.primary()
        };
        let (transition_state, transition_value) =
            resolve_beacon_transition(armed_st, raw_state, raw_value);
        let next = BeaconCfg {
            enable: true,
            vlan: self.beacon_cfg.vlan,
            port,
            transition_state,
            transition_value,
        };
        write_beacon_cfg(&mut self.beacon_cfg, &mut self.stats, fpga, next);
    }
    fn sync_clock_to_hw<F: FpgaPort>(&mut self, fpga: &mut F) {
        let (tick, st) = fpga.tick_and_st();
        let us = self.clock.advance(tick);
        self.node.clock_mut().sync_hardware_sample_time(us, st);
    }
    fn sync_clock_to_hw_at<F: FpgaPort>(&mut self, ts_tick: u64, fpga: &mut F) {
        let (now_tick, now_st) = fpga.tick_and_st();
        let _ = self.clock.advance(now_tick);
        let dt_ticks = now_tick.wrapping_sub(ts_tick);
        if dt_ticks < (1u64 << 31) {
            let tps: u64 = if matches!(self.sample_rate_hz, 88_200 | 96_000) {
                512
            } else {
                1024
            };
            let back_samples = ((dt_ticks + (tps / 2)) / tps) as u32;
            let st_at_rx = now_st.wrapping_sub(back_samples);
            let rx_us = self.clock.us_at(ts_tick);
            self.node.clock_mut().sync_hardware_sample_time(rx_us, st_at_rx);
        } else {
            let us = self.clock.us_at(now_tick);
            self.node.clock_mut().sync_hardware_sample_time(us, now_st);
        }
    }
    pub fn poll_status_leds<F: FpgaPort>(&mut self, now_ms: u32, fpga: &mut F) -> u32 {
        let fault_hold = if let Some(until) = self.pll_fault_until_ms {
            if until.wrapping_sub(now_ms) < 0x8000_0000 {
                true
            } else {
                self.pll_fault_until_ms = None;
                false
            }
        } else {
            false
        };
        let (act_a, act_b) = fpga.read_port_activity();
        self.leds.update(
            now_ms,
            LedInput {
                role: self.smart_port.role(),
                links: self.last_links,
                a50_fresh_ok: self.last_a50_fresh_ok,
                global_fault: self.tri_capable && (!self.last_pll_locked || fault_hold),
                identify: self.identify_on,
                act_a,
                act_b,
            },
        )
    }
    pub fn last_rx(&self) -> &[u8] {
        &self.rx_buf[..usize::from(self.last_rx_len).min(MAX_FRAME)]
    }

    pub fn init<F: FpgaPort, B: Board>(&mut self, dev: DsproS32, mac: Mac, fpga: &mut F, board: &mut B) {
        self.mac = mac;
        self.tri_capable = fpga.is_tri_capable();
        fpga.set_mac(mac.0);
        let now_ms = board.millis();
        let (tick, st) = fpga.tick_and_st();
        self.clock.set_44k1(false);
        self.clock.reset(tick);
        let now_us = self.clock.advance(tick);
        self.last_100ms_tick = tick;
        self.node.use_device(&dev, now_us);
        self.node.clock_mut().sync_hardware_sample_time(now_us, st);
        self.reset_beacon_cal();
        self.dev = Some(dev);
        self.servo = ClockServo::new();
        self.servo_master = None;
        fpga.set_nco_step(self.servo.step());
        self.beacon_cfg = BeaconCfg::OFF;
        fpga.set_beacon(BeaconCfg::OFF);
        self.mode = PortMode::SingleA;
        self.last_role = EffectivePortRole::Single(Port::A);
        self.last_links = fpga.link_status();
        fpga.set_port_mode(self.mode);
        for i in 0..HW_TX_STREAMS {
            fpga.write_tx_stream(i, &HwTxStream::DISABLED);
        }
        for i in 0..HW_RX_STREAMS {
            fpga.write_rx_stream(i, &HwRxStream::DISABLED);
        }
        fpga.set_shadow_token(0);
        fpga.arm_stream_swap(None);
        self.programmed_token = 0;
        self.programmed_activation = None;
        self.last_armed_activation = None;
        self.backend.gain_dirty = u32::MAX;
        self.images_valid = false;
        self.last_probe_ms = board.millis();
        self.last_probe_st = fpga.sample_time();
        self.frozen_probes = 0;
        self.mute = MuteState::MutedNoClock;
        self.dig_mute = true;
        self.in_mute = board.mute_switch_active();
        self.sample_rate_hz = 48_000;
        self.conv_reinit_needed = false;
        board.set_sample_rate(48_000);
        board.set_mute(self.mute);
        self.unmute_since = None;
        self.pending_mask = 0;
        self.last_analog_ms = [0; 2];
        self.reboot_at_ms = None;

        if self.tri_capable {
            let loaded = self.config_store.load(&mut BoardFlash(board));
            self.smart_port.init(mac.0, loaded.port_policy, loaded.aes50_master);
            self.ptp.init(mac.0, tick, loaded.clock_mode == ClockMode::Internal);
            self.aes50_aux.set_device_char(loaded.aes50_device_char);
            self.net.init(mac.0, loaded.ip_cfg, now_ms);
            self.web.reset();
            self.apply_tri_config(loaded, true, now_ms, tick, fpga, board);
        } else {
            self.backend.allow_sg_control = true;
        }

        self.apply_controls(now_ms, tick, fpga, board);
    }

    /// Apply a validated `DeviceConfig` at runtime and optionally schedule persistence.
    pub fn set_device_config<F: FpgaPort, B: Board>(
        &mut self,
        cfg: DeviceConfig,
        fpga: &mut F,
        board: &mut B,
    ) -> Result<ConfigApplyResult, ConfigError> {
        if !self.tri_capable {
            return Err(ConfigError::InvalidAes67Tx);
        }
        let prev = *self.config_store.applied();
        let changed = self.config_store.apply(cfg)?;
        let now_ms = board.millis();
        let now_tick = fpga.ticks();
        let primary_or_clock_changed =
            prev.primary_proto != cfg.primary_proto || prev.clock_mode != cfg.clock_mode;
        if changed {
            if prev.port_policy != cfg.port_policy || prev.aes50_master != cfg.aes50_master {
                self.smart_port.set_policy(cfg.port_policy, cfg.aes50_master);
            }
            if prev.ip_cfg != cfg.ip_cfg {
                self.net.apply_ip_config(cfg.ip_cfg, now_ms);
            }
            self.aes50_aux.set_device_char(cfg.aes50_device_char);
            self.apply_tri_config(cfg, primary_or_clock_changed, now_ms, now_tick, fpga, board);
        }
        let pend_gain = self.has_pending_gain(fpga);
        let save_st = self.config_store.save_if_needed(&mut BoardFlash(board), pend_gain);
        Ok(ConfigApplyResult {
            applied: true,
            saved: matches!(save_st, SaveStatus::Saved | SaveStatus::Clean) && self.config_store.is_saved(),
            deferred: save_st == SaveStatus::Deferred,
            save_ok: self.config_store.last_save_ok(),
        })
    }

    /// Factory reset persistent Flash config and re-apply defaults (USB-CDC `F`).
    pub fn factory_reset_config<F: FpgaPort, B: Board>(&mut self, fpga: &mut F, board: &mut B) -> bool {
        if !self.tri_capable {
            return false;
        }
        let ok = self.config_store.factory_reset(&mut BoardFlash(board));
        let cfg = *self.config_store.applied();
        let now_ms = board.millis();
        let now_tick = fpga.ticks();
        self.smart_port.set_policy(cfg.port_policy, cfg.aes50_master);
        self.net.apply_ip_config(cfg.ip_cfg, now_ms);
        self.aes50_aux.set_device_char(cfg.aes50_device_char);
        self.apply_tri_config(cfg, true, now_ms, now_tick, fpga, board);
        ok
    }

    fn apply_tri_config<F: FpgaPort, B: Board>(
        &mut self,
        cfg: DeviceConfig,
        clean_switch: bool,
        now_ms: u32,
        now_tick: u64,
        fpga: &mut F,
        board: &mut B,
    ) {
        if cfg.primary_proto != PrimaryProto::SoundGrid && self.sample_rate_hz != 48_000 {
            self.apply_sample_rate(48_000, fpga, board);
        }
        self.backend.allow_sg_control = cfg.primary_proto == PrimaryProto::SoundGrid;
        self.ptp.set_force_master(cfg.clock_mode == ClockMode::Internal);

        if clean_switch {
            self.prepare_switch(fpga, board);
            self.dig_mute = true;
            self.mute = MuteState::Muted;
            board.set_mute(MuteState::Muted);
            self.unmute_since = None;
            self.backend.phantom.cancel_pending();
            self.aes50_aux.reset_rx();

            if cfg.clock_mode == ClockMode::Internal || cfg.primary_proto == PrimaryProto::Aes50 {
                self.servo.enter_internal();
            } else if cfg.primary_proto == PrimaryProto::Aes67 {
                self.servo.enter_soe();
            }
            if cfg.primary_proto != PrimaryProto::SoundGrid && self.beacon_cfg.enable {
                let next = BeaconCfg {
                    enable: false,
                    transition_state: 0,
                    transition_value: 1,
                    ..self.beacon_cfg
                };
                write_beacon_cfg(&mut self.beacon_cfg, &mut self.stats, fpga, next);
            }
            self.write_tri_ctrl(fpga, true);
            fpga.write_smart_clr(SMART_CLR_PLL_UNLOCK | SMART_CLR_AUX_OVF);
        } else {
            self.write_tri_ctrl(fpga, false);
        }

        fpga.write_aes67_src_ip(self.net.ip());
        fpga.write_aes67_tx_mcast(cfg.aes67_tx_cfg.base_mcast);
        let (eff_en, eff_pm) = self.effective_aes67_tx_masks(cfg.aes67_tx_cfg);
        fpga.write_aes67_tx_cfg(eff_en, eff_pm, cfg.aes67_tx_cfg.pt, cfg.aes67_tx_cfg.udp_port);

        let (sync_tick, st_now) = fpga.tick_and_st();
        let _ = now_tick;
        fpga.write_aes67_tx_ptp_off(self.ptp.tx_ptp_offset(sync_tick));
        let rx_off = self.ptp.rx_ptp_offset(sync_tick, st_now);
        for (idx, slot) in cfg.aes67_rx_slots.iter().enumerate() {
            let en = slot.enable && cfg.primary_proto == PrimaryProto::Aes67;
            fpga.write_aes67_rx_slot(
                idx,
                en,
                slot.mcast_ip,
                slot.udp_port,
                slot.base_ch,
                slot.ch_count,
                slot.latency_samples,
                slot.pt,
                rx_off,
            );
        }
        self.net.sync_multicast_groups(
            &cfg.aes67_tx_cfg,
            &cfg.aes67_rx_slots,
            self.smart_port.role(),
            fpga,
            &mut self.tx_buf,
        );
        self.streams_dirty = true;
        self.aes67_shadow_dirty = true;
        self.last_ptp_off_ms = now_ms;
    }

    fn effective_aes67_tx_masks(&self, tx_cfg: crate::config::Aes67TxConfig) -> (u8, u8) {
        let role = self.smart_port.role();
        let mut en = tx_cfg.enable_mask & 0x0F;
        let mut pm = tx_cfg.port_mask & 0x0F;
        if self.net.ip() == [0; 4] || self.sample_rate_hz != 48_000 {
            return (0, pm);
        }
        if !role.is_dual_lag() {
            let p = role.primary_eth();
            pm = if p == Port::B { 0x0F } else { 0x00 };
        }
        for s in 0..4u8 {
            let port = if (pm & (1 << s)) != 0 { Port::B } else { Port::A };
            if !role.can_tx(port) {
                en &= !(1 << s);
            }
        }
        (en, pm)
    }

    pub const fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    const fn rate_ctrl_bits(&self) -> u32 {
        match self.sample_rate_hz {
            44_100 => TRI_RATE_44K1,
            88_200 => TRI_RATE_DBL | TRI_RATE_44K1,
            96_000 => TRI_RATE_DBL,
            _ => 0,
        }
    }

    fn prepare_switch<F: FpgaPort, B: Board>(&mut self, fpga: &mut F, board: &mut B) {
        self.check_mute_press(fpga, board);
        if self.tri_capable && self.mute == MuteState::Running {
            fpga.write_tri_ctrl(self.tri_ctrl_cache | TRI_FADE_OUT);
            board.wait_for_fade();
            self.check_mute_press(fpga, board);
        }
    }

    fn apply_sample_rate<F: FpgaPort, B: Board>(&mut self, hz: u32, fpga: &mut F, board: &mut B) {
        let rate = match hz {
            44_100 | 48_000 | 88_200 | 96_000 => hz,
            _ => return,
        };
        if rate == self.sample_rate_hz {
            return;
        }
        // AES50 only supports 48 kHz; never leave 48 kHz while AES50 is primary or active.
        if self.tri_capable
            && rate != 48_000
            && (self.config_store.applied().primary_proto == PrimaryProto::Aes50
                || self.smart_port.role().aes50_info().is_some())
        {
            return;
        }
        self.prepare_switch(fpga, board);
        self.sample_rate_hz = rate;
        self.conv_reinit_needed = true;
        self.unmute_since = None;
        self.dig_mute = true;
        if self.mute == MuteState::Running {
            self.mute = MuteState::Muted;
            board.set_mute(MuteState::Muted);
        }
        board.set_sample_rate(rate);
        self.clock.set_44k1(matches!(rate, 44_100 | 88_200));
        self.servo.set_sample_rate(rate);
        self.ptp.set_sample_rate(rate);
        self.smart_port.set_aes50_allowed(rate == 48_000);
        fpga.set_nco_step(self.servo.step());
        self.stats.nco_writes += 1;
        self.reset_beacon_cal();
        self.sync_clock_to_hw(fpga);
        self.write_tri_ctrl(fpga, true);
        self.streams_dirty = true;
        self.aes67_shadow_dirty = true;
    }

    fn write_tri_ctrl<F: FpgaPort>(&mut self, fpga: &mut F, pulse_ring_clear: bool) {
        if !self.tri_capable {
            return;
        }
        let cfg = *self.config_store.applied();
        let hw = PortHwState {
            links: self.last_links,
            smart_stat: 0,
            smart_bcast: 0,
            ctrl_drops: 0,
        };
        let role = self.smart_port.role();
        let _ = hw;
        let mut w = (cfg.primary_proto as u32) & TRI_PRIMARY_MASK;
        if let Some((a50_port, master, _trial)) = role.aes50_info() {
            w |= TRI_AES50_EN;
            if a50_port == Port::B {
                w |= TRI_AES50_PORT_B;
            }
            if master {
                w |= TRI_AES50_MODE_MASTER;
            }
            if cfg.primary_proto == PrimaryProto::Aes50
                && cfg.clock_mode == ClockMode::Auto
                && !master
            {
                w |= TRI_CLK_SRC_AES50;
            }
        }
        if cfg.aes67_tx_cfg.enable_mask != 0 && self.net.ip() != [0; 4] {
            w |= TRI_AES67_TX_EN;
        }
        if role.is_bridge() && !self.smart_port.breaker_locked() {
            w |= TRI_SWITCH_FWD_EN;
        }
        w |= TRI_IP_CTRL_RX_EN;
        if self.sample_rate_hz == 48_000
            && matches!(
                cfg.port_policy,
                PortPolicy::AutoSafe | PortPolicy::Aes50OnA | PortPolicy::Aes50OnB
            )
        {
            w |= TRI_AES50_CLK_RX_EN;
        }
        if self.dig_mute || matches!(role, EffectivePortRole::Aes50 { trial: true, .. }) {
            w |= TRI_DIG_MUTE;
        }
        if self.in_mute {
            w |= TRI_IN_MUTE;
        }
        w |= self.rate_ctrl_bits();
        if role.sg_rx_masked(Port::A) {
            w |= TRI_SG_RX_MASK_A;
        }
        if role.sg_rx_masked(Port::B) {
            w |= TRI_SG_RX_MASK_B;
        }
        if pulse_ring_clear {
            w |= TRI_RING_CLR_REQ;
        }
        if w != self.tri_ctrl_cache || pulse_ring_clear {
            self.tri_ctrl_cache = w & !TRI_RING_CLR_REQ;
            fpga.write_tri_ctrl(w);
        }
    }

    fn apply_port_directives<F: FpgaPort>(&mut self, dir: PortHwDirectives, fpga: &mut F) {
        fpga.set_port_enables(dir.a_tx, dir.b_tx, dir.a_rx, dir.b_rx);
        if dir.clear_mask != 0 {
            fpga.write_smart_clr(dir.clear_mask);
        }
        let cfg = *self.config_store.applied();
        let mut w = (cfg.primary_proto as u32) & TRI_PRIMARY_MASK;
        if dir.aes50_en {
            w |= TRI_AES50_EN;
            if dir.aes50_port == Port::B {
                w |= TRI_AES50_PORT_B;
            }
            if dir.aes50_master {
                w |= TRI_AES50_MODE_MASTER;
            }
            if cfg.primary_proto == PrimaryProto::Aes50
                && cfg.clock_mode == ClockMode::Auto
                && !dir.aes50_master
            {
                w |= TRI_CLK_SRC_AES50;
            }
        }
        if cfg.aes67_tx_cfg.enable_mask != 0 && self.net.ip() != [0; 4] {
            w |= TRI_AES67_TX_EN;
        }
        if dir.switch_fwd_en {
            w |= TRI_SWITCH_FWD_EN;
        }
        w |= TRI_IP_CTRL_RX_EN;
        if dir.aes50_clk_rx_en {
            w |= TRI_AES50_CLK_RX_EN;
        }
        if dir.probe_clk_en_a {
            w |= TRI_A50A_PROBE_CLK_EN;
        }
        if dir.probe_clk_en_b {
            w |= TRI_A50B_PROBE_CLK_EN;
        }
        if dir.probe_pair {
            w |= TRI_A50_PROBE_PAIR;
        }
        if dir.sg_rx_mask_a {
            w |= TRI_SG_RX_MASK_A;
        }
        if dir.sg_rx_mask_b {
            w |= TRI_SG_RX_MASK_B;
        }
        if self.dig_mute || matches!(self.smart_port.role(), EffectivePortRole::Aes50 { trial: true, .. }) {
            w |= TRI_DIG_MUTE;
        }
        if self.in_mute {
            w |= TRI_IN_MUTE;
        }
        w |= self.rate_ctrl_bits();
        if w != self.tri_ctrl_cache {
            self.tri_ctrl_cache = w;
            fpga.write_tri_ctrl(w);
        }
    }

    // Assertion only. Never wait for switch debounce or a network batch before
    // silencing the input and output paths. Release stays in update_mute with the clock interlocks.
    fn check_mute_press<F: FpgaPort, B: Board>(&mut self, fpga: &mut F, board: &mut B) {
        if !board.mute_switch_active() {
            return;
        }
        self.unmute_since = None;
        if self.tri_capable && (!self.in_mute || !self.dig_mute) {
            self.in_mute = true;
            self.dig_mute = true;
            // Preserve port and clock settings. The cache excludes the ring-clear pulse.
            self.tri_ctrl_cache |= TRI_IN_MUTE | TRI_DIG_MUTE;
            fpga.write_tri_ctrl(self.tri_ctrl_cache);
        }
        if self.mute == MuteState::Running {
            self.mute = MuteState::Muted;
            board.set_mute(self.mute);
        }
    }

    pub fn poll<F: FpgaPort, B: Board>(&mut self, fpga: &mut F, board: &mut B) {
        self.check_mute_press(fpga, board);
        let now_ms = board.millis();
        // SysTick runs independently of the FPGA sample clock and PLL lock flag.
        if self.tri_capable && now_ms.wrapping_sub(self.last_probe_ms) >= 50 {
            let st = fpga.sample_time();
            self.last_probe_ms = now_ms;
            if st != self.last_probe_st {
                self.frozen_probes = 0;
            } else if self.frozen_probes < 2 {
                self.frozen_probes += 1;
                if self.frozen_probes == 2 {
                    self.clock_stalls = self.clock_stalls.wrapping_add(1);
                    self.unmute_since = None;
                    self.conv_reinit_needed = true;
                    self.dig_mute = true;
                    self.in_mute = true;
                    self.tri_ctrl_cache |= TRI_IN_MUTE | TRI_DIG_MUTE;
                    fpga.write_tri_ctrl(self.tri_ctrl_cache);
                    self.mute = MuteState::MutedNoClock;
                    board.set_mute(self.mute);
                }
            }
            self.last_probe_st = st;
        }
        let now_tick = fpga.ticks();
        let now_us = self.clock.advance(now_tick);

        if let Some(t) = self.reboot_at_ms {
            if now_ms.wrapping_sub(t) < (1u32 << 31) {
                board.request_reboot();
            }
        }

        let primary_proto = self.config_store.applied().primary_proto;
        let clock_mode = self.config_store.applied().clock_mode;
        let port = if self.tri_capable {
            self.smart_port.role().primary_eth()
        } else {
            self.mode.primary()
        };

        for i in 0..MAX_RX_PER_POLL {
            if i != 0 {
                self.check_mute_press(fpga, board);
            }
            let Some(meta) = fpga.rx_pop(&mut self.rx_buf) else {
                break;
            };
            self.check_mute_press(fpga, board);
            self.last_rx_len = meta.len as u16;
            self.stats.rx_frames += 1;
            let len = meta.len;

            if !self.tri_capable {
                let frame = &self.rx_buf[..len];
                if frame.len() >= 14 && frame[12..14] == lag::PROBE_ETHERTYPE.to_be_bytes() {
                    self.lag.on_probe(now_ms, self.mac.0, meta.port, frame);
                    continue;
                }
                self.handle_sg_frame(meta.port, meta.ts_tick, len, port, true, true, fpga);
                continue;
            }

            if len < 14 {
                continue;
            }
            let ethertype = u16::from_be_bytes([self.rx_buf[12], self.rx_buf[13]]);
            match ethertype {
                0x88B5 => {
                    self.lag.on_probe(now_ms, self.mac.0, meta.port, &self.rx_buf[..len]);
                }
                0x8809 | 0x0806 | 0x0800 => {
                    let hw = PortHwState {
                        links: self.last_links,
                        smart_stat: fpga.read_smart_stat(),
                        smart_bcast: fpga.read_smart_bcast(),
                        ctrl_drops: fpga.ctrl_drop_count(),
                    };
                    if let Some(offer) =
                        self.smart_port.on_rx_frame(now_ms, meta.port, &self.rx_buf[..len], hw)
                    {
                        self.net.on_smart_port_dhcp_offer(now_ms, offer);
                    }
                    if ethertype != 0x8809 {
                        let role = self.smart_port.role();
                        let ev = self.net.on_rx_frame(
                            now_ms,
                            meta.port,
                            &self.rx_buf[..len],
                            role,
                            fpga,
                            &mut self.tx_buf,
                        );
                        match ev {
                            NetRxEvent::Handled => {}
                            NetRxEvent::PtpUdp { payload_off, payload_len } => {
                                let out = self.ptp.on_udp(
                                    now_ms,
                                    meta.ts_tick,
                                    &self.rx_buf[payload_off..payload_off + payload_len],
                                );
                                self.handle_ptp_outcome(out, now_tick, fpga);
                            }
                            NetRxEvent::HttpTcp {
                                src_mac,
                                src_ip,
                                tcp_off,
                                tcp_len,
                                rx_port,
                            } => {
                                let our_mac = self.mac.0;
                                let our_ip = self.net.ip();
                                self.dispatch_http_tcp(
                                    now_ms,
                                    now_tick,
                                    our_mac,
                                    our_ip,
                                    src_mac,
                                    src_ip,
                                    rx_port,
                                    tcp_off,
                                    tcp_len,
                                    role,
                                    fpga,
                                    board,
                                );
                            }
                        }
                    }
                }
                _ => {
                    // SoundGrid (`0x8908` / VLAN-tagged): drop frames arriving on masked standby port.
                    if self.smart_port.role().sg_rx_masked(meta.port) {
                        continue;
                    }
                    let sg_primary = primary_proto == PrimaryProto::SoundGrid;
                    let sg_clock = sg_primary && clock_mode == ClockMode::Auto;
                    self.handle_sg_frame(meta.port, meta.ts_tick, len, port, sg_primary, sg_clock, fpga);
                }
            }
        }

        {
            let allow_beacon = !self.tri_capable || primary_proto == PrimaryProto::SoundGrid;
            let armed_beacon_st = self.armed_beacon_st();
            let mut emit = Emit {
                fpga: &mut *fpga,
                buf: &mut self.tx_buf,
                mac: self.mac,
                port,
                allow_beacon,
                armed_beacon_st,
                beacon_cfg: &mut self.beacon_cfg,
                stats: &mut self.stats,
            };
            let ev = self.node.tick(now_us, |tx| emit.send(tx));
            self.on_event(ev, fpga);
        }

        let desired_rate = if self.tri_capable && primary_proto != PrimaryProto::SoundGrid {
            48_000
        } else {
            let r = self.node.sample_rate();
            if r != 0 { r } else { self.sample_rate_hz }
        };
        if desired_rate != self.sample_rate_hz {
            self.apply_sample_rate(desired_rate, fpga, board);
        }

        let ticks_100ms = if self.clock.is_44k1() {
            TICKS_PER_100MS_44K1
        } else {
            TICKS_PER_100MS
        };
        let dt_100ms = now_tick.wrapping_sub(self.last_100ms_tick);
        if dt_100ms > (1u64 << 63) {
            self.last_100ms_tick = now_tick;
        } else if dt_100ms > 10 * ticks_100ms {
            self.last_100ms_tick = now_tick;
            if let Some(s) = self.servo.on_100ms() {
                fpga.set_nco_step(s);
                self.stats.nco_writes += 1;
            }
        } else {
            while now_tick.wrapping_sub(self.last_100ms_tick) >= ticks_100ms {
                self.last_100ms_tick = self.last_100ms_tick.wrapping_add(ticks_100ms);
                if let Some(s) = self.servo.on_100ms() {
                    fpga.set_nco_step(s);
                    self.stats.nco_writes += 1;
                }
            }
        }

        if !self.tri_capable {
            if now_ms.wrapping_sub(self.last_link_ms) >= LINK_POLL_MS || self.last_link_ms == 0 {
                self.last_link_ms = now_ms;
                let links = fpga.link_status();
                self.last_links = links;
                let mac = self.mac;
                let tx_buf = &mut self.tx_buf;
                let stats = &mut self.stats;
                let mode = self.lag.poll(now_ms, links, &mut |nonce| {
                    if let Some(n) = lag::encode_probe(mac.0, nonce, tx_buf) {
                        fpga.tx_send(&tx_buf[..n], TxDesc { port: Port::A, patch_st_at: None });
                        stats.probes_sent += 1;
                    }
                });
                if mode != self.mode {
                    self.mode = mode;
                    fpga.set_port_mode(mode);
                    if self.beacon_cfg.enable && self.beacon_cfg.port != mode.primary() {
                        let next = BeaconCfg {
                            port: mode.primary(),
                            ..self.beacon_cfg
                        };
                        write_beacon_cfg(&mut self.beacon_cfg, stats, fpga, next);
                    }
                    self.streams_dirty = true;
                }
            }
        } else {
            // Single-step MDIO polling (1 register read per ~25 ms).
            if now_ms.wrapping_sub(self.last_link_ms) >= MDIO_STEP_MS || self.last_link_ms == 0 {
                self.last_link_ms = now_ms;
                self.last_links = fpga.poll_link_step();
            }
            let hw = PortHwState {
                links: self.last_links,
                smart_stat: fpga.read_smart_stat(),
                smart_bcast: fpga.read_smart_bcast(),
                ctrl_drops: fpga.ctrl_drop_count(),
            };
            let net_disc_xid = self.net.discovering_xid();
            self.smart_port.set_net_discover_xid(net_disc_xid);
            // A staggered PHY read may have sampled both links down without
            // a mute transition. Restore the running guard before probing.
            if self.mute == MuteState::Running && (hw.links.a_up || hw.links.b_up) {
                self.smart_port.mark_running();
            }
            let dir = self.smart_port.poll(now_ms, hw);
            let new_role = self.smart_port.role();
            self.apply_port_directives(dir, fpga);
            let (probe_sent, sent_mac_m_xid) = self.smart_port.flush_tx_probe(fpga, &mut self.tx_buf);
            if probe_sent {
                self.stats.probes_sent += 1;
            }
            if let Some(xid) = sent_mac_m_xid {
                self.net.on_smart_port_discover_sent(now_ms, xid);
            }

            if new_role != self.last_role {
                self.last_role = new_role;
                self.mode = match new_role {
                    EffectivePortRole::Lacp { .. } | EffectivePortRole::StaticLag { .. } => {
                        PortMode::Dual
                    }
                    EffectivePortRole::Single(Port::B)
                    | EffectivePortRole::Probing { active: Port::B }
                    | EffectivePortRole::ActiveStandby { active: Port::B, .. }
                    | EffectivePortRole::Aes50 { eth_port: Port::B, .. } => PortMode::SingleB,
                    _ => PortMode::SingleA,
                };
                if self.beacon_cfg.enable && self.beacon_cfg.port != new_role.primary_eth() {
                    let next = BeaconCfg {
                        port: new_role.primary_eth(),
                        ..self.beacon_cfg
                    };
                    write_beacon_cfg(&mut self.beacon_cfg, &mut self.stats, fpga, next);
                }
                self.streams_dirty = true;
                self.aes67_shadow_dirty = true;
            }

            let cfg_copy = *self.config_store.applied();
            let has_link = self.last_links.a_up || self.last_links.b_up;
            let suppress_discover = !has_link || self.smart_port.is_dhcp_dual_probe();
            self.net.poll_inner(
                now_ms,
                new_role,
                &cfg_copy.aes67_tx_cfg,
                self.ptp.gm_clock_id(),
                suppress_discover,
                fpga,
                &mut self.tx_buf,
            );
            if self.net.take_ip_changed() {
                let new_ip = self.net.ip();
                fpga.write_aes67_src_ip(new_ip);
                if new_ip == [0; 4] {
                    self.web.reset();
                }
                self.write_tri_ctrl(fpga, false);
                self.aes67_shadow_dirty = true;
            }

            self.ptp.poll(
                now_ms,
                now_tick,
                self.net.ip(),
                new_role.primary_eth(),
                fpga,
                &mut self.tx_buf,
            );
            if now_ms.wrapping_sub(self.last_ptp_off_ms) >= 100 {
                self.last_ptp_off_ms = now_ms;
                if cfg_copy.primary_proto == PrimaryProto::Aes67 {
                    let (sync_tick, st_now) = fpga.tick_and_st();
                    fpga.write_aes67_tx_ptp_off(self.ptp.tx_ptp_offset(sync_tick));
                    let rx_off = self.ptp.rx_ptp_offset(sync_tick, st_now);
                    for idx in 0..4 {
                        if cfg_copy.aes67_rx_slots[idx].enable {
                            fpga.write_aes67_rx_off(idx, rx_off);
                        }
                    }
                } else {
                    fpga.write_aes67_tx_ptp_off(self.ptp.tx_ptp_offset(now_tick));
                }
            }

            self.web.poll(
                now_ms,
                self.mac.0,
                self.net.ip(),
                new_role,
                fpga,
                &mut self.tx_buf,
            );

            let trial = matches!(new_role, EffectivePortRole::Aes50 { trial: true, .. });
            let allow_aux_commit = cfg_copy.primary_proto == PrimaryProto::Aes50 && !trial;
            if let Some(commit) = self.aes50_aux.poll(
                now_ms,
                cfg_copy.primary_proto,
                allow_aux_commit,
                &self.steps,
                self.backend.phantom.applied(),
                fpga,
                &mut self.tx_buf,
            ) {
                for ch in 0..PREAMP_CHANNELS {
                    self.backend.set_direct_step(ch, commit.steps[ch]);
                    self.backend
                        .phantom
                        .request(ch, (commit.phantom_mask & (1u32 << ch)) != 0);
                }
            }
        }

        self.check_mute_press(fpga, board);
        self.sync_streams(fpga);

        self.apply_controls(now_ms, now_tick, fpga, board);
        if let Some(on) = self.backend.identify.take() {
            self.identify_on = on;
            board.set_identify(on);
        }

        if self.tri_capable && self.config_store.save_pending() {
            self.check_mute_press(fpga, board);
            let pend = self.has_pending_gain(fpga);
            let _ = self.config_store.save_if_needed(&mut BoardFlash(board), pend);
        }

        self.update_mute(board.millis(), fpga, board);
        board.feed_watchdog();
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_sg_frame<F: FpgaPort>(
        &mut self,
        _rx_port: Port,
        ts_tick: u64,
        len: usize,
        tx_port: Port,
        sg_primary: bool,
        sg_clock: bool,
        fpga: &mut F,
    ) {
        let frame = &self.rx_buf[..len];
        let Some(eth) = parse_eth_frame(frame) else {
            return;
        };
        if self.dev.is_none() {
            return;
        }

        if let Some((pid, flags)) = tunnel_request(eth.payload) {
            if DsproS32::wants_meters(pid, flags) {
                let mut raw = [0u32; METER_SLOTS];
                fpga.read_meters(&mut raw);
                self.backend.meters_in.copy_from_slice(&raw[..METER_INPUTS]);
                self.backend.meters_out.copy_from_slice(&raw[METER_INPUTS..]);
                self.stats.meter_snapshots += 1;
            }
        }

        let sync_op = sync_opcode(eth.payload);
        if sg_clock {
            if let Some((st, beacon_rate)) = beacon_sample_time_and_rate(eth.payload) {
                let rate_ok = beacon_rate == 0 || beacon_rate == self.sample_rate_hz;
                let from_master = rate_ok
                    && !self.node.is_clock_master()
                    && self.node.clock_master().map(|m| m.mac) == Some(eth.src);
                if from_master {
                    let st_adj = st.wrapping_add(self.beacon_corr_samples as u32);
                    match self.servo.on_master_beacon(ts_tick, st_adj) {
                        BeaconOutcome::Referenced | BeaconOutcome::Rejam => {
                            fpga.load_sample_time(ts_tick, st_adj);
                            let rx_us = self.clock.us_at(ts_tick);
                            self.node.clock_mut().sync_hardware_sample_time(rx_us, st_adj);
                            self.stats.phase_jams += 1;
                        }
                        BeaconOutcome::Step(s) => {
                            fpga.set_nco_step(s);
                            self.stats.nco_writes += 1;
                        }
                        BeaconOutcome::Ignored
                        | BeaconOutcome::Accumulated
                        | BeaconOutcome::Rejected => {}
                    }
                }
            }
        }

        if sync_op == Some(OP_SYNC_UNICAST) && self.node.is_clock_master() {
            self.sync_clock_to_hw_at(ts_tick, fpga);
        }

        let frame = &self.rx_buf[..len];
        let Some(eth) = parse_eth_frame(frame) else {
            return;
        };
        let armed_beacon_st = self.armed_beacon_st();
        let Some(dev) = self.dev.as_mut() else {
            return;
        };

        let at_us = self.clock.us_at(ts_tick);
        let mut emit = Emit {
            fpga: &mut *fpga,
            buf: &mut self.tx_buf,
            mac: self.mac,
            port: tx_port,
            allow_beacon: sg_primary,
            armed_beacon_st,
            beacon_cfg: &mut self.beacon_cfg,
            stats: &mut self.stats,
        };
        let ev = self
            .node
            .handle_frame_for(&eth, at_us, dev, &mut self.backend, |tx| emit.send(tx));

        if sg_clock && sync_op == Some(OP_SYNC_03) && !self.node.is_clock_master() {
            if let Some(m) = self.node.clock().last_sync_measurement() {
                if m.at_us != self.last_sync_us {
                    self.last_sync_us = m.at_us;
                    if (0..=48).contains(&m.rtt_samples) {
                        let off = m.est_master_st.wrapping_sub(m.t4) as i32;
                        if off.abs() <= 128 {
                            self.sync_good_samples = self.sync_good_samples.saturating_add(1);
                            if m.rtt_samples < self.sync_best_rtt {
                                self.sync_best_rtt = m.rtt_samples;
                                self.sync_best_offset = off;
                            }
                        }
                    }
                }
            }
        }

        self.on_event(ev, fpga);
    }

    fn handle_ptp_outcome<F: FpgaPort>(&mut self, out: PtpOutcome, now_tick: u64, fpga: &mut F) {
        let cfg = *self.config_store.applied();
        match out {
            PtpOutcome::None => {}
            PtpOutcome::Stepped => {
                if cfg.primary_proto == PrimaryProto::Aes67 {
                    let (sync_tick, st_now) = fpga.tick_and_st();
                    fpga.write_aes67_tx_ptp_off(self.ptp.tx_ptp_offset(sync_tick));
                    let rx_off = self.ptp.rx_ptp_offset(sync_tick, st_now);
                    for idx in 0..4 {
                        if cfg.aes67_rx_slots[idx].enable {
                            fpga.write_aes67_rx_off(idx, rx_off);
                        }
                    }
                } else {
                    fpga.write_aes67_tx_ptp_off(self.ptp.tx_ptp_offset(now_tick));
                }
            }
            PtpOutcome::PhaseErrorTicks(err_ticks) => {
                if cfg.primary_proto == PrimaryProto::Aes67 && cfg.clock_mode == ClockMode::Auto {
                    if let Some(step) = self.servo.on_phase_error_ticks(err_ticks) {
                        fpga.set_nco_step(step);
                        self.stats.nco_writes += 1;
                    }
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn dispatch_http_tcp<F: FpgaPort, B: Board>(
        &mut self,
        now_ms: u32,
        now_tick: u64,
        our_mac: [u8; 6],
        our_ip: [u8; 4],
        src_mac: [u8; 6],
        src_ip: [u8; 4],
        rx_port: Port,
        tcp_off: usize,
        tcp_len: usize,
        role: EffectivePortRole,
        fpga: &mut F,
        board: &mut B,
    ) {
        // Borrow disjoint fields via BridgeCb to avoid copying WebServer (~1.7 KiB) on stack.
        let mut pending_cfg: Option<DeviceConfig> = None;
        let mut pending_preamp: Option<(u8, Option<i8>, Option<bool>)> = None;
        let mut reboot_req = false;

        let smart_stat = fpga.read_smart_stat();
        let smart_bcast = fpga.read_smart_bcast();
        let a67_counts = fpga.read_aes67_counts();
        let snap = WebSnapshot {
            cfg: *self.config_store.applied(),
            role,
            links: self.last_links,
            ip: our_ip,
            mask: self.net.mask(),
            gw: self.net.gw(),
            mac: our_mac,
            mute: self.mute,
            pll_locked: (smart_stat & SMART_PLL_LOCKED) != 0,
            ptp_role: self.ptp.role(),
            aes50_ok: (smart_bcast & BCAST_A50_FRESH_OK) != 0,
            saved: self.config_store.is_saved(),
            save_ok: self.config_store.last_save_ok(),
            cfg_seq: self.config_store.seq(),
            gains: self.backend.gain_db,
            phantom: self.backend.phantom.applied(),
            aes67_counts: a67_counts,
        };

        let mut pend_gain = self.pending_mask != 0;
        if self.tri_capable {
            let (_, pb0, pb1) = fpga.read_gain_exec();
            pend_gain = pend_gain || pb0 || pb1;
        }

        struct BridgeCb<'a, B: Board> {
            snap: WebSnapshot,
            store: &'a mut ConfigStore,
            board: &'a mut B,
            pend_gain: bool,
            pending_cfg: &'a mut Option<DeviceConfig>,
            pending_preamp: &'a mut Option<(u8, Option<i8>, Option<bool>)>,
            reboot_req: &'a mut bool,
        }

        impl<B: Board> WebCallbacks for BridgeCb<'_, B> {
            fn snapshot(&self) -> WebSnapshot {
                self.snap
            }
            fn apply_config(&mut self, cfg: DeviceConfig) -> ConfigApplyResult {
                let Ok(changed) = self.store.apply(cfg) else {
                    return ConfigApplyResult {
                        applied: false,
                        saved: self.store.is_saved(),
                        deferred: false,
                        save_ok: self.store.last_save_ok(),
                    };
                };
                if changed {
                    *self.pending_cfg = Some(*self.store.applied());
                }
                let save_st = self.store.save_if_needed(&mut BoardFlash(self.board), self.pend_gain);
                ConfigApplyResult {
                    applied: true,
                    saved: matches!(save_st, SaveStatus::Saved | SaveStatus::Clean)
                        && self.store.is_saved(),
                    deferred: save_st == SaveStatus::Deferred,
                    save_ok: self.store.last_save_ok(),
                }
            }
            fn set_preamp(&mut self, ch: u8, gain_db: Option<i8>, phantom: Option<bool>) -> Result<(), ()> {
                if self.snap.cfg.primary_proto != PrimaryProto::Aes67 {
                    return Err(());
                }
                *self.pending_preamp = Some((ch, gain_db, phantom));
                Ok(())
            }
            fn schedule_reboot(&mut self) {
                *self.reboot_req = true;
            }
        }

        let mut cb = BridgeCb {
            snap,
            store: &mut self.config_store,
            board,
            pend_gain,
            pending_cfg: &mut pending_cfg,
            pending_preamp: &mut pending_preamp,
            reboot_req: &mut reboot_req,
        };

        self.web.on_tcp(
            now_ms,
            our_mac,
            our_ip,
            src_mac,
            src_ip,
            rx_port,
            &self.rx_buf[tcp_off..tcp_off + tcp_len],
            role,
            fpga,
            &mut self.tx_buf,
            &mut cb,
        );

        if let Some(cfg) = pending_cfg {
            let prev = snap.cfg;
            let clean = prev.primary_proto != cfg.primary_proto || prev.clock_mode != cfg.clock_mode;
            if prev.port_policy != cfg.port_policy || prev.aes50_master != cfg.aes50_master {
                self.smart_port.set_policy(cfg.port_policy, cfg.aes50_master);
            }
            if prev.ip_cfg != cfg.ip_cfg {
                self.net.apply_ip_config(cfg.ip_cfg, now_ms);
            }
            self.aes50_aux.set_device_char(cfg.aes50_device_char);
            self.apply_tri_config(cfg, clean, now_ms, now_tick, fpga, board);
        }
        if let Some((ch, gain_db, phantom)) = pending_preamp {
            if let Some(db) = gain_db {
                self.backend.set_db(usize::from(ch), db);
            }
            if let Some(on) = phantom {
                self.backend.phantom.request(usize::from(ch), on);
            }
        }
        if reboot_req {
            self.reboot_at_ms = Some(now_ms.wrapping_add(REBOOT_FLUSH_MS));
        }
    }

    fn on_event<F: FpgaPort>(&mut self, ev: Option<NodeEvent>, fpga: &mut F) {
        let sg_clock = !self.tri_capable
            || (self.config_store.applied().primary_proto == PrimaryProto::SoundGrid
                && self.config_store.applied().clock_mode == ClockMode::Auto);
        match ev {
            Some(NodeEvent::Clock(ClockEvent::PromotedToMaster { .. })) => {
                if sg_clock && self.servo.mode() != ServoMode::Internal {
                    self.servo.enter_internal();
                }
                self.servo_master = Some(self.mac);
                self.reset_beacon_cal();
                self.sync_clock_to_hw(fpga);
                self.streams_dirty = true;
            }
            Some(NodeEvent::Clock(
                ClockEvent::MasterAnnounced { master, .. }
                | ClockEvent::StoodDown { new_master: master, .. },
            )) => {
                let same = self.servo_master == Some(master.mac)
                    && (!sg_clock || self.servo.mode() != ServoMode::Internal);
                if sg_clock && !same {
                    self.servo.enter_soe();
                }
                if !same {
                    self.servo_master = Some(master.mac);
                    self.reset_beacon_cal();
                    self.streams_dirty = true;
                }
                if self.beacon_cfg.enable {
                    let next = BeaconCfg {
                        enable: false,
                        transition_state: 0,
                        transition_value: 1,
                        ..self.beacon_cfg
                    };
                    write_beacon_cfg(&mut self.beacon_cfg, &mut self.stats, fpga, next);
                }
            }
            Some(NodeEvent::Clock(ClockEvent::Locked { .. })) => {
                if sg_clock && self.sync_good_samples >= 3 && self.sync_best_offset.abs() >= 2 {
                    let next_corr = (self.beacon_corr_samples + self.sync_best_offset).clamp(-128, 128);
                    let delta = next_corr - self.beacon_corr_samples;
                    if delta != 0 {
                        self.beacon_corr_samples = next_corr;
                        let (tk, cur_st) = fpga.tick_and_st();
                        let adj_st = cur_st.wrapping_add(delta as u32);
                        fpga.load_sample_time(tk, adj_st);
                        let us = self.clock.advance(tk);
                        self.node.clock_mut().sync_hardware_sample_time(us, adj_st);
                        self.servo.shift_reference_samples(delta);
                        self.stats.phase_jams += 1;
                    }
                }
                self.streams_dirty = true;
            }
            Some(NodeEvent::Clock(ClockEvent::MasterLost { .. })) if sg_clock => {
                if let Some(s) = self.servo.on_master_lost() {
                    fpga.set_nco_step(s);
                    self.stats.nco_writes += 1;
                }
            }
            Some(NodeEvent::ConfigUpdated { .. }) => self.streams_dirty = true,
            _ => {}
        }
    }

    fn sync_streams<F: FpgaPort>(&mut self, fpga: &mut F) {
        if self.tri_capable && self.programmed_activation.is_some() {
            let act_ctrl = fpga.read_act_ctrl();
            if (act_ctrl & ACT_CTRL_ARM) == 0 {
                self.programmed_activation = None;
            }
        }

        let need_write = self.streams_dirty || (self.tri_capable && self.aes67_shadow_dirty);
        if need_write {
            if self.tri_capable {
                let act_armed = self.programmed_activation.is_some()
                    || (fpga.read_act_ctrl() & ACT_CTRL_ARM) != 0;
                let bank_busy = (fpga.read_smart_bcast() & BCAST_BANK_BUSY) != 0;
                // Never overwrite shadow tables or fire swap_now while ACT_ST is armed or bank_busy == 1.
                if act_armed || bank_busy {
                    if self.programmed_activation.is_some() {
                        self.sync_master_beacon(fpga, false);
                    }
                    return;
                }
            }

            let was_streams_dirty = self.streams_dirty;
            self.streams_dirty = false;
            self.aes67_shadow_dirty = false;

            let (eff_a67_en, eff_a67_pm) = if self.tri_capable {
                self.effective_aes67_tx_masks(self.config_store.applied().aes67_tx_cfg)
            } else {
                (0, 0)
            };
            let mut a67_on = [0u8; 2];
            for s in 0..4u8 {
                if (eff_a67_en & (1 << s)) != 0 {
                    let p = if (eff_a67_pm & (1 << s)) != 0 { 1 } else { 0 };
                    a67_on[p] += 1;
                }
            }

            let ctx = if self.tri_capable {
                let role = self.smart_port.role();
                SchedCtx {
                    primary: role.primary_eth(),
                    can_tx: [role.can_tx(Port::A), role.can_tx(Port::B)],
                    aes67_streams_on: a67_on,
                    bridge_active: role.is_bridge(),
                }
            } else {
                SchedCtx::from_mode(self.mode)
            };

            let sg_running_already = self.node.running_token() != 0
                || (self.tri_capable
                    && self.node.active_config().is_some_and(|c| c.token() != 0 && fpga.read_active_token() == c.token()))
                || (!self.tri_capable && self.programmed_activation.is_some());
            let allow_sg_rx = !self.tri_capable
                || self.config_store.applied().primary_proto == PrimaryProto::SoundGrid;
            let allow_sg_tx = !allow_sg_rx
                || (self.tri_capable && self.config_store.applied().clock_mode == ClockMode::Internal)
                || self.node.clock_master().is_none()
                || self.node.is_clock_master()
                || self.node.is_clock_locked();

            match self.node.active_config() {
                Some(cfg) => {
                    let prev_pins = self.plan.pins;
                    let sched_rate = if cfg.sample_rate() != 0 {
                        cfg.sample_rate()
                    } else {
                        self.sample_rate_hz
                    };
                    self.plan =
                        sched::plan_iter(cfg.tx_streams(), sched_rate, ctx, Some(&prev_pins));
                    let mut used = [false; HW_TX_STREAMS];
                    if allow_sg_tx {
                        for (i, s) in cfg.tx_streams().enumerate() {
                            if let Assign::Port { port, slot } = self.plan.assign[i] {
                                let mut e = HwTxStream::DISABLED;
                                e.enable = true;
                                e.port = port;
                                e.dst_mac = s.dst_mac.0;
                                e.dst_stream_id = s.dst_stream_id;
                                e.fpp = s.fpp;
                                let chs = s.channels();
                                e.ch_count = chs.len().min(MAX_STREAM_MAP) as u8;
                                for (c, &ch) in chs.iter().take(MAX_STREAM_MAP).enumerate() {
                                    e.ch_map[c] = DsproS32::tx_to_physical(ch);
                                }
                                fpga.write_tx_stream(usize::from(slot), &e);
                                used[usize::from(slot)] = true;
                            }
                        }
                    }
                    for (slot, u) in used.iter().enumerate() {
                        if !u {
                            fpga.write_tx_stream(slot, &HwTxStream::DISABLED);
                        }
                    }
                    let mut rx_slot = 0;
                    if allow_sg_rx {
                        for r in cfg.rx_streams().filter(|r| r.latency_samples != ROUTED_RX_FLAGS) {
                            if rx_slot >= HW_RX_STREAMS {
                                break;
                            }
                            let mut e = HwRxStream::DISABLED;
                            e.enable = true;
                            e.src_mac = r.src_mac.0;
                            e.stream_id = r.stream_id;
                            e.fpp = r.fpp;
                            e.latency = r.latency_samples;
                            e.ch_count = r.channel_count.min(MAX_STREAM_MAP as u16) as u8;
                            for (idx, pair) in r.map().iter().enumerate() {
                                if let Some(slot) = e.ch_map.get_mut(idx) {
                                    *slot = DsproS32::rx_to_physical(pair.local_ch);
                                }
                            }
                            fpga.write_rx_stream(rx_slot, &e);
                            rx_slot += 1;
                        }
                    }
                    for slot in rx_slot..HW_RX_STREAMS {
                        fpga.write_rx_stream(slot, &HwRxStream::DISABLED);
                    }
                    fpga.set_shadow_token(cfg.token());
                    if self.tri_capable {
                        fpga.write_aes67_tx_shadow(eff_a67_en, eff_a67_pm);
                    }
                    self.stats.rejected_streams = self.plan.rejected() as u32;
                    if self.programmed_token == cfg.token() && (sg_running_already || !was_streams_dirty) {
                        fpga.arm_stream_swap_ex(None, self.tri_capable);
                    } else {
                        self.programmed_token = cfg.token();
                        if !self.tri_capable {
                            self.programmed_activation = None;
                        }
                    }
                }
                None => {
                    for i in 0..HW_TX_STREAMS {
                        fpga.write_tx_stream(i, &HwTxStream::DISABLED);
                    }
                    for i in 0..HW_RX_STREAMS {
                        fpga.write_rx_stream(i, &HwRxStream::DISABLED);
                    }
                    fpga.set_shadow_token(0);
                    if self.tri_capable {
                        fpga.write_aes67_tx_shadow(eff_a67_en, eff_a67_pm);
                    }
                    fpga.arm_stream_swap_ex(None, self.tri_capable);
                }
            }
        }

        if let Some((tok, st)) = self.node.activation() {
            if tok == self.programmed_token
                && self.programmed_activation != Some((tok, st))
                && self.last_armed_activation != Some((tok, st))
            {
                if self.tri_capable {
                    let act_armed = (fpga.read_act_ctrl() & ACT_CTRL_ARM) != 0;
                    let bank_busy = (fpga.read_smart_bcast() & BCAST_BANK_BUSY) != 0;
                    if act_armed || bank_busy {
                        if self.programmed_activation.is_some() {
                            self.sync_master_beacon(fpga, false);
                        }
                        return;
                    }
                    let (eff_a67_en, eff_a67_pm) =
                        self.effective_aes67_tx_masks(self.config_store.applied().aes67_tx_cfg);
                    fpga.write_aes67_tx_shadow(eff_a67_en, eff_a67_pm);
                }
                // Sync beacon transition registers before arming ACT_CTRL_ARM so hardware beacons
                // never observe act_armed == 1 with stale transition_state/value; tx.sv masks
                // transition_state == 5 whenever act_armed == 0.
                self.sync_master_beacon(fpga, true);
                fpga.arm_stream_swap_ex(Some(st), self.tri_capable);
                self.programmed_activation = Some((tok, st));
                self.last_armed_activation = Some((tok, st));
                return;
            }
        }
        self.sync_master_beacon(fpga, false);
    }

    fn has_pending_gain<F: FpgaPort>(&self, fpga: &mut F) -> bool {
        if self.tri_capable {
            let (_, pb0, pb1) = fpga.read_gain_exec();
            if pb0 || pb1 {
                return true;
            }
        }
        self.pending_mask != 0
    }

    fn resolve_target(&self, ch: usize) -> (u8, u32) {
        match self.backend.targets[ch] {
            PreampTarget::Db(db) => {
                let p = gain::resolve(self.curve, db, self.cal_half_db);
                (p.step, p.q420)
            }
            PreampTarget::DirectStep(step) => (step.min(gain::ANALOG_STEPS - 1), UNITY_Q420),
        }
    }

    fn q420_for_current_step(&self, ch: usize) -> u32 {
        match self.backend.targets[ch] {
            PreampTarget::Db(db) => gain::q420_for_step(db, self.steps[ch], self.cal_half_db),
            PreampTarget::DirectStep(_) => UNITY_Q420,
        }
    }

    fn apply_controls<F: FpgaPort, B: Board>(
        &mut self,
        now_ms: u32,
        now_tick: u64,
        fpga: &mut F,
        board: &mut B,
    ) {
        // Software-timed pending_gain path (tri-capable FPGAs use HW REG_GAIN_EXEC).
        let mut legacy_pending = [false; 2];
        for ch in 0..PREAMP_CHANNELS {
            if self.pending_mask & (1 << ch) != 0 {
                let (due_tick, target, delta) = self.pending_gain[ch];
                if now_tick.wrapping_sub(due_tick) < (1u64 << 63) {
                    fpga.commit_gain(ch, target, delta);
                    self.q420_applied[ch] = target;
                    self.pending_mask &= !(1 << ch);
                } else {
                    legacy_pending[ch / 16] = true;
                }
            }
        }

        let hw_pending = if self.tri_capable {
            let (_, pb0, pb1) = fpga.read_gain_exec();
            [pb0, pb1]
        } else {
            [false, false]
        };

        let phantom_changed = self.backend.phantom.poll(now_ms).is_some();
        let dirty = self.backend.gain_dirty;
        let can_step_bank = [
            !self.images_valid
                || (!legacy_pending[0]
                    && !hw_pending[0]
                    && now_ms.wrapping_sub(self.last_analog_ms[0]) >= gain::ANALOG_STEP_INTERVAL_MS),
            !self.images_valid
                || (!legacy_pending[1]
                    && !hw_pending[1]
                    && now_ms.wrapping_sub(self.last_analog_ms[1]) >= gain::ANALOG_STEP_INTERVAL_MS),
        ];

        if dirty == 0 && !phantom_changed && self.images_valid {
            return;
        }

        let mut analog_moved = 0u32;
        let mut remaining_dirty = 0u32;
        for ch in 0..PREAMP_CHANNELS {
            if dirty & (1 << ch) == 0 {
                continue;
            }
            let fg_bank = ch / 16; // FPGA Bank 0 = ch 0..15, Bank 1 = ch 16..31
            let (target_step, target_q420) = self.resolve_target(ch);
            let ch_pending = self.pending_mask & (1 << ch) != 0 || hw_pending[fg_bank];

            if !self.images_valid {
                self.steps[ch] = target_step;
                analog_moved |= 1 << ch;
            } else if self.steps[ch] != target_step {
                if can_step_bank[fg_bank] {
                    if self.steps[ch] < target_step {
                        self.steps[ch] += 1;
                    } else {
                        self.steps[ch] -= 1;
                    }
                    analog_moved |= 1 << ch;
                    if self.steps[ch] != target_step {
                        remaining_dirty |= 1 << ch;
                    }
                } else {
                    remaining_dirty |= 1 << ch;
                    if !ch_pending {
                        let q = self.q420_for_current_step(ch);
                        if q != self.q420_applied[ch] {
                            let delta = gain::ramp_delta(self.q420_applied[ch], q);
                            fpga.commit_gain(ch, q, delta);
                            self.q420_applied[ch] = q;
                        }
                    }
                }
            } else if !ch_pending {
                if target_q420 != self.q420_applied[ch] {
                    let delta = gain::ramp_delta(self.q420_applied[ch], target_q420);
                    fpga.commit_gain(ch, target_q420, delta);
                    self.q420_applied[ch] = target_q420;
                }
            } else {
                remaining_dirty |= 1 << ch;
            }
        }
        self.backend.gain_dirty = remaining_dirty;

        if analog_moved != 0 || phantom_changed || !self.images_valid {
            let applied = self.backend.phantom.applied();
            let was_init = !self.images_valid;

            // HW preamp bank 1 (PB0) = ch 0..15 (FPGA Bank 0); HW preamp bank 0 (PC5) = ch 16..31 (FPGA Bank 1).
            for (hw_bank, fg_bank, base) in [(1u8, 0usize, 0usize), (0u8, 1usize, 16usize)] {
                let bank_mask = 0xFFFFu32 << base;
                let bank_moved = analog_moved & bank_mask;

                let mut set = [0u8; 16];
                for (i, s) in set.iter_mut().enumerate() {
                    let ch = base + i;
                    *s = self.steps[ch] | if applied & (1 << ch) != 0 { PREAMP_PHANTOM } else { 0 };
                }
                let img = preamp::build_image(&set);
                let idx = usize::from(hw_bank);
                let need_write = was_init || img != self.images[idx];

                if self.tri_capable && bank_moved != 0 && !was_init {
                    // Stage digital cancellation into FPGA shadow before latching analog shift chain.
                    for ch in base..base + 16 {
                        if bank_moved & (1 << ch) == 0 {
                            continue;
                        }
                        let q = self.q420_for_current_step(ch);
                        let delta = gain::ramp_delta_samples(
                            self.q420_applied[ch],
                            q,
                            gain::ANALOG_CANCEL_RAMP_SAMPLES,
                        );
                        fpga.stage_gain(ch, q, delta);
                        self.q420_applied[ch] = q;
                    }
                }

                if need_write {
                    self.images[idx] = img;
                    board.preamp_write(hw_bank, &img);
                    self.last_analog_ms[fg_bank] = now_ms;
                }

                if bank_moved != 0 {
                    if was_init {
                        for ch in base..base + 16 {
                            if bank_moved & (1 << ch) == 0 {
                                continue;
                            }
                            let q = self.q420_for_current_step(ch);
                            let delta = gain::ramp_delta(self.q420_applied[ch], q);
                            fpga.commit_gain(ch, q, delta);
                            self.q420_applied[ch] = q;
                        }
                    } else if self.tri_capable {
                        let (phys_now, _, _) = fpga.read_gain_exec();
                        fpga.arm_gain_exec(
                            phys_now.wrapping_add(38),
                            fg_bank == 0,
                            fg_bank == 1,
                        );
                    } else {
                        let latch_tick = fpga.ticks();
                        let due_tick = latch_tick.wrapping_add(gain::ADC_GROUP_DELAY_TICKS);
                        for ch in base..base + 16 {
                            if bank_moved & (1 << ch) == 0 {
                                continue;
                            }
                            let q = self.q420_for_current_step(ch);
                            let delta = gain::ramp_delta_samples(
                                self.q420_applied[ch],
                                q,
                                gain::ANALOG_CANCEL_RAMP_SAMPLES,
                            );
                            self.pending_gain[ch] = (due_tick, q, delta);
                            self.pending_mask |= 1 << ch;
                        }
                    }
                }
            }
            self.images_valid = true;
        }
    }

    fn update_mute<F: FpgaPort, B: Board>(&mut self, now_ms: u32, fpga: &mut F, board: &mut B) {
        let switch_muted = board.mute_switch_active();
        if !self.tri_capable {
            let clocked = self.node.is_clock_locked();
            let running = clocked && self.node.running_token() != 0;
            let target = if running && !switch_muted {
                let since = *self.unmute_since.get_or_insert(now_ms);
                if now_ms.wrapping_sub(since) >= UNMUTE_DELAY_MS {
                    MuteState::Running
                } else {
                    self.mute
                }
            } else {
                self.unmute_since = None;
                if clocked { MuteState::Muted } else { MuteState::MutedNoClock }
            };
            if target != self.mute {
                self.mute = target;
                board.set_mute(target);
            }
            return;
        }

        let stat = fpga.read_smart_stat();
        let bcast = fpga.read_smart_bcast();
        let pll_locked = (stat & SMART_PLL_LOCKED) != 0 && self.frozen_probes < 2;
        let pll_unlock_sticky = (bcast & BCAST_PLL_UNLOCK_STICKY) != 0;
        let ring_clearing = (stat & SMART_RING_CLEARING) != 0;
        self.last_pll_locked = pll_locked;
        self.last_a50_fresh_ok = (bcast & BCAST_A50_FRESH_OK) != 0;
        if !pll_locked || pll_unlock_sticky {
            self.pll_fault_until_ms = Some(now_ms.wrapping_add(500));
            self.conv_reinit_needed = true;
        }
        let role = self.smart_port.role();
        let trial_attach = matches!(role, EffectivePortRole::Aes50 { trial: true, .. });

        if pll_unlock_sticky {
            // Any hardware-latched unlock immediately resets the 500 ms stability timer.
            self.unmute_since = None;
            fpga.write_smart_clr(SMART_CLR_PLL_UNLOCK);
        }

        let cfg = *self.config_store.applied();
        let (clocked, primary_ready) = match cfg.primary_proto {
            PrimaryProto::SoundGrid => {
                let clk = cfg.clock_mode == ClockMode::Internal || self.node.is_clock_locked();
                (clk, clk && self.node.running_token() != 0)
            }
            PrimaryProto::Aes67 => {
                let clk = cfg.clock_mode == ClockMode::Internal || self.ptp.is_locked();
                (clk, clk && self.net.ip() != [0; 4])
            }
            PrimaryProto::Aes50 => {
                let a50_active = (bcast & BCAST_AES50_ACTIVE) != 0;
                let a50_fresh = (bcast & BCAST_A50_FRESH_OK) != 0;
                let a50_clk = (stat & SMART_CLK_ACTIVE_AES50) != 0;
                let master = matches!(role, EffectivePortRole::Aes50 { master: true, .. });
                let clk = cfg.clock_mode == ClockMode::Internal || master || a50_clk;
                (clk, clk && a50_active && a50_fresh)
            }
        };

        if self.conv_reinit_needed && pll_locked && !pll_unlock_sticky && !ring_clearing && self.mute != MuteState::Running {
            // Re-program ADC/DAC registers while PA8 is still muted, then require a full settle window.
            board.reinit_converters(self.sample_rate_hz);
            self.conv_reinit_needed = false;
            self.unmute_since = Some(now_ms);
        }

        // A converter restart may have taken place since the first sample.
        let switch_muted = switch_muted || board.mute_switch_active();
        let stable_ok = !switch_muted && pll_locked && !pll_unlock_sticky && !ring_clearing && !trial_attach && primary_ready;
        let target = if stable_ok {
            let since = *self.unmute_since.get_or_insert(now_ms);
            if now_ms.wrapping_sub(since) >= UNMUTE_DELAY_MS {
                MuteState::Running
            } else {
                MuteState::Muted
            }
        } else {
            self.unmute_since = None;
            if clocked && pll_locked {
                MuteState::Muted
            } else {
                MuteState::MutedNoClock
            }
        };

        let want_dig_mute = target != MuteState::Running;
        let want_in_mute = switch_muted || (self.in_mute && target != MuteState::Running);
        if want_dig_mute != self.dig_mute || want_in_mute != self.in_mute {
            self.dig_mute = want_dig_mute;
            self.in_mute = want_in_mute;
            self.write_tri_ctrl(fpga, false);
        }
        if target != self.mute {
            self.mute = target;
            board.set_mute(target);
            if target == MuteState::Running {
                self.smart_port.mark_running();
            }
        }
    }
}
