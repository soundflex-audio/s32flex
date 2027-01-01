//! Behringer S32 (GD32F303) SoundGrid MCU firmware.
//! Identity: DSPro StageGrid 4000 v2.

#![no_std]
#![no_main]

mod board;
mod regs;
mod rt;
mod spi;
#[cfg(feature = "usb-cdc")]
mod usbcdc;

use core::ptr::addr_of_mut;
use s32_core::app::S32App;
use s32_core::fpga::{FpgaPort, RegFpga, SpiBus};
use s32_core::identity::DsproS32;
use s32_core::regs::{
    REG_ACTIVE_TOKEN, REG_ACT_CTRL, REG_CAP_ID, REG_CNT_BAD_A, REG_CNT_BAD_B, REG_CNT_CTRL_DROP,
    REG_CNT_MISSES, REG_CNT_RX_ACC, REG_CNT_RX_REJ, REG_CNT_TX_LOST_A, REG_CNT_TX_LOST_B,
    REG_CTRL, REG_ID, REG_PHY_MDIO, REG_RX_FILL, REG_SHADOW_TOKEN, REG_SMART_BCAST, REG_SMART_STAT,
    REG_ST_NOW, REG_TRI_CTRL, REG_SG_WINDOW, REG_SG_TOKEN_REJ,
};
use soundflex_protocol::eth::Mac;

include!(concat!(env!("OUT_DIR"), "/version.rs"));

static mut APP: S32App = S32App::new_const();

/// Watchdog reload (~2.0 s at nominal 40 kHz IRC with /64 prescaler -> 1250 * 1.6 ms).
const IWDG_RELOAD: u16 = 1250;

#[no_mangle]
pub extern "C" fn s32_main() -> ! {
    // SAFETY: single thread of execution, no ISR accesses APP.
    let app = unsafe { &mut *addr_of_mut!(APP) };
    let mut b = board::S32Board;
    let csr = regs::RCC_CR + 0x24;
    let reset = regs::r32(csr);
    regs::w32(csr, reset | (1 << 24));
    let (mut fpga, mac, last_mute_btn) = startup(app, &mut b);
    run(app, &mut fpga, &mut b, mac, last_mute_btn, reset)
}

// Release initialization scratch before polling the compact stream tables, even with LTO.
#[inline(never)]
fn startup(app: &mut S32App, b: &mut board::S32Board) -> (RegFpga<spi::CompactSpi>, Mac, bool) {
    board::init();
    board::systick_init();
    #[cfg(feature = "usb-cdc")]
    usbcdc::init();
    board::con_puts("\nS32 SoundGrid MCU (");
    board::con_puts(FW_BUILD_DATE);
    board::con_puts(")\n");
    let last_mute_btn = board::mute_button_down();
    board::pwm_set(if last_mute_btn { 0 } else { 57 });

    let mut fpga = RegFpga::new(spi::CompactSpi::new());
    board::leds(s32_core::leds::LED_FAULT_BOTH);
    loop {
        if board::fpga_load() {
            fpga.bus.init();
            let t0 = board::millis();
            while board::millis().wrapping_sub(t0) < 3000 {
                if fpga.probe() {
                    break;
                }
                board::delay_ms(20);
            }
            if fpga.probe() {
                break;
            }
        }
        board::con_puts("FPGA: no S32 v2 core, retrying\n");
        board::delay_ms(1000);
    }

    // CS2000-CP is configured exclusively by the FPGA. Wait until CS2000 init finishes,
    // ECP5 PLL locks, and the 49.152 MHz PLL_OUT tick counter is demonstrably advancing
    // before releasing converter resets and initializing the ADC/DAC boards.
    let t_clk = board::millis();
    while board::millis().wrapping_sub(t_clk) < 2000 {
        if fpga.cs2000_ready() {
            let tk0 = fpga.ticks();
            board::delay_ms(2);
            if fpga.ticks() != tk0 {
                break;
            }
        }
        board::delay_ms(10);
    }
    fpga.release_converters();
    board::delay_ms(250);
    board::converters_init(false);
    fpga.scan_phys();

    let mac = board::uid_mac();
    app.init(DsproS32::new(mac), mac, &mut fpga, b);
    board::iwdg_start(IWDG_RELOAD);
    (fpga, mac, last_mute_btn)
}

#[inline(never)]
fn run(
    app: &mut S32App,
    fpga: &mut RegFpga<spi::CompactSpi>,
    b: &mut board::S32Board,
    mac: Mac,
    mut last_mute_btn: bool,
    reset: u32,
) -> ! {
    let mut diag = QuickDiag { words: [0; 14], count: 12, pos: 0, peak: 0 };
    let mut full_diag = FullDiag::new();
    diag.words[0] = reset;
    let mut last_cycle = regs::r32(regs::DWT_CYCCNT);
    let mut last_led_ms = board::millis().wrapping_sub(30);
    loop {
        app.poll(fpga, b);
        let now_ms = board::millis();
        if now_ms.wrapping_sub(last_led_ms) >= 30 {
            last_led_ms = now_ms;
            board::leds(app.poll_status_leds(now_ms, fpga));
            let mute_btn = board::mute_button_down();
            if mute_btn != last_mute_btn {
                last_mute_btn = mute_btn;
                board::pwm_set(if mute_btn { 0 } else { 57 });
            }
        }
        console_poll(app, fpga, b, mac, &mut diag, &mut full_diag);
        let cycle = regs::r32(regs::DWT_CYCCNT);
        diag.peak = diag.peak.max(cycle.wrapping_sub(last_cycle));
        last_cycle = cycle;
    }
}

struct QuickDiag {
    words: [u32; 14],
    count: usize,
    pos: usize,
    peak: u32,
}

fn stack_free() -> u32 {
    extern "C" {
        static _ebss: u32;
        static _estack: u32;
    }
    // Reset paints this linker-defined gap before entering Rust.
    unsafe {
        let start = core::ptr::addr_of!(_ebss) as usize;
        let mut p = start;
        while p < core::ptr::addr_of!(_estack) as usize && core::ptr::read_volatile(p as *const u32) == 0xa5a5a5a5 {
            p += 4;
        }
        (p - start) as u32
    }
}

fn con_ip(ip: [u8; 4]) {
    for (i, &b) in ip.iter().enumerate() {
        if i > 0 {
            board::con_putc(b'.');
        }
        board::con_dec(u32::from(b));
    }
}

#[inline(never)]
fn console_poll(
    app: &mut S32App,
    fpga: &mut RegFpga<spi::CompactSpi>,
    b: &mut board::S32Board,
    mac: Mac,
    diag: &mut QuickDiag,
    full_diag: &mut FullDiag,
) {
    // One byte per poll, only when the UART can take it immediately.
    if diag.pos != 0 {
        if regs::r16(regs::USART1_SR) & 0x80 != 0 && !board::mute_pending() {
            let i = diag.pos - 1;
            let last = i == diag.count * 9 - 1;
            let c = if last { b'\n' } else if i % 9 == 8 { b' ' } else {
                let nibble = (diag.words[i / 9] >> (4 * (7 - i % 9))) & 15;
                b"0123456789abcdef"[nibble as usize]
            };
            board::con_putc(c);
            diag.pos = if last { 0 } else { diag.pos + 1 };
        }
        return;
    }
    if full_diag.active() {
        full_diag.step(app, fpga, mac);
        return;
    }
    match board::con_getc() {
        Some(cmd @ (b'q' | b'Q')) => {
            diag.count = if cmd == b'Q' { 14 } else { 12 };
            diag.words[1] = stack_free();
            diag.words[2] = diag.peak;
            diag.words[3] = app.clock_stalls;
            for (i, reg) in [REG_ST_NOW, REG_ACTIVE_TOKEN, REG_CNT_RX_ACC, REG_CNT_RX_REJ,
                REG_CNT_MISSES, REG_CNT_TX_LOST_A, REG_CNT_TX_LOST_B, REG_CNT_CTRL_DROP,
                REG_SG_WINDOW, REG_SG_TOKEN_REJ][..diag.count - 4].iter().enumerate() {
                diag.words[4 + i] = fpga.bus.read32(*reg);
            }
            diag.pos = 1;
        }
        Some(b's') => {
            let s = &app.stats;
            con_fmt(
                b"rx %d tx %d drop %d bcn %d nco %d jam %d rej %d\n",
                &[
                    s.rx_frames,
                    s.tx_frames,
                    s.tx_dropped,
                    s.beacon_updates,
                    s.nco_writes,
                    s.phase_jams,
                    s.rejected_streams,
                ],
            );
        }
        Some(b'd') => {
            full_diag.start(fpga);
        }
        Some(b'w') => {
            let cfg = app.config();
            let cap = fpga.bus.read32(REG_CAP_ID);
            let tri = fpga.bus.read32(REG_TRI_CTRL);
            let sstat = fpga.bus.read32(REG_SMART_STAT);
            let sbcast = fpga.bus.read32(REG_SMART_BCAST);
            let (a67_tx, a67_rx, a67_drp) = fpga.read_aes67_counts();
            con_fmt(b"cap=%8 flash_kib=%d", &[cap, u32::from(board::flash_kib())]);
            board::con_puts(" pri=");
            board::con_puts(cfg.primary_proto.as_str());
            board::con_puts(" clk=");
            board::con_puts(cfg.clock_mode.as_str());
            board::con_puts(" pol=");
            board::con_puts(cfg.port_policy.as_str());
            board::con_puts(" role=");
            board::con_puts(app.port_role().as_str());
            board::con_puts("\nip=");
            con_ip(app.net.ip());
            board::con_puts(" mask=");
            con_ip(app.net.mask());
            board::con_puts(" gw=");
            con_ip(app.net.gw());
            board::con_puts(" ptp=");
            board::con_puts(app.ptp.role().as_str());
            board::con_puts(" a50dev=");
            board::con_putc(cfg.aes50_device_char);
            con_fmt(
                b"\ntri=%8 sstat=%8 sbcast=%8 a67=%d/%d/%d saved=%d\n",
                &[
                    tri,
                    sstat,
                    sbcast,
                    a67_tx,
                    a67_rx,
                    a67_drp,
                    u32::from(app.config_store.is_saved()),
                ],
            );
        }
        Some(b'F') => {
            let ok = app.factory_reset_config(fpga, b);
            board::con_puts(if ok {
                "factory config reset OK\n"
            } else {
                "factory config reset FAILED\n"
            });
        }
        Some(b'r') => board::system_reset(),
        _ => {}
    }
}

/// Minimal printf-style helper supporting `%d` (decimal) and `%<n>` (hex with `n` digits).
/// Stops immediately once `board::con_cap_done()` is true during non-blocking `d` replay.
fn con_fmt(fmt: &[u8], args: &[u32]) {
    let mut fi = fmt.iter().copied();
    let mut ai = args.iter().copied();
    while let Some(c) = fi.next() {
        if board::con_cap_done() {
            return;
        }
        if c == b'%' {
            let (Some(spec), Some(v)) = (fi.next(), ai.next()) else {
                return;
            };
            if spec == b'd' {
                board::con_dec(v);
            } else {
                board::con_hex(v, usize::from(spec.wrapping_sub(b'0')));
            }
        } else {
            if c == b'\n' {
                board::con_putc(b'\r');
            }
            board::con_putc(c);
        }
    }
}

/// Abort `d` if `USART1_SR.TXE` stays 0 continuously for 200 ms so the console cannot wedge.
const DIAG_TX_TIMEOUT_MS: u32 = 200;
/// Five `poll_link_step()` calls (plus any interleaved `app.poll()` steps advancing `mdio_step`
/// mod 4) cover fresh (dummy, live) BSR pairs for both PHYs regardless of starting phase.
const DIAG_LINK_STEPS: u8 = 5;

const TOK_REGS: [u16; 10] = [
    REG_ACTIVE_TOKEN,
    REG_SHADOW_TOKEN,
    REG_ACT_CTRL,
    REG_CNT_RX_ACC,
    REG_CNT_RX_REJ,
    REG_RX_FILL,
    REG_CNT_MISSES,
    REG_CNT_TX_LOST_A,
    REG_CNT_TX_LOST_B,
    REG_CNT_CTRL_DROP,
];

#[derive(Clone, Copy)]
struct HeaderSnap {
    vals: [u32; 6],
    /// bit 0: a_up, bit 1: b_up, bits 2..=3: PortMode, bits 4..=5: MuteState
    flags: u8,
}

#[derive(Clone, Copy)]
struct DiagTx {
    id: u16,
    fpp: u16,
    ch: u16,
}

#[derive(Clone, Copy)]
struct DiagRx {
    id: u16,
    fpp: u16,
    ch: u16,
    lat: u16,
}

enum DiagStage {
    Idle,
    WaitDt {
        id: u32,
        ctrl: u32,
        t0_lo: u32,
        t0_hi: u32,
        started: u32,
    },
    LinkPoll {
        snap: HeaderSnap,
        steps: u8,
    },
    Header(HeaderSnap),
    Phy {
        addr: u8,
        phase: u8,
        found: bool,
        id1: u16,
        id2: u16,
        bsr: u16,
    },
    LastRx {
        total: u16,
        len: u8,
        bytes: [u8; 32],
    },
    ReadTok,
    Tok {
        vals: [u32; 10],
    },
    ReadCfg,
    CfgNone,
    Cfg {
        tok: u32,
        tx_total: u16,
        rx_total: u16,
        tx_n: u8,
        rx_n: u8,
        tx: [DiagTx; 4],
        rx: [DiagRx; 4],
    },
}

enum PhyAct {
    None,
    BeginEmit,
    LastRx,
    Reset,
}

enum Advance {
    None,
    Phy,
    LastRx,
    ReadTok,
    ReadCfg,
    Idle,
}

/// Bounded state machine for `d`: yields to `app.poll()` between steps and replays
/// each snapshotted section through `board::con_*` under `CON_CAP` one byte per poll.
struct FullDiag {
    stage: DiagStage,
    tx_wait_ms: u32,
    skip: u16,
}

impl FullDiag {
    const fn new() -> Self {
        Self { stage: DiagStage::Idle, tx_wait_ms: 0, skip: 0 }
    }

    fn active(&self) -> bool {
        !matches!(self.stage, DiagStage::Idle)
    }

    fn reset(&mut self) {
        self.stage = DiagStage::Idle;
        self.skip = 0;
    }

    fn begin_emit(&mut self) {
        self.skip = 0;
        self.tx_wait_ms = board::millis();
    }

    fn start(&mut self, fpga: &mut RegFpga<spi::CompactSpi>) {
        if board::mute_pending() {
            return;
        }
        let id = fpga.bus.read32(REG_ID);
        let ctrl = fpga.bus.read32(REG_CTRL);
        let t0 = fpga.ticks();
        let started = board::millis();
        self.skip = 0;
        self.stage = DiagStage::WaitDt {
            id,
            ctrl,
            t0_lo: t0 as u32,
            t0_hi: (t0 >> 32) as u32,
            started,
        };
    }

    fn can_emit(&mut self) -> bool {
        if (regs::r16(regs::USART1_SR) & 0x80) != 0 {
            true
        } else {
            if board::millis().wrapping_sub(self.tx_wait_ms) >= DIAG_TX_TIMEOUT_MS {
                self.reset();
            }
            false
        }
    }

    #[inline(never)]
    fn step(&mut self, app: &S32App, fpga: &mut RegFpga<spi::CompactSpi>, mac: Mac) {
        if board::mute_pending() {
            self.reset();
            return;
        }
        if let &DiagStage::WaitDt { id, ctrl, t0_lo, t0_hi, started } = &self.stage {
            if board::millis().wrapping_sub(started) < 10 {
                return;
            }
            board::iwdg_feed();
            let t0 = (u64::from(t0_hi) << 32) | u64::from(t0_lo);
            let dt = fpga.ticks().wrapping_sub(t0) as u32;
            let st = fpga.bus.read32(REG_ST_NOW);
            let bad_a = fpga.bus.read32(REG_CNT_BAD_A);
            let bad_b = fpga.bus.read32(REG_CNT_BAD_B);
            self.stage = DiagStage::LinkPoll {
                snap: HeaderSnap { vals: [id, ctrl, dt, st, bad_a, bad_b], flags: 0 },
                steps: 0,
            };
            return;
        }
        if matches!(self.stage, DiagStage::LinkPoll { .. }) {
            let mut finished = None;
            if let DiagStage::LinkPoll { snap, steps } = &mut self.stage {
                let link = fpga.poll_link_step();
                *steps += 1;
                if *steps >= DIAG_LINK_STEPS {
                    snap.flags = u8::from(link.a_up)
                        | (u8::from(link.b_up) << 1)
                        | ((app.port_mode() as u8) << 2)
                        | ((app.mute_state() as u8) << 4);
                    finished = Some(*snap);
                }
            }
            if let Some(next) = finished {
                self.stage = DiagStage::Header(next);
                self.begin_emit();
            }
            return;
        }
        if matches!(self.stage, DiagStage::Phy { phase: 1..=4, .. }) {
            let mut act = PhyAct::None;
            if let DiagStage::Phy { addr, phase, found, id1, id2, bsr } = &mut self.stage {
                if *phase == 1 && *addr >= 32 {
                    if *found {
                        act = PhyAct::LastRx;
                    } else {
                        *phase = 6;
                        act = PhyAct::BeginEmit;
                    }
                } else {
                    let reg = match *phase {
                        1 => 2,
                        2 => 3,
                        _ => 1,
                    };
                    match mdio_read_abortable(fpga, *addr, reg) {
                        None => act = PhyAct::Reset,
                        Some(v) => match *phase {
                            1 if v == 0x0000 || v == 0xFFFF => *addr += 1,
                            1 => {
                                *id1 = v;
                                *phase = 2;
                            }
                            2 => {
                                *id2 = v;
                                *phase = 3;
                            }
                            3 => *phase = 4,
                            _ => {
                                *bsr = v;
                                *found = true;
                                *phase = 5;
                                act = PhyAct::BeginEmit;
                            }
                        },
                    }
                }
            }
            match act {
                PhyAct::None => {}
                PhyAct::BeginEmit => self.begin_emit(),
                PhyAct::LastRx => {
                    snapshot_last_rx(app, &mut self.stage);
                    self.begin_emit();
                }
                PhyAct::Reset => self.reset(),
            }
            return;
        }
        match &self.stage {
            DiagStage::Idle => return,
            DiagStage::ReadTok => {
                let mut vals = [0u32; 10];
                for (dst, &reg) in vals.iter_mut().zip(&TOK_REGS) {
                    *dst = fpga.bus.read32(reg);
                }
                self.stage = DiagStage::Tok { vals };
                self.begin_emit();
                return;
            }
            DiagStage::ReadCfg => {
                snapshot_cfg(app, &mut self.stage);
                self.begin_emit();
                return;
            }
            _ => {}
        }
        if !self.can_emit() {
            return;
        }
        board::con_cap_start(self.skip);
        emit_stage(&self.stage, mac);
        if let Some(byte) = board::con_cap_end() {
            if board::mute_pending() {
                self.reset();
                return;
            }
            board::con_putc(byte);
            self.skip = self.skip.wrapping_add(1);
            self.tx_wait_ms = board::millis();
        } else {
            self.advance_after_emit(app);
        }
    }

    fn advance_after_emit(&mut self, app: &S32App) {
        let adv = match &mut self.stage {
            DiagStage::Header(_) => Advance::Phy,
            DiagStage::Phy { addr, phase, .. } => {
                if *phase == 0 {
                    *phase = 1;
                    self.skip = 0;
                    Advance::None
                } else if *phase == 5 {
                    *addr += 1;
                    *phase = 1;
                    self.skip = 0;
                    Advance::None
                } else {
                    Advance::LastRx
                }
            }
            DiagStage::LastRx { .. } => Advance::ReadTok,
            DiagStage::Tok { .. } => Advance::ReadCfg,
            _ => Advance::Idle,
        };
        match adv {
            Advance::None => {}
            Advance::Phy => {
                self.stage = DiagStage::Phy {
                    addr: 0,
                    phase: 0,
                    found: false,
                    id1: 0,
                    id2: 0,
                    bsr: 0,
                };
                self.begin_emit();
            }
            Advance::LastRx => {
                snapshot_last_rx(app, &mut self.stage);
                self.begin_emit();
            }
            Advance::ReadTok => {
                self.stage = DiagStage::ReadTok;
                self.skip = 0;
            }
            Advance::ReadCfg => {
                self.stage = DiagStage::ReadCfg;
                self.skip = 0;
            }
            Advance::Idle => self.reset(),
        }
    }
}

/// Abort freely during the preamble. Once ST starts, finish the remaining
/// 32 clocks so the PHY releases MDIO before the next link poll drives it.
fn mdio_read_abortable(fpga: &mut RegFpga<spi::CompactSpi>, phy: u8, reg: u8) -> Option<u16> {
    let hdr: u16 = 0x1800 | (u16::from(phy & 0x1F) << 5) | u16::from(reg & 0x1F);
    let mut val = 0u16;
    for i in 0u8..64 {
        if i <= 32 && board::mute_pending() {
            fpga.bus.write32(REG_PHY_MDIO, 0);
            return None;
        }
        let out = if i < 32 {
            6
        } else if i < 46 {
            4 | (u32::from((hdr >> (45 - i)) & 1) << 1)
        } else {
            0
        };
        fpga.bus.write32(REG_PHY_MDIO, out);
        fpga.bus.write32(REG_PHY_MDIO, out | 1);
        if i >= 46 {
            let bit = ((fpga.bus.read32(REG_PHY_MDIO) >> 4) & 1) as u16;
            if i < 63 {
                val = (val << 1) | bit;
            }
        }
        fpga.bus.write32(REG_PHY_MDIO, out);
    }
    (!board::mute_pending()).then_some(val)
}

fn snapshot_last_rx(app: &S32App, dst: &mut DiagStage) {
    let rx = app.last_rx();
    let mut bytes = [0u8; 32];
    for (d, &s) in bytes.iter_mut().zip(rx) {
        *d = s;
    }
    *dst = DiagStage::LastRx {
        total: rx.len() as u16,
        len: rx.len().min(32) as u8,
        bytes,
    };
}

#[inline(never)]
fn snapshot_cfg(app: &S32App, dst: &mut DiagStage) {
    let Some(cfg) = app.node().active_config() else {
        *dst = DiagStage::CfgNone;
        return;
    };
    let mut tx = [DiagTx { id: 0, fpp: 0, ch: 0 }; 4];
    let mut tx_n = 0u8;
    for (slot, t) in tx.iter_mut().zip(cfg.tx_streams()) {
        *slot = DiagTx {
            id: t.dst_stream_id,
            fpp: t.fpp,
            ch: t.channels().len() as u16,
        };
        tx_n += 1;
    }
    let mut rx = [DiagRx { id: 0, fpp: 0, ch: 0, lat: 0 }; 4];
    let mut rx_n = 0u8;
    for (slot, r) in rx.iter_mut().zip(cfg.rx_streams()) {
        *slot = DiagRx {
            id: r.stream_id,
            fpp: r.fpp,
            ch: r.channel_count,
            lat: r.latency_samples,
        };
        rx_n += 1;
    }
    *dst = DiagStage::Cfg {
        tok: cfg.token(),
        tx_total: cfg.tx_streams().len() as u16,
        rx_total: cfg.rx_streams().len() as u16,
        tx_n,
        rx_n,
        tx,
        rx,
    };
}

fn emit_stage(stage: &DiagStage, mac: Mac) {
    match stage {
        DiagStage::Header(h) => {
            board::con_puts("ver=");
            board::con_puts(FW_BUILD_DATE);
            con_fmt(b" id=%8 ctrl=%8 dt10ms=%d st=%d bad=%d/%d\nmac=", &h.vals);
            for (i, &b) in mac.0.iter().enumerate() {
                if i > 0 {
                    board::con_putc(b':');
                }
                board::con_hex(u32::from(b), 2);
            }
            con_fmt(
                b" link=%d/%d mode=%d mute=%d",
                &[
                    u32::from(h.flags & 1),
                    u32::from((h.flags >> 1) & 1),
                    u32::from((h.flags >> 2) & 3),
                    u32::from((h.flags >> 4) & 3),
                ],
            );
        }
        DiagStage::Phy { addr, phase, id1, id2, bsr, .. } => match *phase {
            0 => board::con_puts("\nphy:"),
            5 => con_fmt(
                b" %d(%4/%4/%4)",
                &[u32::from(*addr), u32::from(*id1), u32::from(*id2), u32::from(*bsr)],
            ),
            _ => board::con_puts(" none"),
        },
        DiagStage::LastRx { total, len, bytes } => {
            con_fmt(b"\nlastrx(%d):", &[u32::from(*total)]);
            for &b in bytes.iter().take(usize::from(*len)) {
                if board::con_cap_done() {
                    break;
                }
                board::con_putc(b' ');
                board::con_hex(u32::from(b), 2);
            }
        }
        DiagStage::Tok { vals } => {
            con_fmt(
                b"\ntok=%8/%8 act=%8 acc=%d rrej=%d fill=%8 miss=%d txl=%d/%d cdrp=%d",
                vals,
            );
        }
        DiagStage::CfgNone => board::con_puts("\ncfg none\n"),
        DiagStage::Cfg { tok, tx_total, rx_total, tx_n, rx_n, tx, rx } => {
            con_fmt(
                b"\ncfg tok=%8 tx=%d rx=%d",
                &[*tok, u32::from(*tx_total), u32::from(*rx_total)],
            );
            for t in tx.iter().take(usize::from(*tx_n)) {
                con_fmt(
                    b" T[id=%d fpp=%d ch=%d]",
                    &[u32::from(t.id), u32::from(t.fpp), u32::from(t.ch)],
                );
            }
            for r in rx.iter().take(usize::from(*rx_n)) {
                con_fmt(
                    b" R[id=%d fpp=%d ch=%d lat=%4]",
                    &[u32::from(r.id), u32::from(r.fpp), u32::from(r.ch), u32::from(r.lat)],
                );
            }
            board::con_puts("\n");
        }
        _ => {}
    }
}
