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
    REG_CTRL, REG_ID, REG_RX_FILL, REG_SHADOW_TOKEN, REG_SMART_BCAST, REG_SMART_STAT, REG_ST_NOW,
    REG_TRI_CTRL, REG_SG_WINDOW, REG_SG_TOKEN_REJ,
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
        console_poll(app, fpga, b, mac, &mut diag);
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
fn console_poll(app: &mut S32App, fpga: &mut RegFpga<spi::CompactSpi>, b: &mut board::S32Board, mac: Mac, diag: &mut QuickDiag) {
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
            for (name, v) in [
                ("rx ", s.rx_frames),
                (" tx ", s.tx_frames),
                (" drop ", s.tx_dropped),
                (" bcn ", s.beacon_updates),
                (" nco ", s.nco_writes),
                (" jam ", s.phase_jams),
                (" rej ", s.rejected_streams),
            ] {
                board::con_puts(name);
                board::con_dec(v);
            }
            board::con_puts("\n");
        }
        Some(b'd') => {
            let id = fpga.bus.read32(REG_ID);
            let ctrl = fpga.bus.read32(REG_CTRL);
            let t0 = fpga.ticks();
            let started = board::millis();
            while board::millis().wrapping_sub(started) < 10 {
                if board::mute_pending() {
                    return;
                }
                cortex_m::asm::nop();
            }
            board::iwdg_feed();
            let dt = fpga.ticks().wrapping_sub(t0) as u32;
            let st = fpga.bus.read32(REG_ST_NOW);
            let bad_a = fpga.bus.read32(REG_CNT_BAD_A);
            let bad_b = fpga.bus.read32(REG_CNT_BAD_B);
            let link = fpga.link_status();

            board::con_puts("ver=");
            board::con_puts(FW_BUILD_DATE);
            board::con_puts(" id=");
            board::con_hex(id, 8);
            board::con_puts(" ctrl=");
            board::con_hex(ctrl, 8);
            board::con_puts(" dt10ms=");
            board::con_dec(dt);
            board::con_puts(" st=");
            board::con_dec(st);
            board::con_puts(" bad=");
            board::con_dec(bad_a);
            board::con_putc(b'/');
            board::con_dec(bad_b);
            board::con_puts("\nmac=");
            for (i, &b) in mac.0.iter().enumerate() {
                if i > 0 {
                    board::con_putc(b':');
                }
                board::con_hex(u32::from(b), 2);
            }
            board::con_puts(" link=");
            board::con_putc(if link.a_up { b'1' } else { b'0' });
            board::con_putc(b'/');
            board::con_putc(if link.b_up { b'1' } else { b'0' });
            board::con_puts(" mode=");
            board::con_dec(app.port_mode() as u32);
            board::con_puts(" mute=");
            board::con_dec(app.mute_state() as u32);
            board::con_puts("\nphy:");
            let mut found = false;
            for addr in 0u8..32 {
                let id1 = fpga.mdio_read(addr, 2);
                if id1 != 0x0000 && id1 != 0xFFFF {
                    let id2 = fpga.mdio_read(addr, 3);
                    let _ = fpga.mdio_read(addr, 1);
                    let bsr = fpga.mdio_read(addr, 1);
                    board::con_putc(b' ');
                    board::con_dec(u32::from(addr));
                    board::con_putc(b'(');
                    board::con_hex(u32::from(id1), 4);
                    board::con_putc(b'/');
                    board::con_hex(u32::from(id2), 4);
                    board::con_putc(b'/');
                    board::con_hex(u32::from(bsr), 4);
                    board::con_putc(b')');
                    found = true;
                }
            }
            if !found {
                board::con_puts(" none");
            }
            let rx = app.last_rx();
            board::con_puts("\nlastrx(");
            board::con_dec(rx.len() as u32);
            board::con_puts("):");
            for &b in rx.iter().take(32) {
                board::con_putc(b' ');
                board::con_hex(u32::from(b), 2);
            }
            let act_tok = fpga.bus.read32(REG_ACTIVE_TOKEN);
            let sh_tok = fpga.bus.read32(REG_SHADOW_TOKEN);
            let act_ctl = fpga.bus.read32(REG_ACT_CTRL);
            let acc = fpga.bus.read32(REG_CNT_RX_ACC);
            let rrej = fpga.bus.read32(REG_CNT_RX_REJ);
            let fill = fpga.bus.read32(REG_RX_FILL);
            let miss = fpga.bus.read32(REG_CNT_MISSES);
            let txl_a = fpga.bus.read32(REG_CNT_TX_LOST_A);
            let txl_b = fpga.bus.read32(REG_CNT_TX_LOST_B);
            let cdrp = fpga.bus.read32(REG_CNT_CTRL_DROP);
            board::con_puts("\ntok=");
            board::con_hex(act_tok, 8);
            board::con_putc(b'/');
            board::con_hex(sh_tok, 8);
            board::con_puts(" act=");
            board::con_hex(act_ctl, 8);
            board::con_puts(" acc=");
            board::con_dec(acc);
            board::con_puts(" rrej=");
            board::con_dec(rrej);
            board::con_puts(" fill=");
            board::con_hex(fill, 8);
            board::con_puts(" miss=");
            board::con_dec(miss);
            board::con_puts(" txl=");
            board::con_dec(txl_a);
            board::con_putc(b'/');
            board::con_dec(txl_b);
            board::con_puts(" cdrp=");
            board::con_dec(cdrp);
            if let Some(cfg) = app.node().active_config() {
                board::con_puts("\ncfg tok=");
                board::con_hex(cfg.token(), 8);
                board::con_puts(" tx=");
                board::con_dec(cfg.tx_streams().len() as u32);
                board::con_puts(" rx=");
                board::con_dec(cfg.rx_streams().len() as u32);
                for t in cfg.tx_streams().take(4) {
                    board::con_puts(" T[id=");
                    board::con_dec(u32::from(t.dst_stream_id));
                    board::con_puts(" fpp=");
                    board::con_dec(u32::from(t.fpp));
                    board::con_puts(" ch=");
                    board::con_dec(t.channels().len() as u32);
                    board::con_puts("]");
                }
                for r in cfg.rx_streams().take(4) {
                    board::con_puts(" R[id=");
                    board::con_dec(u32::from(r.stream_id));
                    board::con_puts(" fpp=");
                    board::con_dec(u32::from(r.fpp));
                    board::con_puts(" ch=");
                    board::con_dec(u32::from(r.channel_count));
                    board::con_puts(" lat=");
                    board::con_hex(u32::from(r.latency_samples), 4);
                    board::con_puts("]");
                }
            } else {
                board::con_puts("\ncfg none");
            }
            board::con_puts("\n");
        }
        Some(b'w') => {
            let cfg = app.config();
            let cap = fpga.bus.read32(REG_CAP_ID);
            let tri = fpga.bus.read32(REG_TRI_CTRL);
            let sstat = fpga.bus.read32(REG_SMART_STAT);
            let sbcast = fpga.bus.read32(REG_SMART_BCAST);
            let (a67_tx, a67_rx, a67_drp) = fpga.read_aes67_counts();
            board::con_puts("cap=");
            board::con_hex(cap, 8);
            board::con_puts(" flash_kib=");
            board::con_dec(u32::from(board::flash_kib()));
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
            board::con_puts("\ntri=");
            board::con_hex(tri, 8);
            board::con_puts(" sstat=");
            board::con_hex(sstat, 8);
            board::con_puts(" sbcast=");
            board::con_hex(sbcast, 8);
            board::con_puts(" a67=");
            board::con_dec(a67_tx);
            board::con_putc(b'/');
            board::con_dec(a67_rx);
            board::con_putc(b'/');
            board::con_dec(a67_drp);
            board::con_puts(" saved=");
            board::con_putc(if app.config_store.is_saved() { b'1' } else { b'0' });
            board::con_puts("\n");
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
