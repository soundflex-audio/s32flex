//! Behringer S32 board support for GD32F303.
//!
//! Hardware facts implemented per GD32F303 / STM32F103 (RM0008) and S32 board pinout:
//! - 12 MHz crystal x 6 PLL -> 72 MHz SYSCLK, 36 MHz APB1, 72 MHz APB2, 48 MHz USB (PLL / 1.5)
//! - Remapped USART1 (PB6/PB7) at 38400 bps mirrored with optional USB CDC-ACM console
//! - Two-stage output mute: PA8 soft-mute (active high) + PB10 output relay (active high)
//! - ECP5 SPI flash boot control via PC13 (`PROGRAMN`) and PC14 (`DONE`)
//! - Aux serial bus on PB13 (SCK, idle high) / PB15 (MOSI) for converters (PC4 / PB12)
//!   and dual 16-channel preamp shift chains (PB0 bank 1: ch 1..16, PC5 bank 0: ch 17..32)

use crate::regs::*;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use s32_core::app::{Board, MuteState};
use s32_core::config::{config_page_base, FlashStorage, RECORD_AREA};
use s32_core::preamp::IMAGE_BYTES;
use soundflex_protocol::eth::Mac;

// A short press during slow foreground work must survive until the next
// SPI transaction boundary. Only the foreground ever talks to the FPGA.
static MUTE_PENDING: AtomicBool = AtomicBool::new(false);
static MUTE_LAST_TICK: AtomicBool = AtomicBool::new(false);
static TICKS_MS: AtomicU32 = AtomicU32::new(0);
static CONV_DBL: AtomicU32 = AtomicU32::new(0);
// Foreground-only console capture: 0 = live output, bit 31 = capturing (bit 30 = captured byte
// in bits 7..0; otherwise low bits hold remaining skip count). No ISR calls con_putc.
static CON_CAP: AtomicU32 = AtomicU32::new(0);
const CAP_ACTIVE: u32 = 0x8000_0000;
const CAP_DONE: u32 = 0xC000_0000;
const CAP_DONE_BIT: u32 = 0x4000_0000;

const POLL_LIMIT: u32 = 1_000_000;

// Pin masks
const PA8_SOFT_MUTE: u32 = 1 << 8;
const PB0_PREAMP_B1_CS: u32 = 1 << 0;
const PB1_LATCH_A: u32 = 1 << 1;
const PB9_LATCH_B: u32 = 1 << 9;
const PB10_RELAY_EN: u32 = 1 << 10;
const PB11_MUTE_BTN: u32 = 1 << 11;
const PB12_DAC_CS: u32 = 1 << 12;
const PB13_AUX_SCK: u32 = 1 << 13;
const PB15_AUX_MOSI: u32 = 1 << 15;
const PC4_ADC_CS: u32 = 1 << 4;
const PC5_PREAMP_B0_CS: u32 = 1 << 5;
const PC13_FPGA_PROGN: u32 = 1 << 13;
const PC14_FPGA_DONE: u32 = 1 << 14;

fn poll_mask(addr: u32, mask: u32, expected: u32) -> bool {
    for _ in 0..POLL_LIMIT {
        if (r32(addr) & mask) == expected {
            return true;
        }
    }
    false
}

/// Bring up 72 MHz SYSCLK from the 12 MHz crystal (x6 PLL, APB1 /2, USB /1.5) and gate clocks.
fn init_clocks() -> bool {
    const HSEON: u32 = 1 << 16;
    const HSERDY: u32 = 1 << 17;
    const PLLON: u32 = 1 << 24;
    const PLLRDY: u32 = 1 << 25;

    modify32(RCC_CR, 0, HSEON);
    if !poll_mask(RCC_CR, HSERDY, HSERDY) {
        return false;
    }
    w32(FLASH_ACR, 0x0000_0032); // 2 flash wait states + prefetch enabled
    w32(RCC_CFGR, 0x0011_0000); // PLLSRC = HSE, PLLMUL = x6 (72 MHz)
    modify32(RCC_CR, 0, PLLON);
    if !poll_mask(RCC_CR, PLLRDY, PLLRDY) {
        return false;
    }
    modify32(RCC_CR, 0, 1); // keep HSI enabled
    modify32(RCC_CFGR, 0, 0x0000_C402); // SW = PLL, APB1 /2, ADC /8, USB = PLL / 1.5
    if !poll_mask(RCC_CFGR, 0x0C, 0x08) {
        return false;
    }

    // Peripheral clock enables: DMA1/SRAM/FLITF/CRC, AFIO/GPIOA..D/SPI1/USART1, TIM2/SPI2/USART2..3/USB
    w32(RCC_AHBENR, 0x0000_0055);
    w32(RCC_APB2ENR, 0x0000_583D);
    w32(RCC_APB1ENR, 0x0086_4001);
    true
}

/// Configure S32 GPIO directions with analog outputs safely muted (`PA8 = 1`, `PB10 = 0`).
fn init_gpio() {
    let ports: [(u32, u32, u32, u32); 4] = [
        (GPIOA, 0x0111, 0xB413_4993, 0x444B_B241),
        (GPIOB, 0xBA22, 0x4984_B821, 0x1811_8111),
        (GPIOC, 0x6010, 0x1111_8811, 0x8818_4911),
        (GPIOD, 0x0000, 0x0000_0134, 0x4444_4444),
    ];
    for (base, odr, crl, crh) in ports {
        w32(base + ODR, odr);
        w32(base + CRL, crl);
        if base != GPIOD {
            w32(base + CRH, crh);
        }
    }
    w32(AFIO_MAPR, 0x14); // USART1 remap to PB6/PB7, SWJ config
}

pub fn init() {
    if !init_clocks() {
        // Without the 12 MHz crystal stay safely muted in an idle loop until reset.
        loop {
            cortex_m::asm::nop();
        }
    }
    init_gpio();
    // Enable Cortex-M DWT cycle counter (72 MHz) for masked-IRQ Flash erase/program millis compensation.
    modify32(DCB_DEMCR, 0, 1 << 24); // TRCENA
    w32(DWT_CYCCNT, 0);
    modify32(DWT_CTRL, 0, 1); // CYCCNTENA
    w16(USART1_BRR, 0x0753); // 72 MHz / 1875 = 38400 bps
    w16(USART1_CR1, 0x200C); // UE | TE | RE
}

/// Configure 1 ms SysTick from AHB / 8 (9 MHz) and unmask interrupts.
pub fn systick_init() {
    modify32(SCB_SHPR3, 0xFF00_0000, 0xC000_0000);
    w32(SYST_RVR, 9_000 - 1);
    w32(SYST_CVR, 0);
    w32(SYST_CSR, 0x3); // ENABLE | TICKINT (external ref = AHB/8)
    // SAFETY: vector table is complete and VTOR points to it before enabling IRQs.
    unsafe { cortex_m::interrupt::enable() };
}

pub fn systick_isr() {
    TICKS_MS.fetch_add(1, Ordering::Relaxed);
    let down = mute_button_down();
    if down && !MUTE_LAST_TICK.load(Ordering::Relaxed) {
        MUTE_PENDING.store(true, Ordering::Relaxed);
    }
    MUTE_LAST_TICK.store(down, Ordering::Relaxed);
}

pub fn millis() -> u32 {
    TICKS_MS.load(Ordering::Relaxed)
}

pub fn delay_ms(ms: u32) {
    let start = millis();
    while millis().wrapping_sub(start) < ms {
        cortex_m::asm::nop();
    }
}

pub fn mute_pending() -> bool {
    MUTE_PENDING.load(Ordering::Relaxed)
}

pub fn con_cap_start(skip: u16) {
    CON_CAP.store(CAP_ACTIVE | u32::from(skip), Ordering::Relaxed);
}

pub fn con_cap_done() -> bool {
    (CON_CAP.load(Ordering::Relaxed) & CAP_DONE_BIT) != 0
}

pub fn con_cap_end() -> Option<u8> {
    let cap = CON_CAP.load(Ordering::Relaxed);
    CON_CAP.store(0, Ordering::Relaxed);
    ((cap & CAP_DONE_BIT) != 0).then_some(cap as u8)
}

pub fn con_putc(c: u8) {
    let cap = CON_CAP.load(Ordering::Relaxed);
    if cap != 0 {
        if (cap & CAP_DONE_BIT) == 0 {
            let next = if cap == CAP_ACTIVE {
                CAP_DONE | u32::from(c)
            } else {
                cap - 1
            };
            CON_CAP.store(next, Ordering::Relaxed);
        }
        return;
    }
    // A diagnostic line may be truncated rather than blocking a new press.
    while (r16(USART1_SR) & 0x0080) == 0 {
        if mute_pending() {
            return;
        }
    }
    w16(USART1_DR, u16::from(c));
    #[cfg(feature = "usb-cdc")]
    crate::usbcdc::putc(c);
}

pub fn con_puts(s: &str) {
    for &b in s.as_bytes() {
        if b == b'\n' {
            con_putc(b'\r');
        }
        con_putc(b);
    }
}

pub fn con_dec(mut v: u32) {
    let mut digits = [0u8; 10];
    let mut len = 0;
    loop {
        digits[len] = b'0' + (v % 10) as u8;
        len += 1;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    while len > 0 {
        len -= 1;
        con_putc(digits[len]);
    }
}

pub fn con_hex(v: u32, digits: usize) {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let n = digits.clamp(1, 8);
    for i in (0..n).rev() {
        con_putc(HEX[((v >> (i * 4)) & 0xF) as usize]);
    }
}

pub fn con_getc() -> Option<u8> {
    if (r16(USART1_SR) & 0x0020) != 0 {
        return Some(r16(USART1_DR) as u8);
    }
    #[cfg(feature = "usb-cdc")]
    {
        crate::usbcdc::getc()
    }
    #[cfg(not(feature = "usb-cdc"))]
    {
        None
    }
}

/// Drive the 4 status LEDs on `PC9..PC6` (bit 0 = PC9 .. bit 3 = PC6).
pub fn leds(mask: u32) {
    const PINS: [u32; 4] = [1 << 9, 1 << 8, 1 << 7, 1 << 6];
    for (idx, &pin) in PINS.iter().enumerate() {
        if (mask & (1 << idx)) != 0 {
            set(GPIOC, pin);
        } else {
            clr(GPIOC, pin);
        }
    }
}

/// Set 22 kHz PWM on `TIM2_CH2` (`PA1`, ARR = 3272 -> 72 MHz / 3273).
pub fn pwm_set(duty_pct: u32) {
    const ARR: u32 = 0x0CC8;
    let pct = duty_pct.min(100);
    w16(TIM2_BASE + 0x00, 1);
    w16(TIM2_BASE + 0x18, 0x6000);
    w16(TIM2_BASE + 0x20, 0x0010);
    w16(TIM2_BASE + 0x2C, ARR as u16);
    w16(TIM2_BASE + 0x38, ((ARR * pct) / 100) as u16);
}

/// Active-low front-panel `MUTE ALL` switch (`PB11`, configured as pull-up input).
pub fn mute_button_down() -> bool {
    (r32(GPIOB + IDR) & PB11_MUTE_BTN) == 0
}

/// Two-stage analog output mute: soft-mute first, then open the relay after 20 ms.
pub fn mute_set(state: MuteState) {
    match state {
        MuteState::Running => {
            clr(GPIOA, PA8_SOFT_MUTE);
            set(GPIOB, PB10_RELAY_EN);
        }
        MuteState::Muted => {
            set(GPIOA, PA8_SOFT_MUTE);
            set(GPIOB, PB10_RELAY_EN);
        }
        MuteState::MutedNoClock => {
            set(GPIOA, PA8_SOFT_MUTE);
            delay_ms(20);
            clr(GPIOB, PB10_RELAY_EN);
        }
    }
}

/// Emergency mute usable inside fault / panic handlers without relying on SysTick.
pub fn fault_mute() {
    set(GPIOA, PA8_SOFT_MUTE);
    cortex_m::asm::delay(1_440_000); // ~20 ms at 72 MHz
    clr(GPIOB, PB10_RELAY_EN);
}

/// Pulse `PROGRAMN` (`PC13`), float SPI1 pins so ECP5 boots from SPI flash, wait for `DONE` (`PC14`).
fn pulse_fpga_boot() -> bool {
    clr(GPIOC, PC13_FPGA_PROGN);
    w16(SPI1_CR1, 0);
    set(GPIOA, 0x0011);
    modify32(GPIOA + CRL, 0xFFF0_000F, 0x8880_0008);
    set(GPIOC, PC13_FPGA_PROGN);

    let start = millis();
    while (r32(GPIOC + IDR) & PC14_FPGA_DONE) == 0 && millis().wrapping_sub(start) < 4_000 {
        cortex_m::asm::nop();
    }
    set(GPIOB, PB9_LATCH_B);
    (r32(GPIOC + IDR) & PC14_FPGA_DONE) != 0
}

pub fn fpga_load() -> bool {
    pulse_fpga_boot() || pulse_fpga_boot()
}

/// Shift one byte MSB-first on the auxiliary serial bus (`PB13` SCK idle high, `PB15` MOSI).
fn shift_aux_byte(mut byte: u8) {
    for _ in 0..8 {
        if (byte & 0x80) != 0 {
            set(GPIOB, PB15_AUX_MOSI);
        } else {
            clr(GPIOB, PB15_AUX_MOSI);
        }
        clr(GPIOB, PB13_AUX_SCK);
        cortex_m::asm::delay(12);
        set(GPIOB, PB13_AUX_SCK);
        cortex_m::asm::delay(12);
        byte <<= 1;
    }
}

fn write_aux_device(port: u32, cs_mask: u32, bytes: &[u8]) {
    clr(port, cs_mask);
    for &b in bytes {
        shift_aux_byte(b);
    }
    set(port, cs_mask);
}

/// Program on-board ADC/DAC control registers (CS5368, CS4385 & PCM1690 TDM8 setup).
/// At 88.2 / 96 kHz (`dbl = true`), switches converters to double-speed / high-speed TDM8 (MCLK = BCLK = 256*Fs).
pub fn converters_init(dbl: bool) {
    let seq: [(u32, u32, [u8; 3], usize); 7] = [
        (GPIOC, PC4_ADC_CS, [0x9E, 0x01, if dbl { 0x9B } else { 0x8B }], 3),
        (GPIOB, PB12_DAC_CS, [0x30, 0x02, 0x81], 3),
        (GPIOB, PB12_DAC_CS, [0x30, 0x03, if dbl { 0xC1 } else { 0xC0 }], 3),
        (GPIOB, PB12_DAC_CS, [0x30, 0x08, 0x00], 3),
        (GPIOB, PB12_DAC_CS, [0x30, 0x02, 0x80], 3),
        (GPIOB, PB12_DAC_CS, [0x40, if dbl { 0xAE } else { 0xAD }, 0], 2),
        (GPIOB, PB12_DAC_CS, [0x41, if dbl { 0x88 } else { 0x86 }, 0], 2),
    ];
    for (port, cs, data, len) in seq {
        write_aux_device(port, cs, &data[..len]);
        // Satisfy PCM1690 t_MHH (>= 100 ns CS high between consecutive frames) even if inlined.
        cortex_m::asm::delay(240);
    }
}

/// Shift an 18-byte preamp gain/48V chain (`bank != 0`: ch 1..16 on PB0; `bank == 0`: ch 17..32 on PC5).
pub fn preamp_write(bank: u8, image: &[u8; IMAGE_BYTES]) {
    let (port, cs) = if bank != 0 {
        (GPIOB, PB0_PREAMP_B1_CS)
    } else {
        (GPIOC, PC5_PREAMP_B0_CS)
    };
    write_aux_device(port, cs, image);
    clr(GPIOB, PB1_LATCH_A | PB9_LATCH_B);
}

/// Arm independent watchdog (`/64` prescaler on 40 kHz IRC -> 1.6 ms/tick).
pub fn iwdg_start(reload: u16) {
    w32(IWDG_KR, 0x5555);
    w32(IWDG_PR, 4);
    w32(IWDG_RLR, u32::from(reload & 0x0FFF));
    w32(IWDG_KR, 0xAAAA);
    w32(IWDG_KR, 0xCCCC);
}

pub fn iwdg_feed() {
    w32(IWDG_KR, 0xAAAA);
}

/// Derive a stable locally administered MAC (`02:53:xx:xx:xx:xx`) from the 96-bit silicon UID.
pub fn uid_mac() -> Mac {
    let mut words = [0u32; 3];
    for (i, w) in words.iter_mut().enumerate() {
        // SAFETY: 96-bit factory UID words at `0x1FFF_F7E8..0x1FFF_F7F4` are read-only ROM.
        *w = unsafe { core::ptr::read_volatile((UID_BASE + (i as u32) * 4) as *const u32) };
    }
    let mut h = words[0] ^ words[1].rotate_left(11) ^ words[2].rotate_left(23);
    h ^= h >> 16;
    h = h.wrapping_mul(0x7FEB_352D);
    h ^= h >> 15;
    h = h.wrapping_mul(0x846C_A68B);
    h ^= h >> 16;
    let b = h.to_be_bytes();
    Mac([0x02, 0x53, b[0], b[1], b[2], b[3]])
}

pub fn system_reset() -> ! {
    w32(SCB_AIRCR, 0x05FA_0004);
    loop {
        cortex_m::asm::nop();
    }
}

const FLASH_KEY1: u32 = 0x4567_0123;
const FLASH_KEY2: u32 = 0xCDEF_89AB;
const FLASH_SR_BSY: u32 = 1 << 0;
const FLASH_SR_ERR: u32 = (1 << 2) | (1 << 4);
const FLASH_SR_CLR: u32 = (1 << 2) | (1 << 4) | (1 << 5);
const FLASH_CR_PG: u32 = 1 << 0;
const FLASH_CR_PER: u32 = 1 << 1;
const FLASH_CR_STRT: u32 = 1 << 6;
const FLASH_CR_LOCK: u32 = 1 << 7;
const FLASH_ERASE_TIMEOUT: u32 = 12_000_000;
const FLASH_PROG_TIMEOUT: u32 = 200_000;

/// Erase the physical page holding one record, with IRQs masked.
#[link_section = ".data"]
#[inline(never)]
pub fn flash_erase_page_sram(page_addr: u32) -> bool {
    if !record_range(page_addr, RECORD_AREA) {
        return false;
    }
    let primask: u32;
    // SAFETY: masks IRQs during single-bank Flash erase so no ISR fetches from Flash.
    unsafe {
        core::arch::asm!("mrs {}, primask", "cpsid i", out(reg) primask, options(nomem, nostack));
        core::ptr::write_volatile(IWDG_KR as *mut u32, 0xAAAA);

        let cr = core::ptr::read_volatile(FLASH_CR as *const u32);
        if (cr & FLASH_CR_LOCK) != 0 {
            core::ptr::write_volatile(FLASH_KEYR as *mut u32, FLASH_KEY1);
            core::ptr::write_volatile(FLASH_KEYR as *mut u32, FLASH_KEY2);
        }
        core::ptr::write_volatile(FLASH_SR as *mut u32, FLASH_SR_CLR);
        core::ptr::write_volatile(FLASH_CR as *mut u32, FLASH_CR_PER);
        core::ptr::write_volatile(FLASH_AR as *mut u32, page_addr);
        core::ptr::write_volatile(FLASH_CR as *mut u32, FLASH_CR_PER | FLASH_CR_STRT);
        core::arch::asm!("dsb", "isb", options(nostack));

        let mut timeout = FLASH_ERASE_TIMEOUT;
        while (core::ptr::read_volatile(FLASH_SR as *const u32) & FLASH_SR_BSY) != 0 && timeout > 0 {
            timeout -= 1;
        }
        let sr = core::ptr::read_volatile(FLASH_SR as *const u32);
        if (sr & FLASH_SR_BSY) != 0 {
            // Bank still busy after timeout: NEVER re-enable IRQs or return to Flash.
            // Mute outputs, request controlled system reset from SRAM, and spin without feeding IWDG.
            core::ptr::write_volatile((GPIOA + BSRR) as *mut u32, PA8_SOFT_MUTE);
            core::ptr::write_volatile((GPIOB + BRR) as *mut u32, PB10_RELAY_EN);
            core::ptr::write_volatile(SCB_AIRCR as *mut u32, 0x05FA_0004);
            core::arch::asm!("dsb", "isb", options(nostack));
            loop {
                core::arch::asm!("nop", options(nomem, nostack));
            }
        }
        core::ptr::write_volatile(FLASH_SR as *mut u32, FLASH_SR_CLR);
        core::ptr::write_volatile(FLASH_CR as *mut u32, FLASH_CR_LOCK);
        core::ptr::write_volatile(IWDG_KR as *mut u32, 0xAAAA);
        core::arch::asm!("dsb", "isb", options(nostack));
        if (primask & 1) == 0 {
            core::arch::asm!("cpsie i", options(nomem, nostack));
        }
        (sr & FLASH_SR_ERR) == 0
    }
}

/// Program 16-bit half-words into GD32F303 config Flash from SRAM with IRQs masked.
#[link_section = ".data"]
#[inline(never)]
pub fn flash_program_halfwords_sram(dst_addr: u32, ptr: *const u16, count: usize) -> bool {
    let byte_len = count.saturating_mul(2) as u32;
    if (dst_addr & 1) != 0 || !record_range(dst_addr, byte_len as usize) {
        return false;
    }
    let primask: u32;
    // SAFETY: masks IRQs during single-bank Flash programming; range bounded to config pages.
    unsafe {
        core::arch::asm!("mrs {}, primask", "cpsid i", out(reg) primask, options(nomem, nostack));
        core::ptr::write_volatile(IWDG_KR as *mut u32, 0xAAAA);

        let cr = core::ptr::read_volatile(FLASH_CR as *const u32);
        if (cr & FLASH_CR_LOCK) != 0 {
            core::ptr::write_volatile(FLASH_KEYR as *mut u32, FLASH_KEY1);
            core::ptr::write_volatile(FLASH_KEYR as *mut u32, FLASH_KEY2);
        }
        core::ptr::write_volatile(FLASH_SR as *mut u32, FLASH_SR_CLR);
        core::ptr::write_volatile(FLASH_CR as *mut u32, FLASH_CR_PG);

        let mut ok = true;
        let mut i = 0usize;
        while i < count {
            if (i & 63) == 0 {
                core::ptr::write_volatile(IWDG_KR as *mut u32, 0xAAAA);
            }
            let val = core::ptr::read(ptr.add(i));
            let target = (dst_addr + (i as u32) * 2) as *mut u16;
            core::ptr::write_volatile(target, val);
            core::arch::asm!("dsb", "isb", options(nostack));

            let mut timeout = FLASH_PROG_TIMEOUT;
            while (core::ptr::read_volatile(FLASH_SR as *const u32) & FLASH_SR_BSY) != 0 && timeout > 0 {
                timeout -= 1;
            }
            let sr = core::ptr::read_volatile(FLASH_SR as *const u32);
            if (sr & FLASH_SR_BSY) != 0 {
                // Bank still busy after timeout: NEVER re-enable IRQs or return to Flash.
                core::ptr::write_volatile((GPIOA + BSRR) as *mut u32, PA8_SOFT_MUTE);
                core::ptr::write_volatile((GPIOB + BRR) as *mut u32, PB10_RELAY_EN);
                core::ptr::write_volatile(SCB_AIRCR as *mut u32, 0x05FA_0004);
                core::arch::asm!("dsb", "isb", options(nostack));
                loop {
                    core::arch::asm!("nop", options(nomem, nostack));
                }
            }
            core::ptr::write_volatile(FLASH_SR as *mut u32, FLASH_SR_CLR);
            if (sr & FLASH_SR_ERR) != 0 {
                ok = false;
                break;
            }
            i += 1;
        }

        core::ptr::write_volatile(FLASH_CR as *mut u32, FLASH_CR_LOCK);
        core::ptr::write_volatile(IWDG_KR as *mut u32, 0xAAAA);
        core::arch::asm!("dsb", "isb", options(nostack));
        if (primask & 1) == 0 {
            core::arch::asm!("cpsie i", options(nomem, nostack));
        }
        ok
    }
}

#[inline(always)]
pub fn flash_kib() -> u16 {
    r16(FLASH_SIZE_KIB)
}

#[inline(always)]
fn page_base(page_idx: u8) -> Option<u32> {
    config_page_base(flash_kib(), page_idx)
}

// Recheck immediately before unlocking the controller. An absent or
// unrecognized density never enables a read, erase or write of config Flash.
#[inline(always)]
fn record_range(addr: u32, bytes: usize) -> bool {
    let kib = flash_kib();
    let Some(a) = config_page_base(kib, 0) else { return false };
    let Some(b) = config_page_base(kib, 1) else { return false };
    bytes <= RECORD_AREA && (addr.wrapping_sub(a).min(addr.wrapping_sub(b)) as usize <= RECORD_AREA - bytes)
}

/// Compensate `TICKS_MS` for SysTick interrupts missed while IRQs were masked during SRAM Flash ops.
fn compensate_millis<F: FnOnce() -> bool>(f: F) -> bool {
    const CYCLES_PER_MS: u32 = 72_000;
    let c0 = r32(DWT_CYCCNT);
    let t0 = millis();
    let ok = f();
    let c1 = r32(DWT_CYCCNT);
    let t1 = millis();
    let elapsed_ms = c1.wrapping_sub(c0) / CYCLES_PER_MS;
    let observed_ms = t1.wrapping_sub(t0);
    if elapsed_ms > observed_ms {
        TICKS_MS.fetch_add(elapsed_ms - observed_ms, Ordering::Relaxed);
    }
    ok
}

/// [`Board`] implementation binding `s32-core` to the GD32F303 hardware.
pub struct S32Board;

impl FlashStorage for S32Board {
    fn read_page(&mut self, page_idx: u8, offset: usize, out: &mut [u8]) -> bool {
        let Some(base) = page_base(page_idx) else {
            return false;
        };
        if offset.saturating_add(out.len()) > RECORD_AREA {
            return false;
        }
        let src = (base as usize + offset) as *const u8;
        for (i, b) in out.iter_mut().enumerate() {
            // SAFETY: address is strictly within the selected configuration record.
            *b = unsafe { core::ptr::read_volatile(src.add(i)) };
        }
        true
    }

    fn erase_page(&mut self, page_idx: u8) -> bool {
        let Some(base) = page_base(page_idx) else {
            return false;
        };
        compensate_millis(|| flash_erase_page_sram(base))
    }

    fn program_halfwords(&mut self, page_idx: u8, offset: usize, data: &[u16]) -> bool {
        let Some(base) = page_base(page_idx) else {
            return false;
        };
        if (offset & 1) != 0 || offset.saturating_add(data.len().saturating_mul(2)) > RECORD_AREA {
            return false;
        }
        compensate_millis(|| flash_program_halfwords_sram(base + offset as u32, data.as_ptr(), data.len()))
    }
}

impl Board for S32Board {
    fn millis(&mut self) -> u32 {
        millis()
    }

    fn preamp_write(&mut self, bank: u8, image: &[u8; IMAGE_BYTES]) {
        preamp_write(bank, image);
    }

    fn set_mute(&mut self, state: MuteState) {
        mute_set(state);
    }

    fn set_sample_rate(&mut self, hz: u32) {
        CONV_DBL.store(u32::from(hz >= 88_200), Ordering::Relaxed);
    }

    fn reinit_converters(&mut self, hz: u32) {
        let dbl = hz >= 88_200;
        CONV_DBL.store(u32::from(dbl), Ordering::Relaxed);
        converters_init(dbl);
    }

    fn set_identify(&mut self, _on: bool) {
        // Driven by `S32App::poll_status_leds()` (offset R/Y/G chase).
    }

    fn feed_watchdog(&mut self) {
        iwdg_feed();
    }

    fn wait_for_fade(&mut self) {
        // 128 samples at 44.1 kHz plus synchronizer margin. Never wait on the audio clock.
        let ms = millis();
        let start = r32(DWT_CYCCNT);
        while r32(DWT_CYCCNT).wrapping_sub(start) < 72_000 * 3
            && millis().wrapping_sub(ms) < 4
            && !mute_pending()
            && !mute_button_down()
        {}
    }

    fn mute_switch_active(&mut self) -> bool {
        MUTE_PENDING.swap(false, Ordering::Relaxed) || mute_button_down()
    }

    fn flash_read_page(&mut self, page_idx: u8, offset: usize, out: &mut [u8]) -> bool {
        <Self as FlashStorage>::read_page(self, page_idx, offset, out)
    }

    fn flash_erase_page(&mut self, page_idx: u8) -> bool {
        <Self as FlashStorage>::erase_page(self, page_idx)
    }

    fn flash_program_halfwords(&mut self, page_idx: u8, offset: usize, data: &[u16]) -> bool {
        <Self as FlashStorage>::program_halfwords(self, page_idx, offset, data)
    }

    fn request_reboot(&mut self) {
        system_reset();
    }
}
