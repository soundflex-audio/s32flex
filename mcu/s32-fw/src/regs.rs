//! Minimal volatile MMIO helpers and GD32F303 / STM32F103 peripheral addresses (RM0008).

#[inline(always)]
pub fn r32(addr: u32) -> u32 {
    // SAFETY: fixed, word-aligned peripheral register on GD32F303.
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

#[inline(always)]
pub fn w32(addr: u32, val: u32) {
    // SAFETY: fixed, word-aligned peripheral register on GD32F303.
    unsafe { core::ptr::write_volatile(addr as *mut u32, val) }
}

#[inline(always)]
pub fn r16(addr: u32) -> u16 {
    // SAFETY: fixed, halfword-aligned peripheral register on GD32F303.
    unsafe { core::ptr::read_volatile(addr as *const u16) }
}

#[inline(always)]
pub fn w16(addr: u32, val: u16) {
    // SAFETY: fixed, halfword-aligned peripheral register on GD32F303.
    unsafe { core::ptr::write_volatile(addr as *mut u16, val) }
}

#[inline(always)]
pub fn modify32(addr: u32, clear: u32, set_bits: u32) {
    w32(addr, (r32(addr) & !clear) | set_bits);
}

// ---- RCC / Flash ----
pub const RCC_CR: u32 = 0x4002_1000;
pub const RCC_CFGR: u32 = 0x4002_1004;
pub const RCC_AHBENR: u32 = 0x4002_1014;
pub const RCC_APB2ENR: u32 = 0x4002_1018;
pub const RCC_APB1ENR: u32 = 0x4002_101C;
pub const FLASH_ACR: u32 = 0x4002_2000;
pub const FLASH_KEYR: u32 = 0x4002_2004;
pub const FLASH_SR: u32 = 0x4002_200C;
pub const FLASH_CR: u32 = 0x4002_2010;
pub const FLASH_AR: u32 = 0x4002_2014;

// ---- GPIO / AFIO ----
pub const GPIOA: u32 = 0x4001_0800;
pub const GPIOB: u32 = 0x4001_0C00;
pub const GPIOC: u32 = 0x4001_1000;
pub const GPIOD: u32 = 0x4001_1400;
pub const AFIO_MAPR: u32 = 0x4001_0004;

pub const CRL: u32 = 0x00;
pub const CRH: u32 = 0x04;
pub const IDR: u32 = 0x08;
pub const ODR: u32 = 0x0C;
pub const BSRR: u32 = 0x10;
pub const BRR: u32 = 0x14;

#[inline(always)]
pub fn set(port: u32, mask: u32) {
    w32(port + BSRR, mask);
}

#[inline(always)]
pub fn clr(port: u32, mask: u32) {
    w32(port + BRR, mask);
}

// ---- SPI1 (MCU <-> ECP5) ----
pub const SPI1_CR1: u32 = 0x4001_3000;
pub const SPI1_SR: u32 = 0x4001_3008;
pub const SPI1_DR: u32 = 0x4001_300C;

// ---- USART1 (38400 bps debug header on remapped PB6/PB7) ----
pub const USART1_SR: u32 = 0x4001_3800;
pub const USART1_DR: u32 = 0x4001_3804;
pub const USART1_BRR: u32 = 0x4001_3808;
pub const USART1_CR1: u32 = 0x4001_380C;

// ---- TIM2 (22 kHz PWM on PA1) ----
pub const TIM2_BASE: u32 = 0x4000_0000;

// ---- IWDG ----
pub const IWDG_KR: u32 = 0x4000_3000;
pub const IWDG_PR: u32 = 0x4000_3004;
pub const IWDG_RLR: u32 = 0x4000_3008;

// ---- Cortex-M3/M4 System Control Space ----
pub const SYST_CSR: u32 = 0xE000_E010;
pub const SYST_RVR: u32 = 0xE000_E014;
pub const SYST_CVR: u32 = 0xE000_E018;
#[cfg(feature = "usb-cdc")]
pub const NVIC_ISER0: u32 = 0xE000_E100;
#[cfg(feature = "usb-cdc")]
pub const NVIC_ICPR0: u32 = 0xE000_E280;
#[cfg(feature = "usb-cdc")]
pub const NVIC_IPR_BASE: u32 = 0xE000_E400;
pub const SCB_AIRCR: u32 = 0xE000_ED0C;
pub const SCB_SHPR3: u32 = 0xE000_ED20;
pub const DCB_DEMCR: u32 = 0xE000_EDFC;
pub const DWT_CTRL: u32 = 0xE000_1000;
pub const DWT_CYCCNT: u32 = 0xE000_1004;

/// 96-bit factory unique device identifier (RM0008 / GD32F30x).
pub const FLASH_SIZE_KIB: u32 = 0x1FFF_F7E0;
pub const UID_BASE: u32 = 0x1FFF_F7E8;
