//! Startup: reset handler (assembly), 84-entry vector table and fault handlers.
//!
//! `Reset_Handler` runs before any Rust code, so `.data`/`.bss` are initialised in
//! assembly (no Rust code executes on uninitialised statics). Coming from the stock
//! bootloader rather than a real reset, it first masks interrupts, stops SysTick and
//! clears every NVIC enable/pending bit, then points `SCB_VTOR` at the app table.

use crate::board;

core::arch::global_asm!(
    r#"
    .syntax unified
    .thumb
    .section .text.Reset_Handler,"ax",%progbits
    .global Reset_Handler
    .type Reset_Handler,%function
    .thumb_func
Reset_Handler:
    cpsid   i
    ldr     r0, =0xE000E010      @ SYST_CSR: SysTick off (bootloader may run it)
    movs    r1, #0
    str     r1, [r0]
    ldr     r0, =0xE000E180      @ NVIC_ICER0..2: disable all IRQs
    ldr     r2, =0xE000E280      @ NVIC_ICPR0..2: clear all pending
    mvns    r1, r1
    str     r1, [r0]
    str     r1, [r0, #4]
    str     r1, [r0, #8]
    str     r1, [r2]
    str     r1, [r2, #4]
    str     r1, [r2, #8]
    ldr     r0, =0xE000ED08      @ SCB_VTOR = app vector table (0x08002000)
    ldr     r1, =__VECTORS
    str     r1, [r0]
    dsb
    isb
    ldr     r0, =_estack         @ re-seat MSP from our own table value
    msr     msp, r0
    ldr     r0, =_sdata          @ copy .data
    ldr     r1, =_edata
    ldr     r2, =_sidata
2:  cmp     r0, r1
    bhs     3f
    ldr     r3, [r2], #4
    str     r3, [r0], #4
    b       2b
3:  ldr     r0, =_sbss           @ zero .bss
    ldr     r1, =_ebss
    movs    r3, #0
4:  cmp     r0, r1
    bhs     5f
    str     r3, [r0], #4
    b       4b
5:  ldr     r0, =_ebss           @ paint the free stack area (high-water mark)
    mov     r1, sp
    subs    r1, #64
    ldr     r3, =0xA5A5A5A5
6:  cmp     r0, r1
    bhs     7f
    str     r3, [r0], #4
    b       6b
7:  bl      s32_main
    udf     #0
    .ltorg
    .size Reset_Handler, . - Reset_Handler
"#
);

#[derive(Clone, Copy)]
#[repr(C)]
pub union Vector {
    handler: unsafe extern "C" fn(),
    sp: *const u8,
    reserved: usize,
}

// SAFETY: the table is immutable and only read by the hardware.
unsafe impl Sync for Vector {}

extern "C" {
    static _estack: u8;
    fn Reset_Handler();
}

const NUM_IRQ: usize = 68;
const USB_LP_IRQ: usize = 20;

unsafe extern "C" fn default_handler() {
    board::fault_mute();
    loop {
        core::hint::spin_loop();
    }
}

unsafe extern "C" fn systick_handler() {
    board::systick_isr();
}

#[cfg(feature = "usb-cdc")]
unsafe extern "C" fn usb_lp_handler() {
    crate::usbcdc::isr();
}
#[cfg(not(feature = "usb-cdc"))]
use default_handler as usb_lp_handler;

#[link_section = ".vector_table"]
#[no_mangle]
#[used]
pub static __VECTORS: [Vector; 16 + NUM_IRQ] = {
    let d = Vector { handler: default_handler };
    let z = Vector { reserved: 0 };
    let mut v = [d; 16 + NUM_IRQ];
    // Only the address of the linker-provided symbol is taken.
    v[0] = Vector { sp: core::ptr::addr_of!(_estack) };
    v[1] = Vector { handler: Reset_Handler };
    // 0x1C..0x28: reserved words, filled by tools/s32_image.py (tag, len, crc, marker).
    v[7] = z;
    v[8] = z;
    v[9] = z;
    v[10] = z;
    // 0x34: bootloader version word (inverted BCD MM.DD in low 16 bits, e.g. 12.27 -> 0x0000D8ED).
    v[13] = Vector { reserved: crate::FW_BOOT_VER_WORD };
    v[15] = Vector { handler: systick_handler };
    v[16 + USB_LP_IRQ] = Vector { handler: usb_lp_handler };
    v
};

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // Live-sound invariant: isolate the analog outputs first; the armed watchdog
    // then restarts the box (outputs stay muted through reset and boot).
    board::fault_mute();
    loop {
        core::hint::spin_loop();
    }
}
