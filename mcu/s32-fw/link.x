/*
 * Behringer S32 / Midas DL32 application slot (GD32F303, behind the locked
 * 8 KB USB-HID bootloader).
 *
 * FLASH: 0x08002000 .. 0x0803EFFF (bootloader blocks 4..0x7D, 244 KB).
 * CFG:   0x0803F000 .. 0x0803FFFF (dual 2 KB config pages, 4 KB reserved).
 * RAM:   0x20000000 .. 0x20004FFF (20 KB minimum across medium/high-density S32/DL32 parts).
 *        .data/.bss from the bottom, the main stack from the top; Reset_Handler paints the gap
 *        with 0xA5A5A5A5.
 *
 * The vector table is 16 + 68 words. Words 7..10 (0x1C..0x28) are the
 * Cortex-M reserved slots that tools/s32_image.py fills with the image header
 * (tag / len / crc / "byTZ"); the firmware keeps them 0.
 */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08002000, LENGTH = 244K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
}

ENTRY(Reset_Handler)
EXTERN(__VECTORS)

_estack = ORIGIN(RAM) + LENGTH(RAM);
/* Minimum free RAM left for the main stack (link fails below this). */
_min_stack = 0x1000;

SECTIONS
{
    .vector_table ORIGIN(FLASH) :
    {
        KEEP(*(.vector_table));
    } > FLASH

    .text :
    {
        *(.text .text.*);
        . = ALIGN(4);
    } > FLASH

    .rodata : ALIGN(4)
    {
        *(.rodata .rodata.*);
        *(.data.rel.ro .data.rel.ro.*);
        . = ALIGN(4);
    } > FLASH

    .data : ALIGN(4)
    {
        _sdata = .;
        *(.data .data.*);
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH
    _sidata = LOADADDR(.data);
    _app_end = LOADADDR(.data) + SIZEOF(.data);

    .bss (NOLOAD) : ALIGN(4)
    {
        _sbss = .;
        *(.bss .bss.*);
        *(COMMON);
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    /DISCARD/ :
    {
        *(.ARM.exidx .ARM.exidx.*);
        *(.ARM.extab .ARM.extab.*);
    }
}

ASSERT(ADDR(.vector_table) == 0x08002000, "vector table must sit at the app base 0x08002000");
ASSERT(SIZEOF(.vector_table) == (16 + 68) * 4, "vector table must hold 16 + 68 entries");
ASSERT(_app_end <= 0x0803F000, "image exceeds the 244 KB app area");
ASSERT(_ebss + _min_stack <= _estack, "less than 4 KB RAM left for the stack");
