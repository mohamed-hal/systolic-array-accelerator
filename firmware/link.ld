/* ============================================================================
 * Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
 * File    : firmware/link.ld
 * Target  : PicoRV32 RV32I — 32 KB Unified ITCM/DTCM (0x8000_0000 - 0x8000_7FFF)
 * ============================================================================ */

OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY
{
    BRAM (rwx) : ORIGIN = 0x80000000, LENGTH = 32K
}

SECTIONS
{
    .text 0x80000000 : {
        KEEP(*(.text.start))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > BRAM

    .data : {
        . = ALIGN(4);
        *(.data*)
        *(.sdata*)
        . = ALIGN(4);
    } > BRAM

    .bss (NOLOAD) : {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(.sbss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > BRAM

    _stack_top = ORIGIN(BRAM) + LENGTH(BRAM) - 16; /* 0x8000_7FF0 (§6.6) */
}
