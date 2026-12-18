/* ============================================================================
 * Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
 * File    : firmware/start.S
 * Target  : PicoRV32 RV32I (PROGADDR_RESET = 0x8000_0000, PROGADDR_IRQ = 0x8000_0020)
 * Notes   : Implements exact §6.6 boot sequence and Rule R16 level-only ISR
 *           (maskirq, getq, retirq encoded as raw PicoRV32 custom-0 .word
 *           opcodes so ANY standard RV32I assembler/Clang/GCC compiles cleanly).
 * ============================================================================ */

.section .text.start, "ax"
.global _start
.global picorv32_maskirq

/* ----------------------------------------------------------------------------
 * Reset Vector @ 0x8000_0000
 * ---------------------------------------------------------------------------- */
_start:
    /* Mask all IRQs immediately: maskirq x0, x0_all1 -> load -1 in t0, maskirq zero, t0 */
    addi t0, zero, -1
    /* maskirq rd=x0, rs1=t0(x5): funct7=0000011, rs2=0, rs1=5, funct3=110, rd=0, op=0001011 */
    .word 0x0602e00b

    /* Jump past the 0x8000_0020 IRQ vector */
    j _reset_continue

/* Pad cleanly to exact 0x8000_0020 (PROGADDR_IRQ) */
.org 0x20

/* ----------------------------------------------------------------------------
 * IRQ Vector @ 0x8000_0020 (Rule R16: level-only, clear source before retirq!)
 *   q0 = saved PC, q1 = pending IRQ bitmask
 * ---------------------------------------------------------------------------- */
_irq_entry:
    /* Save caller-saved registers on IRQ stack frame (64 bytes) */
    /* First stash x1 (ra) and x2 (sp) into PicoRV32 q2/q3? Simpler: save on sp! */
    addi sp, sp, -64
    sw   ra,  0(sp)
    sw   t0,  4(sp)
    sw   t1,  8(sp)
    sw   t2, 12(sp)
    sw   a0, 16(sp)
    sw   a1, 20(sp)
    sw   a2, 24(sp)
    sw   a3, 28(sp)
    sw   a4, 32(sp)
    sw   a5, 36(sp)
    sw   a6, 40(sp)
    sw   a7, 44(sp)
    sw   t3, 48(sp)
    sw   t4, 52(sp)
    sw   t5, 56(sp)
    sw   t6, 60(sp)

    /* Read q1 (pending IRQ bitmask) into a0 (x10):
     * getq rd=a0(10), qs=q1(1): funct7=0000000, rs2=0, rs1=1, funct3=100, rd=10, op=0001011 */
    .word 0x0000c50b

    /* Call C handler: void soc_irq_handler(uint32_t irq_mask) */
    call soc_irq_handler

    /* Restore registers */
    lw   ra,  0(sp)
    lw   t0,  4(sp)
    lw   t1,  8(sp)
    lw   t2, 12(sp)
    lw   a0, 16(sp)
    lw   a1, 20(sp)
    lw   a2, 24(sp)
    lw   a3, 28(sp)
    lw   a4, 32(sp)
    lw   a5, 36(sp)
    lw   a6, 40(sp)
    lw   a7, 44(sp)
    lw   t3, 48(sp)
    lw   t4, 52(sp)
    lw   t5, 56(sp)
    lw   t6, 60(sp)
    addi sp, sp, 64

    /* retirq: funct7=0000010, rs2=0, rs1=0, funct3=000, rd=0, op=0001011 */
    .word 0x0400000b

/* ----------------------------------------------------------------------------
 * Main Reset Continuation: Init stack (0x8000_7FF0), zero .bss, call main()
 * ---------------------------------------------------------------------------- */
_reset_continue:
    la   sp, _stack_top

    /* Zero .bss */
    la   t0, _sbss
    la   t1, _ebss
1:
    bgeu t0, t1, 2f
    sw   zero, 0(t0)
    addi t0, t0, 4
    j    1b
2:
    call main

_halt:
    j    _halt

/* ----------------------------------------------------------------------------
 * uint32_t picorv32_maskirq(uint32_t new_mask)
 * Sets PicoRV32 irq_mask = a0 and returns previous mask in a0.
 * maskirq rd=a0(10), rs1=a0(10): funct7=0000011, rs2=0, rs1=10, funct3=110, rd=10, op=0001011
 * ---------------------------------------------------------------------------- */
picorv32_maskirq:
    .word 0x0605650b
    ret
