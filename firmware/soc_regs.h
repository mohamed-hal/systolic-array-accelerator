/* ============================================================================
 * Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
 * File    : firmware/soc_regs.h
 * Description : Memory-mapped register definitions for Stage 2 + Stage 3 SoC.
 * ============================================================================ */

#ifndef SOC_REGS_H
#define SOC_REGS_H

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* Base Addresses (§6.1 SoC Memory Map) */
#define TRAP_BASE       0x00000000u
#define ACCEL_BASE      0x40000000u
#define SPI0_BASE       0x40010000u
#define PIO_BASE        0x40020000u
#define DMA_BASE        0x40030000u
#define GPIO_BASE       0x40040000u
#define SPI1_BASE       0x40050000u
#define BRAM_BASE       0x80000000u
#define BRAM_OOB_BASE   0x80008000u

/* --------------------------------------------------------------------------
 * Accelerator Registers (0x4000_0000, Stage 1 Frozen M11/M12)
 * -------------------------------------------------------------------------- */
#define ACCEL_CTRL           REG32(ACCEL_BASE + 0x00u)
#define ACCEL_STATUS         REG32(ACCEL_BASE + 0x04u)
#define ACCEL_TILE_CFG       REG32(ACCEL_BASE + 0x08u)
#define ACCEL_PPU_CFG        REG32(ACCEL_BASE + 0x0Cu)
#define ACCEL_QUANT_CFG      REG32(ACCEL_BASE + 0x10u)
#define ACCEL_CYCLE_CNT      REG32(ACCEL_BASE + 0x14u)
#define ACCEL_ACTIVE_CYC_CNT REG32(ACCEL_BASE + 0x18u)
#define ACCEL_TILE_CNT       REG32(ACCEL_BASE + 0x1Cu)

#define ACCEL_CTRL_START      (1u << 0)
#define ACCEL_CTRL_SOFT_RST   (1u << 1)
#define ACCEL_CTRL_DONE_CLEAR (1u << 2)
#define ACCEL_STAT_BUSY       (1u << 0)
#define ACCEL_STAT_DONE       (1u << 1)

/* --------------------------------------------------------------------------
 * SPI Master IP Registers (SPI0 @ 0x4001_0000 LCD, SPI1 @ 0x4005_0000 Aux/TF)
 * -------------------------------------------------------------------------- */
#define SPI_CTRL(base)     REG32((base) + 0x00u)
#define SPI_STATUS(base)   REG32((base) + 0x04u)
#define SPI_CLK_DIV(base)  REG32((base) + 0x08u)
#define SPI_TX_DATA(base)  REG32((base) + 0x0Cu)
#define SPI_RX_DATA(base)  REG32((base) + 0x10u)

#define SPI_CTRL_CS_N      (1u << 0)
#define SPI_CTRL_AUX_DC    (1u << 1)
#define SPI_CTRL_AUX_RST_N (1u << 2)
#define SPI_CTRL_CPOL      (1u << 3)
#define SPI_CTRL_CPHA      (1u << 4)
#define SPI_CTRL_IRQ_EN    (1u << 7)

#define SPI_STAT_RX_VALID  (1u << 0)
#define SPI_STAT_TX_EMPTY  (1u << 1)
#define SPI_STAT_RX_OVR    (1u << 4)
#define SPI_STAT_TX_FULL   (1u << 5)
#define SPI_STAT_BUSY      (1u << 6)

/* --------------------------------------------------------------------------
 * Stage 2 Stream PIO Bridge (0x4002_0000, Errata E3, Rules R13 & R14)
 * -------------------------------------------------------------------------- */
#define PIO_WDATA          REG32(PIO_BASE + 0x00u)
#define PIO_ADATA          REG32(PIO_BASE + 0x04u)
#define PIO_RDATA          REG32(PIO_BASE + 0x08u)
#define PIO_STATUS         REG32(PIO_BASE + 0x0Cu)
#define PIO_BEATS          REG32(PIO_BASE + 0x10u)
#define PIO_WDATA_BIAS     REG32(PIO_BASE + 0x14u)
#define PIO_ADATA_LAST     REG32(PIO_BASE + 0x18u)

#define PIO_STAT_W_READY   (1u << 0)
#define PIO_STAT_A_READY   (1u << 1)
#define PIO_STAT_R_VALID   (1u << 2)

/* --------------------------------------------------------------------------
 * Stage 3 LUT-Only Descriptor Stream DMA (0x4003_0000)
 * -------------------------------------------------------------------------- */
#define DMA_CTRL           REG32(DMA_BASE + 0x00u)
#define DMA_STATUS         REG32(DMA_BASE + 0x04u)
#define DMA_W_BASE         REG32(DMA_BASE + 0x08u)
#define DMA_W_CFG          REG32(DMA_BASE + 0x0Cu)
#define DMA_A_BASE         REG32(DMA_BASE + 0x10u)
#define DMA_A_CFG          REG32(DMA_BASE + 0x14u)
#define DMA_O_BASE         REG32(DMA_BASE + 0x18u)
#define DMA_O_LEN          REG32(DMA_BASE + 0x1Cu)
#define DMA_CYCLES         REG32(DMA_BASE + 0x20u)

#define DMA_CTRL_START      (1u << 0)
#define DMA_CTRL_SOFT_RST   (1u << 1)
#define DMA_CTRL_DONE_CLEAR (1u << 2)
#define DMA_STAT_BUSY       (1u << 0)
#define DMA_STAT_DONE       (1u << 1)

/* --------------------------------------------------------------------------
 * Board GPIO, Cycle Timer & Hardware PMU (DFS + Sparsity Telemetry @ 0x4004_0000)
 * -------------------------------------------------------------------------- */
#define GPIO_LED           REG32(GPIO_BASE + 0x00u)
#define GPIO_BTN           REG32(GPIO_BASE + 0x04u)
#define SYS_TIMER          REG32(GPIO_BASE + 0x08u)
#define GPIO_SCRATCH       REG32(GPIO_BASE + 0x0Cu)
#define PMU_CTRL           REG32(GPIO_BASE + 0x10u)
#define SPARSITY_CNT       REG32(GPIO_BASE + 0x14u)
#define TURBO_CYC_CNT      REG32(GPIO_BASE + 0x18u)
#define UART_DATA          REG32(GPIO_BASE + 0x1Cu)
#define UART_STATUS        REG32(GPIO_BASE + 0x20u)
#define UART_DIV           REG32(GPIO_BASE + 0x24u)

#define PMU_DFS_AUTO       0x0u
#define PMU_DFS_TURBO      0x1u
#define PMU_DFS_ECO        0x2u
#define PMU_CTRL_CLR_CNT   (1u << 2)
#define PMU_STAT_TURBO     (1u << 8)
#define PMU_STAT_BUSY      (1u << 9)
#define UART_STAT_RX_VALID (1u << 0)
#define UART_STAT_TX_BUSY  (1u << 1)
#define UART_DATA_RX_VALID (1u << 8)

/* PicoRV32 custom IRQ mask helper (implemented in start.S) */
extern uint32_t picorv32_maskirq(uint32_t new_mask);

#endif /* SOC_REGS_H */
