// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : tang_primer_25k_soc_top
// Author       : Team Spec2Signoff (Stage 2 & Stage 3 Tang Primer 25K Board Top)
// Created      : 2026-12-18
// Description  : Board-level wrapper for the complete open-source PicoRV32
//                RISC-V SoC (Stage 2 + Stage 3 DMA) targeting the exact
//                Sipeed Tang Primer 25K Dock + 3-PMOD hardware setup:
//                  - Top PMOD Slot    : 0.96" ST7735S IPS LCD (SPI0 @ 0x4001_0000)
//                  - Middle PMOD Slot : PMOD-LEDx8 (Active-Low, GPIO @ 0x4004_0000)
//                  - Bottom PMOD Slot : PMOD-BTN 4+4 (Active-Low, GPIO @ 0x4004_0000)
//                  - Dock S1 (H11)    : Full SoC Reset
//                  - Dock S2 (H10)    : Re-Run Benchmark / Inference (GPIO bit 8)
// Clock Domain : i_clk (50 MHz crystal oscillator on pin E2)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module tang_primer_25k_soc_top #(
    parameter         INIT_FILE_B0  = "../firmware/fw_b0.hex",
    parameter         INIT_FILE_B1  = "../firmware/fw_b1.hex",
    parameter         INIT_FILE_B2  = "../firmware/fw_b2.hex",
    parameter         INIT_FILE_B3  = "../firmware/fw_b3.hex",
    parameter integer PLL_IDIV_SEL  = 1,
    parameter integer PLL_MDIV_SEL  = 26,
    parameter integer PLL_ODIV0_SEL = 6
) (
    input  wire       i_clk,
    input  wire       i_btn_rst,
    input  wire       i_btn_rerun,

    // Onboard Dock Core Status LEDs (E8, D7)
    output wire       o_led_ready,
    output wire       o_led_done,

    // Bottom PMOD Slot: Sipeed PMOD-BTN 4+4 (Active-Low)
    input  wire [3:0] i_pmod_btn_n,
    input  wire [3:0] i_pmod_alt_n,

    // Middle PMOD Slot: Sipeed PMOD-LEDx8 (Active-Low)
    output wire [7:0] o_pmod_led_n,

    // Top PMOD Slot: Sipeed 0.96" ST7735S IPS LCD PMOD (driven by SPI0)
    output wire       o_lcd_cs_n,
    output wire       o_lcd_mosi,
    output wire       o_lcd_dc,
    output wire       o_lcd_sclk,
    output wire       o_lcd_rst_n,

    // Onboard BL616 USB-C UART Bridge (Pins B3 RX / C3 TX - 0 PMODs used!)
    input  wire       i_uart_rx,
    output wire       o_uart_tx
);

    wire        w_clk_soc;
    wire        w_pll_lock;
    wire        w_turbo_req;
    wire        w_arst_n;
    wire [8:0]  w_btn_active_hi;
    wire [7:0]  w_pmod_led_hi;
    wire        w_cpu_trap;
    wire [31:0] w_scratch_unused;

    // SPI1 (TF Card / Aux) internal loopback-safe wires when not pinned out
    wire        w_spi1_sclk_unused;
    wire        w_spi1_mosi_unused;
    wire        w_spi1_cs_n_unused;
    wire        w_spi1_dc_unused;
    wire        w_spi1_rst_n_unused;

    // On-chip GW5A PLLA + Glitch-Free DCS: 50 MHz Eco <-> 216.667 MHz Turbo DFS!
    soc_pll_gw5a #(
        .IDIV_SEL  (PLL_IDIV_SEL),
        .MDIV_SEL  (PLL_MDIV_SEL),
        .ODIV0_SEL (PLL_ODIV0_SEL),
        .ODIV1_SEL (26)
    ) u_pll (
        .i_clk_50m   (i_clk),
        .i_turbo_req (w_turbo_req),
        .o_clk_soc   (w_clk_soc),
        .o_pll_lock  (w_pll_lock)
    );

    // Dock S1 is active-high push-button; hold SoC in reset until PLLA locks
    assign w_arst_n        = (~i_btn_rst) & w_pll_lock;
    assign w_btn_active_hi = {i_btn_rerun, ~i_pmod_alt_n, ~i_pmod_btn_n};

    // PMOD-LEDx8 is active-low; show CPU trap on LED[1] if ever triggered
    assign o_pmod_led_n    = ~(w_pmod_led_hi | {6'd0, w_cpu_trap, 1'b0});

    soc_top #(
        .INIT_FILE_B0 (INIT_FILE_B0),
        .INIT_FILE_B1 (INIT_FILE_B1),
        .INIT_FILE_B2 (INIT_FILE_B2),
        .INIT_FILE_B3 (INIT_FILE_B3)
    ) u_soc (
        .i_clk            (w_clk_soc),
        .i_arst_n         (w_arst_n),

        .o_spi0_sclk      (o_lcd_sclk),
        .o_spi0_mosi      (o_lcd_mosi),
        .i_spi0_miso      (1'b0),
        .o_spi0_cs_n      (o_lcd_cs_n),
        .o_spi0_aux_dc    (o_lcd_dc),
        .o_spi0_aux_rst_n (o_lcd_rst_n),

        .o_spi1_sclk      (w_spi1_sclk_unused),
        .o_spi1_mosi      (w_spi1_mosi_unused),
        .i_spi1_miso      (w_spi1_mosi_unused),
        .o_spi1_cs_n      (w_spi1_cs_n_unused),
        .o_spi1_aux_dc    (w_spi1_dc_unused),
        .o_spi1_aux_rst_n (w_spi1_rst_n_unused),

        .i_btn_raw        (w_btn_active_hi),
        .i_uart_rx        (i_uart_rx),
        .o_uart_tx        (o_uart_tx),
        .o_pmod_led       (w_pmod_led_hi),
        .o_led_ready      (o_led_ready),
        .o_led_done       (o_led_done),

        .o_cpu_trap       (w_cpu_trap),
        .o_gpio_scratch   (w_scratch_unused),
        .o_turbo_req      (w_turbo_req)
    );

    wire w_unused_sink;
    assign w_unused_sink = w_spi1_sclk_unused
                         ^ w_spi1_cs_n_unused
                         ^ w_spi1_dc_unused
                         ^ w_spi1_rst_n_unused
                         ^ (^w_scratch_unused);

endmodule

`default_nettype wire
