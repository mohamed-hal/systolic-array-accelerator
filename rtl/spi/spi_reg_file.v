// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : spi_reg_file
// Author       : Member 7 (RTL - SPI FIFOs, Regs, Top & BFM)
// Created      : 2026-12-06
// Description  : SPI MMIO register bank (Module 15, 0x00-0x10). Implements
//                SPI_CTRL, SPI_STATUS, SPI_CLK_DIV, SPI_TX_DATA, SPI_RX_DATA
//                with WSTRB merging, SLVERR validation, and sticky rx_overrun.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module spi_reg_file #(
    parameter integer AXIL_AW = 6,
    parameter integer AXIL_DW = 32,
    parameter integer DIV_W   = 16,
    parameter integer SPI_W   = 8
) (
    // Clocks and Resets
    input  wire                   i_clk,
    input  wire                   i_rst_n,

    // Control / Handshake
    input  wire                   i_reg_wr_en,
    input  wire [(AXIL_DW/8)-1:0] i_reg_wr_strb,
    input  wire                   i_reg_rd_en,
    output reg                    o_reg_wr_err,
    output reg                    o_reg_rd_err,
    input  wire                   i_tx_full,
    input  wire                   i_tx_empty,
    input  wire                   i_rx_full,
    input  wire                   i_rx_empty,
    input  wire                   i_core_busy,
    input  wire                   i_core_rx_done,
    output reg                    o_tx_push,
    output reg                    o_rx_pop,

    // Data Inputs
    input  wire [AXIL_AW-1:0]     i_reg_wr_addr,
    input  wire [AXIL_DW-1:0]     i_reg_wr_data,
    input  wire [AXIL_AW-1:0]     i_reg_rd_addr,
    input  wire [SPI_W-1:0]       i_rx_fifo_data,

    // Data Outputs
    output reg  [AXIL_DW-1:0]     o_reg_rd_data,
    output wire [SPI_W-1:0]       o_tx_push_data,
    output reg  [1:0]             o_cfg_dly,
    output reg  [DIV_W-1:0]       o_cfg_div,

    // Status & Control Pin Outputs
    output reg                    o_cfg_cpol,
    output reg                    o_cfg_cpha,
    output reg                    o_spi_irq_en,
    output reg                    o_rx_overrun,
    output reg                    o_spi_cs_n,
    output reg                    o_aux_dc,
    output reg                    o_aux_rst_n
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam [AXIL_AW-1:0] ADDR_SPI_CTRL    = 6'h00;
localparam [AXIL_AW-1:0] ADDR_SPI_STATUS  = 6'h04;
localparam [AXIL_AW-1:0] ADDR_SPI_CLK_DIV = 6'h08;
localparam [AXIL_AW-1:0] ADDR_SPI_TX_DATA = 6'h0C;
localparam [AXIL_AW-1:0] ADDR_SPI_RX_DATA = 6'h10;

// Default clk_div = 124 (200 kHz @ 50 MHz for SD/TF Card wake-up)
localparam integer       RST_DIV_INT = 124;
localparam [DIV_W-1:0]   RST_CLK_DIV = RST_DIV_INT[DIV_W-1:0];

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Post-WSTRB Prescaler Candidate & Validation Wires
wire [DIV_W-1:0] w_clk_div_next;
wire             w_clk_div_zero;

// Lint sink for unused upper AXI-Lite write data/strobe lanes
/* verilator lint_off UNUSED */
wire             w_unused_axil_bits;
/* verilator lint_on UNUSED */

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
assign w_clk_div_next[7:0] = i_reg_wr_strb[0] ?
                             i_reg_wr_data[7:0] : o_cfg_div[7:0];
assign w_clk_div_next[DIV_W-1:8] = i_reg_wr_strb[1] ?
                                   i_reg_wr_data[DIV_W-1:8] : o_cfg_div[DIV_W-1:8];
assign w_clk_div_zero            = (w_clk_div_next == {DIV_W{1'b0}});
assign o_tx_push_data            = i_reg_wr_data[SPI_W-1:0];
assign w_unused_axil_bits        = &{1'b0, i_reg_wr_data[AXIL_DW-1:DIV_W],
                                     i_reg_wr_strb[(AXIL_DW/8)-1:2]};

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Combinational write validation (SLVERR) and TX FIFO push strobe
always @(*) begin
    o_reg_wr_err = 1'b0;
    o_tx_push    = 1'b0;

    if (i_reg_wr_en) begin
        case (i_reg_wr_addr)
            ADDR_SPI_CTRL : begin
                o_reg_wr_err = 1'b0;
            end
            ADDR_SPI_CLK_DIV : begin
                if (w_clk_div_zero) begin
                    o_reg_wr_err = 1'b1;
                end
            end
            ADDR_SPI_TX_DATA : begin
                if (i_tx_full) begin
                    o_reg_wr_err = 1'b1;
                end else if (i_reg_wr_strb[0]) begin
                    o_tx_push = 1'b1;
                end
            end
            default : begin
                // SPI_STATUS (RO), SPI_RX_DATA (RO), undefined or unaligned
                o_reg_wr_err = 1'b1;
            end
        endcase
    end
end

// Combinational readback mux, SLVERR, and RX FIFO pop strobe
always @(*) begin
    o_reg_rd_data = {AXIL_DW{1'b0}};
    o_reg_rd_err  = 1'b0;
    o_rx_pop      = 1'b0;

    case (i_reg_rd_addr)
        ADDR_SPI_CTRL : begin
            o_reg_rd_data = {
                {(AXIL_DW-8){1'b0}},
                o_spi_irq_en,
                o_cfg_dly,
                o_cfg_cpha,
                o_cfg_cpol,
                o_aux_rst_n,
                o_aux_dc,
                o_spi_cs_n
            };
        end
        ADDR_SPI_STATUS : begin
            o_reg_rd_data = {
                {(AXIL_DW-7){1'b0}},
                (i_core_busy | ~i_tx_empty), // [6] busy
                i_tx_full,                   // [5] tx_full
                o_rx_overrun,                // [4] rx_overrun (sticky)
                2'b00,                       // [3:2] reserved
                i_tx_empty,                  // [1] tx_empty
                ~i_rx_empty                  // [0] rx_valid
            };
        end
        ADDR_SPI_CLK_DIV : begin
            o_reg_rd_data = {{(AXIL_DW-DIV_W){1'b0}}, o_cfg_div};
        end
        ADDR_SPI_RX_DATA : begin
            if (i_rx_empty) begin
                o_reg_rd_data = {AXIL_DW{1'b0}};
                o_reg_rd_err  = i_reg_rd_en;
            end else begin
                o_reg_rd_data = {{(AXIL_DW-SPI_W){1'b0}}, i_rx_fifo_data};
                o_rx_pop      = i_reg_rd_en;
            end
        end
        default : begin
            // SPI_TX_DATA (WO), undefined or unaligned
            o_reg_rd_data = {AXIL_DW{1'b0}};
            o_reg_rd_err  = i_reg_rd_en;
        end
    endcase
end

// Synchronous register storage and sticky rx_overrun flag
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        o_spi_cs_n   <= 1'b1;
        o_aux_dc     <= 1'b0;
        o_aux_rst_n  <= 1'b1;
        o_cfg_cpol   <= 1'b0;
        o_cfg_cpha   <= 1'b0;
        o_cfg_dly    <= 2'b00;
        o_spi_irq_en <= 1'b0;
        o_cfg_div    <= RST_CLK_DIV;
        o_rx_overrun <= 1'b0;
    end else begin
        if (i_reg_wr_en && !o_reg_wr_err) begin
            case (i_reg_wr_addr)
                ADDR_SPI_CTRL : begin
                    if (i_reg_wr_strb[0]) begin
                        o_spi_cs_n   <= i_reg_wr_data[0];
                        o_aux_dc     <= i_reg_wr_data[1];
                        o_aux_rst_n  <= i_reg_wr_data[2];
                        o_cfg_cpol   <= i_reg_wr_data[3];
                        o_cfg_cpha   <= i_reg_wr_data[4];
                        o_cfg_dly    <= i_reg_wr_data[6:5];
                        o_spi_irq_en <= i_reg_wr_data[7];
                    end
                end
                ADDR_SPI_CLK_DIV : begin
                    o_cfg_div <= w_clk_div_next;
                end
                default : begin
                    // SPI_TX_DATA handled via combinational o_tx_push strobe
                end
            endcase
        end

        // Sticky rx_overrun: new overflow takes priority over read-clear
        if (i_core_rx_done && i_rx_full) begin
            o_rx_overrun <= 1'b1;
        end else if (i_reg_rd_en && (i_reg_rd_addr == ADDR_SPI_STATUS)) begin
            o_rx_overrun <= 1'b0;
        end
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// None

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
