// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_axil_decoder
// Author       : Team Spec2Signoff (Stage 2 & Stage 3 SoC Integration)
// Created      : 2026-12-18
// Description  : 1-to-8 AXI4-Lite Address Decoder & Response Router (§6.2).
//                Compares addr[31:16] independently on AW and AR channels and
//                registers active slave select (r_wr_sel / r_rd_sel) so B/R
//                responses route safely even if master changes address lines.
//
// Slave Select Map (addr[31:16]):
//   0 : 16'h4000 -> systolic_accelerator_top (Stage 1 M12)
//   1 : 16'h4001 -> axi_lite_spi_master #0   (Stage 1 M16, LCD SPI)
//   2 : 16'h4002 -> soc_stream_pio           (Stage 2 CPU-to-Stream PIO)
//   3 : 16'h4003 -> soc_stream_dma           (Stage 3 LUT-Only Stream DMA)
//   4 : 16'h4004 -> soc_gpio_axil            (Board LEDs / Buttons / Timer)
//   5 : 16'h4005 -> axi_lite_spi_master #1   (Stage 2 Dual-SPI #2, TF Card)
//   6 : 16'h8000 -> soc_bram_axil            (32 KB Unified ITCM/DTCM)
//   7 : default  -> soc_axil_default_slave   (0x0000_xxxx Trap + Unmapped -> SLVERR)
//
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_axil_decoder #(
    parameter integer NUM_SLAVES = 8
) (
    input  wire                   i_clk,
    input  wire                   i_rst_n,

    // Master Interface (from picorv32_axi)
    input  wire [31:0]            i_m_awaddr,
    input  wire                   i_m_awvalid,
    output wire                   o_m_awready,
    input  wire [31:0]            i_m_wdata,
    input  wire [3:0]             i_m_wstrb,
    input  wire                   i_m_wvalid,
    output wire                   o_m_wready,
    output wire [1:0]             o_m_bresp,
    output wire                   o_m_bvalid,
    input  wire                   i_m_bready,
    input  wire [31:0]            i_m_araddr,
    input  wire                   i_m_arvalid,
    output wire                   o_m_arready,
    output wire [31:0]            o_m_rdata,
    output wire [1:0]             o_m_rresp,
    output wire                   o_m_rvalid,
    input  wire                   i_m_rready,

    // Broadcasted Address/Data to Slaves
    output wire [31:0]            o_s_awaddr,
    output wire [31:0]            o_s_wdata,
    output wire [3:0]             o_s_wstrb,
    output wire [31:0]            o_s_araddr,

    // Per-Slave Handshake & Response Buses
    output wire [NUM_SLAVES-1:0]  o_s_awvalid,
    input  wire [NUM_SLAVES-1:0]  i_s_awready,
    output wire [NUM_SLAVES-1:0]  o_s_wvalid,
    input  wire [NUM_SLAVES-1:0]  i_s_wready,
    input  wire [NUM_SLAVES-1:0]  i_s_bvalid,
    input  wire [NUM_SLAVES*2-1:0] i_s_bresp,
    output wire [NUM_SLAVES-1:0]  o_s_bready,

    output wire [NUM_SLAVES-1:0]  o_s_arvalid,
    input  wire [NUM_SLAVES-1:0]  i_s_arready,
    input  wire [NUM_SLAVES-1:0]  i_s_rvalid,
    input  wire [NUM_SLAVES*32-1:0] i_s_rdata,
    input  wire [NUM_SLAVES*2-1:0]  i_s_rresp,
    output wire [NUM_SLAVES-1:0]  o_s_rready
);

    localparam [2:0] SLV_ACCEL   = 3'd0;
    localparam [2:0] SLV_SPI0    = 3'd1;
    localparam [2:0] SLV_PIO     = 3'd2;
    localparam [2:0] SLV_DMA     = 3'd3;
    localparam [2:0] SLV_GPIO    = 3'd4;
    localparam [2:0] SLV_SPI1    = 3'd5;
    localparam [2:0] SLV_BRAM    = 3'd6;
    localparam [2:0] SLV_DEFAULT = 3'd7;

    // ------------------------------------------------------------------------
    // Combinational Address Decode (addr[31:16])
    // ------------------------------------------------------------------------
    function [2:0] f_decode_addr;
        input [15:0] hi;
        begin
            case (hi)
                16'h4000: f_decode_addr = SLV_ACCEL;
                16'h4001: f_decode_addr = SLV_SPI0;
                16'h4002: f_decode_addr = SLV_PIO;
                16'h4003: f_decode_addr = SLV_DMA;
                16'h4004: f_decode_addr = SLV_GPIO;
                16'h4005: f_decode_addr = SLV_SPI1;
                16'h8000: f_decode_addr = SLV_BRAM;
                default:  f_decode_addr = SLV_DEFAULT;
            endcase
        end
    endfunction

    wire [2:0] w_aw_sel_comb;
    wire [2:0] w_ar_sel_comb;
    assign w_aw_sel_comb = f_decode_addr(i_m_awaddr[31:16]);
    assign w_ar_sel_comb = f_decode_addr(i_m_araddr[31:16]);

    // ------------------------------------------------------------------------
    // Write Transaction Tracker (Supports simultaneous & split AW/W safely)
    // ------------------------------------------------------------------------
    reg       r_wr_busy;
    reg       r_aw_done;
    reg       r_w_done;
    reg [2:0] r_wr_sel;

    wire [2:0] w_wr_sel_eff;
    wire       w_can_aw;
    wire       w_can_w;
    wire       w_aw_hs;
    wire       w_w_hs;
    wire       w_b_hs;

    assign w_wr_sel_eff = r_wr_busy ? r_wr_sel : w_aw_sel_comb;
    assign w_can_aw     = ~r_aw_done;
    assign w_can_w      = ~r_w_done & (r_wr_busy | i_m_awvalid);

    assign o_s_awaddr   = i_m_awaddr;
    assign o_s_wdata    = i_m_wdata;
    assign o_s_wstrb    = i_m_wstrb;
    assign o_s_araddr   = i_m_araddr;

    assign o_m_awready  = w_can_aw & i_s_awready[w_wr_sel_eff];
    assign o_m_wready   = w_can_w  & i_s_wready[w_wr_sel_eff];
    assign w_aw_hs      = i_m_awvalid & o_m_awready;
    assign w_w_hs       = i_m_wvalid  & o_m_wready;

    assign o_m_bvalid   = r_wr_busy & i_s_bvalid[r_wr_sel];
    assign o_m_bresp    = i_s_bresp[r_wr_sel*2 +: 2];
    assign w_b_hs       = o_m_bvalid & i_m_bready;

    // ------------------------------------------------------------------------
    // Read Transaction Tracker
    // ------------------------------------------------------------------------
    reg       r_rd_busy;
    reg [2:0] r_rd_sel;

    wire      w_ar_hs;
    wire      w_r_hs;

    assign o_m_arready = ~r_rd_busy & i_s_arready[w_ar_sel_comb];
    assign w_ar_hs     = i_m_arvalid & o_m_arready;

    assign o_m_rvalid  = r_rd_busy & i_s_rvalid[r_rd_sel];
    assign o_m_rdata   = i_s_rdata[r_rd_sel*32 +: 32];
    assign o_m_rresp   = i_s_rresp[r_rd_sel*2  +: 2];
    assign w_r_hs      = o_m_rvalid & i_m_rready;

    // ------------------------------------------------------------------------
    // Per-Slave Demux Steering
    // ------------------------------------------------------------------------
    genvar s;
    generate
        for (s = 0; s < NUM_SLAVES; s = s + 1) begin : gen_slv
            assign o_s_awvalid[s] = i_m_awvalid & w_can_aw & (w_wr_sel_eff == s[2:0]);
            assign o_s_wvalid[s]  = i_m_wvalid  & w_can_w  & (w_wr_sel_eff == s[2:0]);
            assign o_s_bready[s]  = i_m_bready  & r_wr_busy & (r_wr_sel == s[2:0]);

            assign o_s_arvalid[s] = i_m_arvalid & ~r_rd_busy & (w_ar_sel_comb == s[2:0]);
            assign o_s_rready[s]  = i_m_rready  & r_rd_busy  & (r_rd_sel == s[2:0]);
        end
    endgenerate

    // ------------------------------------------------------------------------
    // State Update
    // ------------------------------------------------------------------------
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_wr_busy <= 1'b0;
            r_aw_done <= 1'b0;
            r_w_done  <= 1'b0;
            r_wr_sel  <= SLV_DEFAULT;
            r_rd_busy <= 1'b0;
            r_rd_sel  <= SLV_DEFAULT;
        end else begin
            // Write channel state
            if (w_b_hs) begin
                r_wr_busy <= 1'b0;
                r_aw_done <= 1'b0;
                r_w_done  <= 1'b0;
            end else begin
                if (!r_wr_busy && (w_aw_hs || w_w_hs)) begin
                    r_wr_busy <= 1'b1;
                    r_wr_sel  <= w_aw_sel_comb;
                end
                if (w_aw_hs) begin
                    r_aw_done <= 1'b1;
                end
                if (w_w_hs) begin
                    r_w_done <= 1'b1;
                end
            end

            // Read channel state
            if (w_r_hs) begin
                r_rd_busy <= 1'b0;
            end else if (w_ar_hs) begin
                r_rd_busy <= 1'b1;
                r_rd_sel  <= w_ar_sel_comb;
            end
        end
    end

endmodule

`default_nettype wire
