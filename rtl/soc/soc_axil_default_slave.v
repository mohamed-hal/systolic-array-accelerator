// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_axil_default_slave
// Author       : Team Spec2Signoff (Stage 2 SoC Integration)
// Created      : 2026-12-18
// Description  : No-hang AXI4-Lite default / trap slave compliant with Rule R15.
//                Decouples AW and W capture so split-cycle handshakes never
//                deadlock picorv32_axi (which has no bus timeout). Returns
//                SLVERR (2'b10) on every write and 32'hDEAD_BEEF + SLVERR on
//                every read.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_axil_default_slave #(
    parameter integer AXIL_DW = 32
) (
    input  wire                i_clk,
    input  wire                i_rst_n,

    // AXI4-Lite Write Address Channel
    input  wire                i_s_axil_awvalid,
    output wire                o_s_axil_awready,

    // AXI4-Lite Write Data Channel
    input  wire                i_s_axil_wvalid,
    output wire                o_s_axil_wready,

    // AXI4-Lite Write Response Channel
    output wire [1:0]          o_s_axil_bresp,
    output wire                o_s_axil_bvalid,
    input  wire                i_s_axil_bready,

    // AXI4-Lite Read Address Channel
    input  wire                i_s_axil_arvalid,
    output wire                o_s_axil_arready,

    // AXI4-Lite Read Data Channel
    output wire [AXIL_DW-1:0]  o_s_axil_rdata,
    output wire [1:0]          o_s_axil_rresp,
    output wire                o_s_axil_rvalid,
    input  wire                i_s_axil_rready
);

    localparam [1:0]          RESP_SLVERR = 2'b10;
    localparam [AXIL_DW-1:0]  TRAP_RDATA  = 32'hDEAD_BEEF;

    reg r_aw_seen;
    reg r_w_seen;
    reg r_bvalid;
    reg r_rvalid;

    wire w_aw_hs;
    wire w_w_hs;
    wire w_wr_complete;
    wire w_ar_hs;

    assign o_s_axil_awready = ~r_aw_seen & ~r_bvalid;
    assign o_s_axil_wready  = ~r_w_seen  & ~r_bvalid;
    assign o_s_axil_arready = ~r_rvalid;

    assign w_aw_hs       = i_s_axil_awvalid & o_s_axil_awready;
    assign w_w_hs        = i_s_axil_wvalid  & o_s_axil_wready;
    assign w_wr_complete = (r_aw_seen | w_aw_hs) & (r_w_seen | w_w_hs);
    assign w_ar_hs       = i_s_axil_arvalid & o_s_axil_arready;

    assign o_s_axil_bvalid = r_bvalid;
    assign o_s_axil_bresp  = RESP_SLVERR;
    assign o_s_axil_rvalid = r_rvalid;
    assign o_s_axil_rdata  = TRAP_RDATA;
    assign o_s_axil_rresp  = RESP_SLVERR;

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_aw_seen <= 1'b0;
            r_w_seen  <= 1'b0;
            r_bvalid  <= 1'b0;
            r_rvalid  <= 1'b0;
        end else begin
            // Write channel (Rule R15: decoupled AW/W capture)
            if (r_bvalid && i_s_axil_bready) begin
                r_bvalid <= 1'b0;
            end

            if (w_wr_complete) begin
                r_aw_seen <= 1'b0;
                r_w_seen  <= 1'b0;
                r_bvalid  <= 1'b1;
            end else begin
                if (w_aw_hs) begin
                    r_aw_seen <= 1'b1;
                end
                if (w_w_hs) begin
                    r_w_seen <= 1'b1;
                end
            end

            // Read channel (Rule R15: 1-cycle registered RVALID + 0xDEAD_BEEF)
            if (r_rvalid && i_s_axil_rready) begin
                r_rvalid <= 1'b0;
            end else if (w_ar_hs) begin
                r_rvalid <= 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
