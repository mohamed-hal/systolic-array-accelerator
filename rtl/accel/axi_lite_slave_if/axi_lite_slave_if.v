// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : axi_lite_slave_if
// Author       : Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Shared reusable AXI4-Lite slave bridge (Module 10) for both
//                accelerator and SPI register files. Independently captures
//                AW/W channels, enforces word alignment, and maps SLVERR.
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
module axi_lite_slave_if #(
    parameter integer AXIL_AW = 6,
    parameter integer AXIL_DW = 32
) (
    // Clocks and Resets
    input  wire                   i_clk,
    input  wire                   i_rst_n,

    // Control / Handshake (AXI4-Lite Channels & Register Strobes)
    input  wire                   i_s_axil_awvalid,
    output wire                   o_s_axil_awready,
    input  wire                   i_s_axil_wvalid,
    output wire                   o_s_axil_wready,
    output reg                    o_s_axil_bvalid,
    input  wire                   i_s_axil_bready,
    input  wire                   i_s_axil_arvalid,
    output wire                   o_s_axil_arready,
    output reg                    o_s_axil_rvalid,
    input  wire                   i_s_axil_rready,
    output wire                   o_reg_wr_en,
    input  wire                   i_reg_wr_err,
    output reg                    o_reg_rd_en,
    input  wire                   i_reg_rd_err,

    // Data Inputs
    input  wire [AXIL_AW-1:0]     i_s_axil_awaddr,
    input  wire [AXIL_DW-1:0]     i_s_axil_wdata,
    input  wire [(AXIL_DW/8)-1:0] i_s_axil_wstrb,
    input  wire [AXIL_AW-1:0]     i_s_axil_araddr,
    input  wire [AXIL_DW-1:0]     i_reg_rd_data,

    // Data Outputs
    output reg  [AXIL_DW-1:0]     o_s_axil_rdata,
    output wire [AXIL_AW-1:0]     o_reg_wr_addr,
    output wire [AXIL_DW-1:0]     o_reg_wr_data,
    output wire [(AXIL_DW/8)-1:0] o_reg_wr_strb,
    output reg  [AXIL_AW-1:0]     o_reg_rd_addr,

    // Status / Error Outputs
    output reg  [1:0]             o_s_axil_bresp,
    output reg  [1:0]             o_s_axil_rresp
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam [1:0] RESP_OKAY   = 2'b00;
localparam [1:0] RESP_SLVERR = 2'b10;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Decoupled Write Address and Data Capture Registers
reg  [AXIL_AW-1:0]     r_awaddr;
reg  [AXIL_DW-1:0]     r_wdata;
reg  [(AXIL_DW/8)-1:0] r_wstrb;
(* syn_maxfan = 16 *) reg r_aw_captured;
(* syn_maxfan = 16 *) reg r_w_captured;

// Read Address Capture Registers
reg  [AXIL_AW-1:0]     r_araddr;
reg                    r_rd_pending;

// Handshake and Commit Wires
wire                   w_aw_handshake;
wire                   w_w_handshake;
wire                   w_write_commit;
wire                   w_ar_handshake;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// AXI4-Lite AW and W decoupled handshake readiness
assign o_s_axil_awready = !r_aw_captured && !o_s_axil_bvalid;
assign o_s_axil_wready  = !r_w_captured  && !o_s_axil_bvalid;
assign w_aw_handshake   = i_s_axil_awvalid && o_s_axil_awready;
assign w_w_handshake    = i_s_axil_wvalid  && o_s_axil_wready;

// Invariant: r_aw_captured && r_w_captured can only both be 1 when !o_s_axil_bvalid
assign w_write_commit = r_aw_captured && r_w_captured;

// Register file write bus (suppresses o_reg_wr_en on unaligned address)
assign o_reg_wr_addr = r_awaddr;
assign o_reg_wr_data = r_wdata;
assign o_reg_wr_strb = r_wstrb;
assign o_reg_wr_en   = w_write_commit && (r_awaddr[1:0] == 2'b00);

// AXI4-Lite AR channel handshake
assign o_s_axil_arready = !r_rd_pending && !o_s_axil_rvalid;
assign w_ar_handshake   = i_s_axil_arvalid && o_s_axil_arready;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Decoupled write address and write data capture
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        r_awaddr      <= {AXIL_AW{1'b0}};
        r_wdata       <= {AXIL_DW{1'b0}};
        r_wstrb       <= {(AXIL_DW/8){1'b0}};
        r_aw_captured <= 1'b0;
        r_w_captured  <= 1'b0;
    end else begin
        if (w_aw_handshake) begin
            r_awaddr      <= i_s_axil_awaddr;
            r_aw_captured <= 1'b1;
        end
        if (w_w_handshake) begin
            r_wdata      <= i_s_axil_wdata;
            r_wstrb      <= i_s_axil_wstrb;
            r_w_captured <= 1'b1;
        end
        if (w_write_commit) begin
            r_aw_captured <= 1'b0;
            r_w_captured  <= 1'b0;
        end
    end
end

// AXI4-Lite write response channel (B)
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        o_s_axil_bvalid <= 1'b0;
        o_s_axil_bresp  <= RESP_OKAY;
    end else if (w_write_commit) begin
        o_s_axil_bresp  <= ((r_awaddr[1:0] != 2'b00) || i_reg_wr_err) ?
                           RESP_SLVERR : RESP_OKAY;
        o_s_axil_bvalid <= 1'b1;
    end else if (o_s_axil_bvalid && i_s_axil_bready) begin
        o_s_axil_bvalid <= 1'b0;
    end
end

// Read address capture and 1-cycle aligned register-file read strobe
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        r_araddr      <= {AXIL_AW{1'b0}};
        o_reg_rd_addr <= {AXIL_AW{1'b0}};
        o_reg_rd_en   <= 1'b0;
        r_rd_pending  <= 1'b0;
    end else begin
        o_reg_rd_en <= 1'b0;
        if (w_ar_handshake) begin
            r_araddr      <= i_s_axil_araddr;
            o_reg_rd_addr <= i_s_axil_araddr;
            o_reg_rd_en   <= (i_s_axil_araddr[1:0] == 2'b00);
            r_rd_pending  <= 1'b1;
        end else if (r_rd_pending) begin
            r_rd_pending <= 1'b0;
        end
    end
end

// AXI4-Lite read data and response channel (R)
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        o_s_axil_rdata  <= {AXIL_DW{1'b0}};
        o_s_axil_rresp  <= RESP_OKAY;
        o_s_axil_rvalid <= 1'b0;
    end else if (r_rd_pending && !o_s_axil_rvalid) begin
        if ((r_araddr[1:0] != 2'b00) || i_reg_rd_err) begin
            o_s_axil_rdata <= {AXIL_DW{1'b0}};
            o_s_axil_rresp <= RESP_SLVERR;
        end else begin
            o_s_axil_rdata <= i_reg_rd_data;
            o_s_axil_rresp <= RESP_OKAY;
        end
        o_s_axil_rvalid <= 1'b1;
    end else if (o_s_axil_rvalid && i_s_axil_rready) begin
        o_s_axil_rvalid <= 1'b0;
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
