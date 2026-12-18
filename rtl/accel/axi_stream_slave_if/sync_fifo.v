// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : sync_fifo
// Author       : Member 2 (RTL - Ingress & Skew/Deskew)
// Created      : 2026-11-29
// Description  : Parameterized synchronous FWFT FIFO with registered full
//                flag and synchronous flush, used for AXI4-Stream ingress
//                skid buffering on activation and weight/bias channels.
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n) & synchronous flush (i_flush)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module sync_fifo #(
    parameter integer DATA_W = 32,
    parameter integer DEPTH  = 2
) (
    // Clocks and Resets
    input  wire              i_clk,
    input  wire              i_rst_n,
    input  wire              i_flush,

    // Control / Handshake
    input  wire              i_wr_en,
    input  wire              i_rd_en,
    output reg               o_full,
    output reg               o_empty,

    // Data Inputs
    input  wire [DATA_W-1:0] i_wr_data,

    // Data Outputs
    output wire [DATA_W-1:0] o_rd_data
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer PTR_W      = (DEPTH > 1) ? $clog2(DEPTH) : 1;
localparam integer OCC_W      = $clog2(DEPTH + 1);
localparam integer PTR_LAST_I = DEPTH - 1;
localparam integer ONE_I      = 1;

localparam [PTR_W-1:0] PTR_ZERO = {PTR_W{1'b0}};
localparam [PTR_W-1:0] PTR_ONE  = ONE_I[PTR_W-1:0];
localparam [PTR_W-1:0] PTR_LAST = PTR_LAST_I[PTR_W-1:0];
localparam [OCC_W-1:0] OCC_ZERO = {OCC_W{1'b0}};
localparam [OCC_W-1:0] OCC_ONE  = ONE_I[OCC_W-1:0];
localparam [OCC_W-1:0] OCC_FULL = DEPTH[OCC_W-1:0];

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// FIFO Storage & Pointers
reg  [DATA_W-1:0] r_mem      [0:DEPTH-1];
reg  [PTR_W-1:0]  r_wr_ptr;
reg  [PTR_W-1:0]  r_rd_ptr;
reg  [OCC_W-1:0]  r_occ;

// Handshake & Next Occupancy Wires
wire              w_push;
wire              w_pop;
wire [OCC_W-1:0]  w_occ_next;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Combinational FWFT head readout and next occupancy (o_empty is registered)
assign o_rd_data  = r_mem[r_rd_ptr];
assign w_push     = i_wr_en && !o_full;
assign w_pop      = i_rd_en && !o_empty;
assign w_occ_next = (w_push && !w_pop) ? (r_occ + OCC_ONE) :
                    (!w_push && w_pop) ? (r_occ - OCC_ONE) :
                                         r_occ;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Non-reset FIFO data storage (o_empty prevents reading uninitialized slots)
always @(posedge i_clk) begin
    if (w_push) begin
        r_mem[r_wr_ptr] <= i_wr_data;
    end
end

// Synchronous circular FIFO pointers and registered full/empty flags
always @(posedge i_clk) begin
    if (!i_rst_n || i_flush) begin
        r_wr_ptr <= PTR_ZERO;
        r_rd_ptr <= PTR_ZERO;
        r_occ    <= OCC_ZERO;
        o_full   <= 1'b0;
        o_empty  <= 1'b1;
    end else begin
        if (w_push) begin
            r_wr_ptr <= (r_wr_ptr == PTR_LAST) ? PTR_ZERO : (r_wr_ptr + PTR_ONE);
        end
        if (w_pop) begin
            r_rd_ptr <= (r_rd_ptr == PTR_LAST) ? PTR_ZERO : (r_rd_ptr + PTR_ONE);
        end
        r_occ   <= w_occ_next;
        o_full  <= (w_occ_next == OCC_FULL);
        o_empty <= (w_occ_next == OCC_ZERO);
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
