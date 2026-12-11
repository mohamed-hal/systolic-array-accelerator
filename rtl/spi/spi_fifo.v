// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : spi_fifo
// Author       : Member 7 (RTL - SPI FIFOs, Regs, Top & BFM)
// Created      : 2026-12-06
// Description  : Standalone parameterized synchronous FWFT FIFO (Module 14,
//                default depth 8) instantiated twice inside axi_lite_spi_master
//                for TX and RX buffering with overflow/underflow protection.
// Clock Domain : i_clk (50 MHz)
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
module spi_fifo #(
    parameter integer DATA_W = 8,
    parameter integer DEPTH  = 8,
    parameter integer PTR_W  = $clog2(DEPTH)
) (
    // Clocks and Resets
    input  wire              i_clk,
    input  wire              i_rst_n,
    input  wire              i_flush,

    // Control / Handshake
    input  wire              i_wr_en,
    input  wire              i_rd_en,
    output wire              o_full,
    output wire              o_empty,

    // Data Inputs
    input  wire [DATA_W-1:0] i_wr_data,

    // Data Outputs
    output wire [DATA_W-1:0] o_rd_data,

    // Status Outputs
    output reg  [PTR_W:0]    o_count
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer     LAST_PTR_INT = DEPTH - 1;
localparam integer     ONE_INT      = 1;
localparam [PTR_W-1:0] LAST_PTR     = LAST_PTR_INT[PTR_W-1:0];
localparam [PTR_W-1:0] ZERO_PTR     = {PTR_W{1'b0}};
localparam [PTR_W-1:0] ONE_PTR      = ONE_INT[PTR_W-1:0];
localparam [PTR_W:0]   DEPTH_CNT    = DEPTH[PTR_W:0];
localparam [PTR_W:0]   ZERO_CNT     = {(PTR_W+1){1'b0}};
localparam [PTR_W:0]   ONE_CNT      = ONE_INT[PTR_W:0];

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Circular Storage & Pointer Registers
reg  [DATA_W-1:0] r_mem        [0:DEPTH-1];
reg  [PTR_W-1:0]  r_wr_ptr;
reg  [PTR_W-1:0]  r_rd_ptr;

// Guarded Push/Pop & Next-Pointer Wires
wire              w_do_pop;
wire              w_do_push;
wire [PTR_W-1:0]  w_wr_ptr_next;
wire [PTR_W-1:0]  w_rd_ptr_next;

// Loop Iterator
integer           idx;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Status flags and combinational FWFT head readout
assign o_full        = (o_count == DEPTH_CNT);
assign o_empty       = (o_count == ZERO_CNT);
assign o_rd_data     = r_mem[r_rd_ptr];

// Overflow/underflow guarded strobes supporting simultaneous push + pop
assign w_do_pop      = i_rd_en && !o_empty;
assign w_do_push     = i_wr_en && (!o_full || w_do_pop);
assign w_wr_ptr_next = (r_wr_ptr == LAST_PTR) ? ZERO_PTR : (r_wr_ptr + ONE_PTR);
assign w_rd_ptr_next = (r_rd_ptr == LAST_PTR) ? ZERO_PTR : (r_rd_ptr + ONE_PTR);

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Synchronous circular FIFO storage, pointers, and occupancy counter
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        r_wr_ptr <= ZERO_PTR;
        r_rd_ptr <= ZERO_PTR;
        o_count  <= ZERO_CNT;
        for (idx = 0; idx < DEPTH; idx = idx + 1) begin
            r_mem[idx] <= {DATA_W{1'b0}};
        end
    end else if (i_flush) begin
        r_wr_ptr <= ZERO_PTR;
        r_rd_ptr <= ZERO_PTR;
        o_count  <= ZERO_CNT;
    end else begin
        if (w_do_push) begin
            r_mem[r_wr_ptr] <= i_wr_data;
            r_wr_ptr        <= w_wr_ptr_next;
        end
        if (w_do_pop) begin
            r_rd_ptr <= w_rd_ptr_next;
        end
        case ({w_do_push, w_do_pop})
            2'b10   : o_count <= o_count + ONE_CNT;
            2'b01   : o_count <= o_count - ONE_CNT;
            default : o_count <= o_count;
        endcase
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
