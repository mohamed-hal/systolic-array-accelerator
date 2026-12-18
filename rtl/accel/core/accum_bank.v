// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : accum_bank
// Author       : Mohamed Hal - Member 3 (RTL - K-Tiling Accum & Accel Top)
// Created      : 2026-12-01
// Description  : K-tiling accumulator and bias adder (Module 5). Accumulates
//                per-lane partial sums in r_acc_mem (combinational read) and
//                sends final sum plus valid/tlast to PPU via registered outputs.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n) & safe clear (i_soft_rst)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module accum_bank #(
    parameter integer N             = 4,
    parameter integer ACC_W         = 32,
    parameter integer MAX_TILE_ROWS = 16,
    parameter integer ROW_ADDR_W    = $clog2(MAX_TILE_ROWS)
) (
    // Clocks and Resets
    input  wire                  i_clk,
    input  wire                  i_rst_n,
    input  wire                  i_soft_rst,

    // Control / Handshake
    input  wire                  i_datapath_en,
    input  wire                  i_valid_in,
    input  wire                  i_tlast_in,
    input  wire                  i_is_first_k,
    input  wire                  i_is_last_k,
    input  wire                  i_bias_en,
    output reg                   o_ppu_valid_out,
    output reg                   o_ppu_tlast_out,

    // Data Inputs
    input  wire [ROW_ADDR_W-1:0] i_row_idx,
    input  wire [N*ACC_W-1:0]    i_deskew_in,
    input  wire [N*ACC_W-1:0]    i_bias_in,

    // Data Outputs
    output reg  [N*ACC_W-1:0]    o_ppu_data_out
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
// None (all parameters declared in ANSI module header)

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Accumulator Memory (combinational read, depth MAX_TILE_ROWS, indep of TK)
// Synthesis hint: keep 16x128b (256 B) in registers instead of wasting
// 8x 18-Kb BSRAMs (~21.2 mW dynamic power & 8 BSRAMs saved on GW5A-LV25).
(* syn_ramstyle = "registers" *)
reg  [N*ACC_W-1:0] r_acc_mem    [0:MAX_TILE_ROWS-1];

// Combinational Read and Base MUX Wires
wire [N*ACC_W-1:0] w_mem_rd;
wire [N*ACC_W-1:0] w_first_base;
wire [N*ACC_W-1:0] w_base;

// Lane Adder Outputs
wire [N*ACC_W-1:0] w_sum;

// Loop & Generate Indices
genvar             k;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Combinational read of r_acc_mem so base + deskew_in completes in the same
// active cycle, preserving 2*N - 1 alignment.
assign w_mem_rd     = r_acc_mem[i_row_idx];
assign w_first_base = i_bias_en ? i_bias_in : {(N * ACC_W){1'b0}};
assign w_base       = i_is_first_k ? w_first_base : w_mem_rd;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Separate non-reset write block for r_acc_mem so Gowin Synthesis infers
// compact 16-deep Distributed SSRAM (saving 8 BSRAMs, ~2,048 FFs, and ~20 mW)
// instead of 8x 18-Kb BSRAMs or 2,048 resettable flip-flops.
// Safe by construction: i_is_first_k == 1 always overwrites r_acc_mem[row]
// from w_first_base before any subsequent k-tile reads r_acc_mem[row].
always @(posedge i_clk) begin
    if (i_datapath_en && i_valid_in && !i_is_last_k) begin
        r_acc_mem[i_row_idx] <= w_sum;
    end
end

// Registered PPU valid/tlast control with sync reset / soft_rst (R17.1)
always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        o_ppu_valid_out <= 1'b0;
        o_ppu_tlast_out <= 1'b0;
    end else if (i_datapath_en) begin
        o_ppu_valid_out <= i_valid_in && i_is_last_k;
        o_ppu_tlast_out <= i_valid_in && i_is_last_k && i_tlast_in;
    end
end

// Non-reset PPU output data register (safe: downstream PPU qualifies data with
// o_ppu_valid_out; cuts 128 FFs off reset/CE critical path)
always @(posedge i_clk) begin
    if (i_datapath_en && i_valid_in && i_is_last_k) begin
        o_ppu_data_out <= w_sum;
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// N independent ACC_W-bit lane adders (no carry propagation between lanes)
generate
    for (k = 0; k < N; k = k + 1) begin : gen_lane
        assign w_sum[k*ACC_W +: ACC_W] =
               w_base[k*ACC_W +: ACC_W] + i_deskew_in[k*ACC_W +: ACC_W];
    end
endgenerate

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
