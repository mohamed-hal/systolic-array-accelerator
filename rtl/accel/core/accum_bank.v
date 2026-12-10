// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : accum_bank
// Author       : Mohamed Hal - Member 3 (RTL - K-Tiling Accum & Accel Top)
// Created      : 2026-12-01
// Description  : K-tiling accumulator and bias adder (Module 5). Accumulates
//                per-lane partial sums in r_acc_mem (combinational read) and
//                sends final sum plus valid/tlast to PPU via registered outputs.
// Clock Domain : i_clk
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
module accum_bank #(
    parameter integer N             = 4,
    parameter integer ACC_W         = 32,
    parameter integer MAX_TILE_ROWS = 16,
    parameter integer ROW_ADDR_W    = $clog2(MAX_TILE_ROWS)
) (
    // Clocks and Resets
    input  wire                  i_clk,
    input  wire                  i_rst_n,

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
    reg  [N*ACC_W-1:0] r_acc_mem [0:MAX_TILE_ROWS-1];

    // Combinational Read and Base MUX Wires
    wire [N*ACC_W-1:0] w_mem_rd;
    wire [N*ACC_W-1:0] w_first_base;
    wire [N*ACC_W-1:0] w_base;

    // Lane Adder Outputs
    wire [N*ACC_W-1:0] w_sum;

    // Generate Loop Variable
    genvar             k;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // Combinational read of r_acc_mem (no read register so base + deskew_in
    // resolves in the same active cycle, preserving 2*N - 1 alignment).
    // First-K tile selects i_bias_in (when i_bias_en) or zero; later K-tiles
    // read the partial sum stored in r_acc_mem[i_row_idx].
    assign w_mem_rd     = r_acc_mem[i_row_idx];
    assign w_first_base = i_bias_en ? i_bias_in : {(N * ACC_W){1'b0}};
    assign w_base       = i_is_first_k ? w_first_base : w_mem_rd;

    // ------------------------------------------------------------------------
    // Combinational & Sequential always Blocks
    // ------------------------------------------------------------------------
    // Accumulator memory write and registered PPU outputs (sync active-low rst).
    // Holds all registers when i_datapath_en == 0 (zero-loss stall).
    // When i_datapath_en && i_valid_in:
    //   - i_is_last_k == 0 : r_acc_mem[i_row_idx] <= w_sum; o_ppu_valid_out <= 0
    //   - i_is_last_k == 1 : o_ppu_data_out <= w_sum; o_ppu_valid_out <= 1;
    //                        o_ppu_tlast_out <= i_tlast_in
    // When i_datapath_en && !i_valid_in: r_acc_mem holds; valid/tlast <= 0.
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            o_ppu_valid_out <= 1'b0;
            o_ppu_tlast_out <= 1'b0;
            o_ppu_data_out  <= {(N * ACC_W){1'b0}};
        end else if (i_datapath_en) begin
            o_ppu_valid_out <= i_valid_in && i_is_last_k;
            o_ppu_tlast_out <= i_valid_in && i_is_last_k && i_tlast_in;
            if (i_valid_in) begin
                if (i_is_last_k) begin
                    o_ppu_data_out <= w_sum;
                end else begin
                    r_acc_mem[i_row_idx] <= w_sum;
                end
            end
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
