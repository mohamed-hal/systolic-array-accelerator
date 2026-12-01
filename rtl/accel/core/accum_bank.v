// ============================================================================
// Project      : [PROJECT_NAME]
// Module       : accum_bank
// Author       : Member 3
// Created      : [YYYY-MM-DD]
// Description  : K-tiling accumulator and bias adder (Module 5). Accumulates
//                per-lane partial sums in acc_mem and sends the final sum
//                (plus valid/tlast) to the PPU through registered outputs.
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

// ----------------------------------------------------------------------------
// Design Notes (original author comments)
// Spec refs: Part I Module 5, Part II R1 (datapath_en), R9/R10 (tlast).
//
//  * Single advance enable: i_datapath_en. When 0, EVERY register holds
//    (r_acc_mem, o_ppu_data_out, o_ppu_valid_out, o_ppu_tlast_out) -> zero loss.
//  * r_acc_mem has COMBINATIONAL read (no read register) so that
//    base + deskew_in resolves in the same active cycle (keeps 2N-1 alignment).
//  * Outputs are REGISTERED. o_ppu_tlast_out is registered together with
//    o_ppu_valid_out (R10.2) -> they rise in the same cycle.
//  * Depth of r_acc_mem = MAX_TILE_ROWS, independent of TK.
//  * Lane adders are separate N x ACC_W adders (no carry between lanes).
//
//  Per-cycle behaviour when i_datapath_en && i_valid_in:
//    base = i_is_first_k ? (i_bias_en ? i_bias_in : 0) : r_acc_mem[i_row_idx]
//    sum  = base + i_deskew_in                    (per lane, wraps at ACC_W)
//    i_is_last_k = 0 : r_acc_mem[i_row_idx] <= sum;  o_ppu_valid_out <= 0
//    i_is_last_k = 1 : o_ppu_data_out       <= sum;  o_ppu_valid_out <= 1
//                      o_ppu_tlast_out      <= i_tlast_in
//  (first=1,last=1 is the TK=1 case: bias + deskew goes straight out.)
//  When i_datapath_en && !i_valid_in: r_acc_mem unchanged, valid/tlast
//  outputs <= 0.
// ----------------------------------------------------------------------------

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

    // Data Interfaces
    input  wire [ROW_ADDR_W-1:0] i_row_idx,
    input  wire [N*ACC_W-1:0]    i_deskew_in,
    input  wire [N*ACC_W-1:0]    i_bias_in,
    output reg  [N*ACC_W-1:0]    o_ppu_data_out
);

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------

    reg  [N*ACC_W-1:0] r_acc_mem [0:MAX_TILE_ROWS-1];

    // Combinational read and base mux
    wire [N*ACC_W-1:0] w_mem_rd;
    wire [N*ACC_W-1:0] w_first_base;
    wire [N*ACC_W-1:0] w_base;

    // Lane adder outputs
    wire [N*ACC_W-1:0] w_sum;

    // Generate loop variable
    genvar             k;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------

    // Combinational read of accumulator memory and base-value selection
    assign w_mem_rd     = r_acc_mem[i_row_idx];
    assign w_first_base = i_bias_en ? i_bias_in : {(N*ACC_W){1'b0}};
    assign w_base       = i_is_first_k ? w_first_base : w_mem_rd;

    // ------------------------------------------------------------------------
    // Sequential Logic
    // ------------------------------------------------------------------------

    // Accumulator memory write and registered PPU outputs (synchronous reset).
    // All state holds when i_datapath_en is low.
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            o_ppu_valid_out <= 1'b0;
            o_ppu_tlast_out <= 1'b0;
            o_ppu_data_out  <= {(N*ACC_W){1'b0}};
        end else if (i_datapath_en) begin
            o_ppu_valid_out <= i_valid_in && i_is_last_k;
            o_ppu_tlast_out <= i_valid_in && i_is_last_k && i_tlast_in;
            if (i_valid_in) begin
                if (i_is_last_k) o_ppu_data_out        <= w_sum;
                else             r_acc_mem[i_row_idx]  <= w_sum;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Generate Blocks
    // ------------------------------------------------------------------------

    // N independent lane adders (no inter-lane carry)
    generate
        for (k = 0; k < N; k = k + 1) begin : gen_lane
            assign w_sum[k*ACC_W +: ACC_W] =
                   w_base[k*ACC_W +: ACC_W] + i_deskew_in[k*ACC_W +: ACC_W];
        end
    endgenerate

endmodule
`default_nettype wire