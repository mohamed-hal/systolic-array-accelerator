// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : PPU_Stage2
// Author       : Bassam Khodary - Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Stage 2 of a single vector PPU channel. Executes deterministic
//                Round-Half-Up (ties toward +inf), arithmetic right shift,
//                signed output zero-point addition, and signed INT8 clamping.
//                Optimized single-shifter architecture: fuses round bit into
//                zero-point carry-in and uses sign-bit reduction clamping.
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
module PPU_Stage2 #(
    parameter integer DATA_W  = 8,
    parameter integer ACC_W   = 32,
    parameter integer M0_W    = 16,
    parameter integer SHIFT_W = 5
) (
    // Clocks and Resets
    input  wire                         i_clk,
    input  wire                         i_rst_n,
    input  wire                         i_soft_rst,

    // Control / Handshake
    input  wire                         i_datapath_en,

    // Data Inputs
    input  wire signed [ACC_W+M0_W-1:0] i_mul_in,
    input  wire signed [DATA_W-1:0]     i_out_zp,
    input  wire [SHIFT_W-1:0]           i_quant_shift,

    // Data Outputs
    output reg  signed [DATA_W-1:0]     o_dout
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer        MUL_W      = ACC_W + M0_W;
localparam [DATA_W-1:0]   MAX_BITS   = {1'b0, {(DATA_W-1){1'b1}}};
localparam [DATA_W-1:0]   MIN_BITS   = {1'b1, {(DATA_W-1){1'b0}}};
localparam [SHIFT_W-1:0]  SHIFT_ZERO = {SHIFT_W{1'b0}};
localparam [SHIFT_W-1:0]  SHIFT_ONE  = {{(SHIFT_W-1){1'b0}}, 1'b1};

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Optimized Single-Shifter Rounding, Zero-Point & Clamping Wires
wire [SHIFT_W-1:0]      w_round_idx;
wire                    w_round_bit;
wire signed [MUL_W-1:0] w_shifted_val;
wire signed [MUL_W-1:0] w_zp_ext;
wire signed [MUL_W-1:0] w_round_ext;
wire signed [MUL_W-1:0] w_shifted_zp_val;
wire                    w_upper_all_zero;
wire                    w_upper_all_one;
wire                    w_in_range;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Algebraically equivalent Round-Half-Up without a left barrel shifter:
// (x + (1 << (s-1))) >>> s  ==  (x >>> s) + x[s-1]  for all non-overflow x.
assign w_round_idx      = i_quant_shift - SHIFT_ONE;
assign w_round_bit      = (i_quant_shift > SHIFT_ZERO) ? i_mul_in[w_round_idx] : 1'b0;
assign w_shifted_val    = i_mul_in >>> i_quant_shift;
assign w_zp_ext         = $signed({{(MUL_W-DATA_W){i_out_zp[DATA_W-1]}}, i_out_zp});
assign w_round_ext      = $signed({{(MUL_W-1){1'b0}}, w_round_bit});
assign w_shifted_zp_val = w_shifted_val + w_zp_ext + w_round_ext;

// Fast sign-extension range check for [-128, +127]: upper bits [MUL_W-1:DATA_W-1]
// must be all 0s (non-negative in range) or all 1s (negative in range).
assign w_upper_all_zero = ~(|w_shifted_zp_val[MUL_W-1:DATA_W-1]);
assign w_upper_all_one  = &w_shifted_zp_val[MUL_W-1:DATA_W-1];
assign w_in_range       = w_upper_all_zero | w_upper_all_one;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Clamping to [-128, +127] and Stage 2 pipeline register gated by i_datapath_en
always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        o_dout <= {DATA_W{1'b0}};
    end else if (i_datapath_en) begin
        if (w_in_range) begin
            o_dout <= $signed(w_shifted_zp_val[DATA_W-1:0]);
        end else if (w_shifted_zp_val[MUL_W-1]) begin
            o_dout <= $signed(MIN_BITS);
        end else begin
            o_dout <= $signed(MAX_BITS);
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
