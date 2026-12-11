// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : PPU_Stage2
// Author       : Bassam Khodary - Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Stage 2 of a single vector PPU channel. Executes deterministic
//                Round-Half-Up (ties toward +inf), arithmetic right shift,
//                signed output zero-point addition, and signed INT8 clamping.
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
localparam integer              MUL_W      = ACC_W + M0_W;
localparam [DATA_W-1:0]         MAX_BITS   = {1'b0, {(DATA_W-1){1'b1}}};
localparam [DATA_W-1:0]         MIN_BITS   = {1'b1, {(DATA_W-1){1'b0}}};
localparam [SHIFT_W-1:0]        SHIFT_ZERO = {SHIFT_W{1'b0}};
localparam [SHIFT_W-1:0]        SHIFT_ONE  = {{(SHIFT_W-1){1'b0}}, 1'b1};
localparam signed [MUL_W-1:0]   ROUND_ONE  = {{(MUL_W-1){1'b0}}, 1'b1};

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Sign-Extended Clamping Bounds
wire signed [MUL_W-1:0] w_max_value;
wire signed [MUL_W-1:0] w_min_value;

// Rounding, Shift & Zero-Point Wires
wire signed [MUL_W-1:0] w_round_bias;
wire signed [MUL_W-1:0] w_rounded_val;
wire signed [MUL_W-1:0] w_shifted_val;
wire signed [MUL_W-1:0] w_zp_ext;
wire signed [MUL_W-1:0] w_shifted_zp_val;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Sign-extend saturation bounds to MUL_W
assign w_max_value = $signed({{(MUL_W-DATA_W){1'b0}}, MAX_BITS});
assign w_min_value = $signed({{(MUL_W-DATA_W){1'b1}}, MIN_BITS});

// Round-Half-Up bias: (shift > 0) ? (1 << (shift - 1)) : 0
assign w_round_bias = (i_quant_shift > SHIFT_ZERO) ?
                      (ROUND_ONE << (i_quant_shift - SHIFT_ONE)) :
                      {MUL_W{1'b0}};

// Rounded sum, arithmetic right shift, and signed zero-point addition
assign w_rounded_val    = i_mul_in + w_round_bias;
assign w_shifted_val    = w_rounded_val >>> i_quant_shift;
assign w_zp_ext         = $signed({{(MUL_W-DATA_W){i_out_zp[DATA_W-1]}}, i_out_zp});
assign w_shifted_zp_val = w_shifted_val + w_zp_ext;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Clamping to [-128, +127] and Stage 2 pipeline register gated by i_datapath_en
always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        o_dout <= {DATA_W{1'b0}};
    end else if (i_datapath_en) begin
        if (w_shifted_zp_val > w_max_value) begin
            o_dout <= $signed(MAX_BITS);
        end else if (w_shifted_zp_val < w_min_value) begin
            o_dout <= $signed(MIN_BITS);
        end else begin
            o_dout <= $signed(w_shifted_zp_val[DATA_W-1:0]);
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
