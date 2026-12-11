// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : PPU_Stage1
// Author       : Bassam Khodary - Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Stage 1 of a single vector PPU channel. Executes activation
//                (Bypass / ReLU / LeakyReLU >>> 3) and 48-bit signed multiply
//                with zero-extended unsigned quant_m0, advancing on datapath_en.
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
module PPU_Stage1 #(
    parameter integer ACC_W = 32,
    parameter integer M0_W  = 16
) (
    // Clocks and Resets
    input  wire                        i_clk,
    input  wire                        i_rst_n,
    input  wire                        i_soft_rst,

    // Control / Handshake
    input  wire                        i_datapath_en,
    input  wire [1:0]                  i_act_mode,

    // Data Inputs
    input  wire signed [ACC_W-1:0]     i_din,
    input  wire [M0_W-1:0]             i_quant_m0,

    // Data Outputs
    output reg  signed [ACC_W+M0_W-1:0] o_mul_out
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer MUL_W = ACC_W + M0_W;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Combinational Activation & Signed Multiply Signals
reg  signed [ACC_W-1:0] c_act_val;
wire signed [M0_W:0]    w_m0_ext;
wire signed [MUL_W-1:0] w_mul_next;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Zero-extend unsigned M0 to signed (M0_W + 1)-bit operand and multiply
assign w_m0_ext   = $signed({1'b0, i_quant_m0});
assign w_mul_next = c_act_val * w_m0_ext;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Combinational activation selection (00/11: Bypass, 01: ReLU, 10: LeakyReLU)
always @(*) begin
    case (i_act_mode)
        2'b01 : begin
            c_act_val = i_din[ACC_W-1] ? {ACC_W{1'b0}} : i_din;
        end
        2'b10 : begin
            c_act_val = i_din[ACC_W-1] ? (i_din >>> 3) : i_din;
        end
        default : begin
            c_act_val = i_din;
        end
    endcase
end

// Stage 1 pipeline register gated by i_datapath_en
always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        o_mul_out <= {MUL_W{1'b0}};
    end else if (i_datapath_en) begin
        o_mul_out <= w_mul_next;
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
