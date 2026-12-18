// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : bias_collector
// Author       : Member 2 (RTL - Ingress & Skew/Deskew)
// Created      : 2026-11-29
// Description  : Collects 4 consecutive (N*DATA_W)-bit bias beats with
//                tuser == 1 during ST_LOAD_BIAS (without datapath_en gating),
//                packs them into N*ACC_W o_bias_vec, and pulses o_bias_done.
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n) & soft reset (i_soft_rst)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module bias_collector #(
    parameter integer N      = 4,
    parameter integer DATA_W = 8,
    parameter integer ACC_W  = 32
) (
    // Clocks and Resets
    input  wire                i_clk,
    input  wire                i_rst_n,
    input  wire                i_soft_rst,

    // Control / Handshake
    input  wire                i_bias_en,
    input  wire                i_load_bias_en,
    input  wire                i_w_valid,
    input  wire                i_w_pop,
    input  wire                i_w_tuser,
    output wire                o_bias_done,

    // Data Inputs
    input  wire [N*DATA_W-1:0] i_w_data,

    // Data Outputs
    output wire [N*ACC_W-1:0]  o_bias_vec
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer BEAT_W     = N * DATA_W;
localparam integer BIAS_BEATS = ACC_W / DATA_W;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Bias Bank Storage & 1-Hot Beat Tracker (1-LUT CE from late i_w_tuser!)
reg  [BEAT_W-1:0]     r_bias_slots [0:BIAS_BEATS-1];
reg  [BIAS_BEATS-1:0] r_bias_oh;
wire                  w_cap_ctrl;
wire                  w_capture;

// Loop Iterator & Generate Index
genvar                b;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Pre-group fast control terms so late i_w_tuser sees only 1 LUT4 to slot CE
assign w_cap_ctrl  = i_load_bias_en && i_bias_en && i_w_pop && i_w_valid;
assign w_capture   = w_cap_ctrl && i_w_tuser;
assign o_bias_done = i_load_bias_en && i_bias_en && i_w_valid && i_w_tuser &&
                     r_bias_oh[BIAS_BEATS-1];

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// 1-hot bias beat tracker (sync reset + soft_rst)
always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        r_bias_oh <= {{(BIAS_BEATS-1){1'b0}}, 1'b1};
    end else if (w_capture) begin
        r_bias_oh <= {r_bias_oh[BIAS_BEATS-2:0], r_bias_oh[BIAS_BEATS-1]};
    end
end

// Non-reset 128-bit bias data storage (safe: all 4 beats are captured before
// o_bias_done enables accum_bank consumption; removes 128 FFs from reset fanout)
generate
    for (b = 0; b < BIAS_BEATS; b = b + 1) begin : gen_bias_slot
        always @(posedge i_clk) begin
            if (w_cap_ctrl && i_w_tuser && r_bias_oh[b]) begin
                r_bias_slots[b] <= i_w_data;
            end
        end
        assign o_bias_vec[(b + 1) * BEAT_W - 1 : b * BEAT_W] = r_bias_slots[b];
    end
endgenerate

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
