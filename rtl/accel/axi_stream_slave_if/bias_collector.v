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
localparam integer BEAT_W          = N * DATA_W;
localparam integer BIAS_BEATS      = ACC_W / DATA_W;
localparam integer BIAS_CNT_W      = $clog2(BIAS_BEATS);
localparam integer LAST_BIAS_IDX_I = BIAS_BEATS - 1;
localparam integer ONE_I           = 1;

localparam [BIAS_CNT_W-1:0] CNT_ZERO      = {BIAS_CNT_W{1'b0}};
localparam [BIAS_CNT_W-1:0] CNT_ONE       = ONE_I[BIAS_CNT_W-1:0];
localparam [BIAS_CNT_W-1:0] LAST_BIAS_IDX = LAST_BIAS_IDX_I[BIAS_CNT_W-1:0];

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Bias Bank Storage & Beat Counter
reg  [BEAT_W-1:0]     r_bias_slots [0:BIAS_BEATS-1];
reg  [BIAS_CNT_W-1:0] r_bias_cnt;
wire                  w_capture;

// Loop Iterator & Generate Index
genvar                b;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Capture enable on qualified bias pop and 4th-beat completion strobe
assign w_capture   = i_load_bias_en && i_bias_en && i_w_pop && i_w_valid && i_w_tuser;
assign o_bias_done = i_load_bias_en && i_bias_en && i_w_valid && i_w_tuser &&
                     (r_bias_cnt == LAST_BIAS_IDX);

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// 4-beat bias beat counter (sync reset + soft_rst)
always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        r_bias_cnt <= CNT_ZERO;
    end else if (w_capture) begin
        r_bias_cnt <= (r_bias_cnt == LAST_BIAS_IDX) ? CNT_ZERO :
                      (r_bias_cnt + CNT_ONE);
    end
end

// Non-reset 128-bit bias data storage (safe: all 4 beats are captured before
// o_bias_done enables accum_bank consumption; removes 128 FFs from reset fanout)
always @(posedge i_clk) begin
    if (w_capture) begin
        r_bias_slots[r_bias_cnt] <= i_w_data;
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Pack BIAS_BEATS consecutive (N*DATA_W)-bit beats into N*ACC_W o_bias_vec
generate
    for (b = 0; b < BIAS_BEATS; b = b + 1) begin : gen_bias_pack
        assign o_bias_vec[(b + 1) * BEAT_W - 1 : b * BEAT_W] = r_bias_slots[b];
    end
endgenerate

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
