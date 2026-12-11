// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : ppu_vector
// Author       : Bassam Khodary - Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Fused 2-stage vector post-processing unit (Module 6).
//                Processes N parallel channels through PPU_Stage1/PPU_Stage2
//                and aligns valid_out and qualified tlast_out (R10.3).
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
module ppu_vector #(
    parameter integer N       = 4,
    parameter integer DATA_W  = 8,
    parameter integer ACC_W   = 32,
    parameter integer M0_W    = 16,
    parameter integer SHIFT_W = 5
) (
    // Clocks and Resets
    input  wire                i_clk,
    input  wire                i_rst_n,
    input  wire                i_soft_rst,

    // Control / Handshake
    input  wire                i_datapath_en,
    input  wire                i_valid_in,
    input  wire                i_tlast_in,
    output wire                o_valid_out,
    output wire                o_tlast_out,

    // Data Inputs
    input  wire [N*ACC_W-1:0]  i_din_vec,
    input  wire [1:0]          i_act_mode,
    input  wire [DATA_W-1:0]   i_out_zp,
    input  wire [M0_W-1:0]     i_quant_m0,
    input  wire [SHIFT_W-1:0]  i_quant_shift,

    // Data Outputs
    output wire [N*DATA_W-1:0] o_dout_vec
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer MUL_W = ACC_W + M0_W;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Shared 2-Stage Control Pipeline Registers (aligned with Stage 1 & Stage 2)
reg                         r_valid_d1;
reg                         r_valid_d2;
reg                         r_tlast_d1;
reg                         r_tlast_d2;

// Per-Channel Stage 1 & Stage 2 Datapath Interconnects
wire signed [MUL_W-1:0]     w_stage1_data [0:N-1];
wire signed [DATA_W-1:0]    w_stage2_data [0:N-1];

// Generate Loop Index
genvar                      ch;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// R10.3: tlast_out is qualified by valid_out from the delayed pair
assign o_valid_out = r_valid_d2;
assign o_tlast_out = r_valid_d2 && r_tlast_d2;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Shared 2-stage valid and tlast pipeline advancing strictly on i_datapath_en
always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        r_valid_d1 <= 1'b0;
        r_valid_d2 <= 1'b0;
        r_tlast_d1 <= 1'b0;
        r_tlast_d2 <= 1'b0;
    end else if (i_datapath_en) begin
        r_valid_d1 <= i_valid_in;
        r_valid_d2 <= r_valid_d1;
        r_tlast_d1 <= i_valid_in && i_tlast_in;
        r_tlast_d2 <= r_tlast_d1;
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Generate N Parallel 2-Stage PPU Channels
generate
    for (ch = 0; ch < N; ch = ch + 1) begin : gen_ppu_channel
        PPU_Stage1 #(
            .ACC_W (ACC_W),
            .M0_W  (M0_W)
        ) u_stage1 (
            .i_clk         (i_clk),
            .i_rst_n       (i_rst_n),
            .i_soft_rst    (i_soft_rst),
            .i_datapath_en (i_datapath_en),
            .i_act_mode    (i_act_mode),
            .i_din         ($signed(i_din_vec[ch*ACC_W +: ACC_W])),
            .i_quant_m0    (i_quant_m0),
            .o_mul_out     (w_stage1_data[ch])
        );

        PPU_Stage2 #(
            .DATA_W  (DATA_W),
            .ACC_W   (ACC_W),
            .M0_W    (M0_W),
            .SHIFT_W (SHIFT_W)
        ) u_stage2 (
            .i_clk         (i_clk),
            .i_rst_n       (i_rst_n),
            .i_soft_rst    (i_soft_rst),
            .i_datapath_en (i_datapath_en),
            .i_mul_in      (w_stage1_data[ch]),
            .i_out_zp      ($signed(i_out_zp)),
            .i_quant_shift (i_quant_shift),
            .o_dout        (w_stage2_data[ch])
        );

        assign o_dout_vec[ch*DATA_W +: DATA_W] = w_stage2_data[ch];
    end
endgenerate

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
