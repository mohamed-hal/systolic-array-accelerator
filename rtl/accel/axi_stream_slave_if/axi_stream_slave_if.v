// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : axi_stream_slave_if
// Author       : Member 2 (RTL - Ingress & Skew/Deskew)
// Created      : 2026-11-29
// Description  : Dual-channel AXI4-Stream ingress wrapper integrating two
//                depth-2 sync_fifo instances (activation and weight/bias) and
//                the 4-beat bias_collector module.
// Clock Domain : i_clk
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
module axi_stream_slave_if #(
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
    input  wire                i_s_axis_act_tvalid,
    input  wire                i_s_axis_act_tlast,
    output wire                o_s_axis_act_tready,
    input  wire                i_s_axis_w_tvalid,
    input  wire                i_s_axis_w_tlast,
    input  wire                i_s_axis_w_tuser,
    output wire                o_s_axis_w_tready,
    input  wire                i_fsm_act_pop,
    input  wire                i_fsm_w_pop,
    input  wire                i_load_bias_en,
    output wire                o_act_valid,
    output wire                o_act_last,
    output wire                o_w_valid,
    output wire                o_w_last,
    output wire                o_bias_done,

    // Data Inputs
    input  wire [N*DATA_W-1:0] i_s_axis_act_tdata,
    input  wire [N*DATA_W-1:0] i_s_axis_w_tdata,

    // Data Outputs
    output wire [N*DATA_W-1:0] o_act_vec,
    output wire [N*DATA_W-1:0] o_w_vec,
    output wire [N*ACC_W-1:0]  o_bias_vec
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer BEAT_W      = N * DATA_W;
localparam integer ACT_DEPTH   = 2;
localparam integer W_DEPTH     = 2;
localparam integer ACT_ENTRY_W = BEAT_W + 1;
localparam integer W_ENTRY_W   = BEAT_W + 2;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Activation FIFO Interconnects
wire                   w_act_full;
wire                   w_act_empty;
wire [ACT_ENTRY_W-1:0] w_act_wr_data;
wire [ACT_ENTRY_W-1:0] w_act_rd_data;

// Weight/Bias FIFO Interconnects
wire                   w_w_full;
wire                   w_w_empty;
wire [W_ENTRY_W-1:0]   w_w_wr_data;
wire [W_ENTRY_W-1:0]   w_w_rd_data;
wire                   w_head_tuser;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Pack ingress channels and unpack FWFT FIFO outputs
assign w_act_wr_data       = {i_s_axis_act_tlast, i_s_axis_act_tdata};
assign o_s_axis_act_tready = ~w_act_full;
assign o_act_valid         = ~w_act_empty;
assign o_act_last          = w_act_rd_data[BEAT_W];
assign o_act_vec           = w_act_rd_data[BEAT_W-1:0];

assign w_w_wr_data         = {i_s_axis_w_tuser, i_s_axis_w_tlast, i_s_axis_w_tdata};
assign o_s_axis_w_tready   = ~w_w_full;
assign o_w_valid           = ~w_w_empty;
assign w_head_tuser        = w_w_rd_data[BEAT_W + 1];
assign o_w_last            = w_w_rd_data[BEAT_W];
assign o_w_vec             = w_w_rd_data[BEAT_W-1:0];

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// None (purely structural top wrapper)

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Activation Ingress Sync FIFO
sync_fifo #(
    .DATA_W (ACT_ENTRY_W),
    .DEPTH  (ACT_DEPTH)
) u_act_fifo (
    .i_clk     (i_clk),
    .i_rst_n   (i_rst_n),
    .i_flush   (i_soft_rst),
    .i_wr_en   (i_s_axis_act_tvalid),
    .i_rd_en   (i_fsm_act_pop),
    .o_full    (w_act_full),
    .o_empty   (w_act_empty),
    .i_wr_data (w_act_wr_data),
    .o_rd_data (w_act_rd_data)
);

// Weight/Bias Ingress Sync FIFO
sync_fifo #(
    .DATA_W (W_ENTRY_W),
    .DEPTH  (W_DEPTH)
) u_w_fifo (
    .i_clk     (i_clk),
    .i_rst_n   (i_rst_n),
    .i_flush   (i_soft_rst),
    .i_wr_en   (i_s_axis_w_tvalid),
    .i_rd_en   (i_fsm_w_pop),
    .o_full    (w_w_full),
    .o_empty   (w_w_empty),
    .i_wr_data (w_w_wr_data),
    .o_rd_data (w_w_rd_data)
);

// 4-Beat Bias Collector
bias_collector #(
    .N      (N),
    .DATA_W (DATA_W),
    .ACC_W  (ACC_W)
) u_bias_collector (
    .i_clk          (i_clk),
    .i_rst_n        (i_rst_n),
    .i_soft_rst     (i_soft_rst),
    .i_bias_en      (i_bias_en),
    .i_load_bias_en (i_load_bias_en),
    .i_w_valid      (o_w_valid),
    .i_w_pop        (i_fsm_w_pop),
    .i_w_tuser      (w_head_tuser),
    .o_bias_done    (o_bias_done),
    .i_w_data       (o_w_vec),
    .o_bias_vec     (o_bias_vec)
);

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
