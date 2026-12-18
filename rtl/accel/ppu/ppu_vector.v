// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : ppu_vector
// Author       : Bassam Khodary - Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Fused vector post-processing unit (Module 6).
//                Processes N parallel channels through PPU_Stage1/PPU_Stage2
//                and aligns valid_out and qualified tlast_out (R10.3).
//                Supports PIPE_DEEP=0 (2-stage legacy) and PIPE_DEEP=1
//                (6-stage deep-pipelined DSP+clamp mode for >250 MHz on GW5A).
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n) & safe clear (i_soft_rst)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module ppu_vector #(
    parameter integer N         = 4,
    parameter integer DATA_W    = 8,
    parameter integer ACC_W     = 32,
    parameter integer M0_W      = 16,
    parameter integer SHIFT_W   = 5,
    parameter integer PIPE_DEEP = 0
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

localparam integer MUL_W    = ACC_W + M0_W;
localparam integer OVF_BITS = MUL_W - 1 - DATA_W;
localparam integer PPU_LAT  = (PIPE_DEEP != 0) ? 6 : 2;

reg  [PPU_LAT-1:0]       r_valid_pipe;
reg  [PPU_LAT-1:0]       r_tlast_pipe;

wire [OVF_BITS-1:0]      w_ovf_mask;
wire signed [MUL_W-1:0]  w_stage1_data [0:N-1];
wire signed [DATA_W-1:0] w_stage2_data [0:N-1];

genvar                   ch;
genvar                   m;

// Shared pre-overflow mask (computed ONCE across all N channels!)
generate
    for (m = 0; m < OVF_BITS; m = m + 1) begin : gen_shared_ovf_mask
        assign w_ovf_mask[m] = ({1'b0, i_quant_shift} <= m[SHIFT_W:0]);
    end
endgenerate

// R10.3: tlast_out is qualified by valid_out from the aligned final stage
assign o_valid_out = r_valid_pipe[PPU_LAT-1];
assign o_tlast_out = r_valid_pipe[PPU_LAT-1] && r_tlast_pipe[PPU_LAT-1];

// Shared PPU_LAT-stage valid and tlast pipeline advancing on i_datapath_en
wire w_s1_busy = (PIPE_DEEP != 0) ? (i_valid_in || (|r_valid_pipe[1:0])) : 1'b1;

always @(posedge i_clk) begin
    if (!i_rst_n || i_soft_rst) begin
        r_valid_pipe <= {PPU_LAT{1'b0}};
        r_tlast_pipe <= {PPU_LAT{1'b0}};
    end else if (i_datapath_en) begin
        r_valid_pipe <= {r_valid_pipe[PPU_LAT-2:0], i_valid_in};
        r_tlast_pipe <= {r_tlast_pipe[PPU_LAT-2:0], i_valid_in && i_tlast_in};
    end
end

// Generate N Parallel PPU Channels
generate
    for (ch = 0; ch < N; ch = ch + 1) begin : gen_ppu_channel
        PPU_Stage1 #(
            .ACC_W     (ACC_W),
            .M0_W      (M0_W),
            .PIPE_DEEP (PIPE_DEEP)
        ) u_stage1 (
            .i_clk         (i_clk),
            .i_rst_n       (i_rst_n),
            .i_soft_rst    (i_soft_rst),
            .i_datapath_en (i_datapath_en),
            .i_valid_in    (i_valid_in),
            .i_s1_busy     (w_s1_busy),
            .i_act_mode    (i_act_mode),
            .i_din         ($signed(i_din_vec[ch*ACC_W +: ACC_W])),
            .i_quant_m0    (i_quant_m0),
            .o_mul_out     (w_stage1_data[ch])
        );

        PPU_Stage2 #(
            .DATA_W    (DATA_W),
            .ACC_W     (ACC_W),
            .M0_W      (M0_W),
            .SHIFT_W   (SHIFT_W),
            .PIPE_DEEP (PIPE_DEEP)
        ) u_stage2 (
            .i_clk         (i_clk),
            .i_rst_n       (i_rst_n),
            .i_soft_rst    (i_soft_rst),
            .i_datapath_en (i_datapath_en),
            .i_mul_in      (w_stage1_data[ch]),
            .i_ovf_mask    (w_ovf_mask),
            .i_out_zp      ($signed(i_out_zp)),
            .i_quant_shift (i_quant_shift),
            .o_dout        (w_stage2_data[ch])
        );

        assign o_dout_vec[ch*DATA_W +: DATA_W] = w_stage2_data[ch];
    end
endgenerate

endmodule
`default_nettype wire
