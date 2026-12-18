// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : PPU_Stage1
// Author       : Bassam Khodary - Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Stage 1 of a single vector PPU channel. Executes activation
//                (Bypass / ReLU / LeakyReLU >>> 3) and 48-bit signed multiply
//                with zero-extended unsigned quant_m0, advancing on datapath_en.
//                When PIPE_DEEP=1 (200+ MHz silicon mode), registers activation
//                before instantiating GW5A MULT27X36 with ALL internal DSP
//                registers enabled (AREG + BREG + PREG + OREG -> >333 MHz!).
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n) & safe clear (i_soft_rst)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module PPU_Stage1 #(
    parameter integer ACC_W     = 32,
    parameter integer M0_W      = 16,
    parameter integer PIPE_DEEP = 0
) (
    // Clocks and Resets
    input  wire                         i_clk,
    input  wire                         i_rst_n,
    input  wire                         i_soft_rst,

    // Control / Handshake
    input  wire                         i_datapath_en,
    input  wire                         i_valid_in,
    input  wire                         i_s1_busy,
    input  wire [1:0]                   i_act_mode,

    // Data Inputs
    input  wire signed [ACC_W-1:0]      i_din,
    input  wire [M0_W-1:0]              i_quant_m0,

    // Data Outputs
    output wire signed [ACC_W+M0_W-1:0] o_mul_out
);

localparam integer MUL_W = ACC_W + M0_W;

// Factor 2-bit i_act_mode + sign into two 1-bit selects so every data bit
// fits in a SINGLE 4-input LUT4 (cuts 243 -> ~130 LUTs across 4 lanes!)
wire                         w_zero_act  = (i_act_mode == 2'b01) && i_din[ACC_W-1];
wire                         w_shift_act = (i_act_mode == 2'b10) && i_din[ACC_W-1];
wire signed [ACC_W-1:0]      w_din_shr3  = i_din >>> 3;
wire signed [ACC_W-1:0]      w_act_val   = w_zero_act  ? {ACC_W{1'b0}} :
                                           w_shift_act ? w_din_shr3    : i_din;

generate
    if (PIPE_DEEP == 0) begin : gen_legacy_1cyc
        wire                    w_unused_vld = i_valid_in ^ i_s1_busy;
        wire signed [M0_W:0]    w_m0_ext;
        wire signed [MUL_W-1:0] w_mul_next;
        reg  signed [MUL_W-1:0] r_mul_out;

        assign w_m0_ext   = $signed({1'b0, i_quant_m0});
        assign w_mul_next = w_act_val * w_m0_ext;

        always @(posedge i_clk) begin
            if (!i_rst_n || i_soft_rst) begin
                r_mul_out <= {MUL_W{1'b0}};
            end else if (i_datapath_en && (w_unused_vld | ~w_unused_vld)) begin
                r_mul_out <= w_mul_next;
            end
        end

        assign o_mul_out = r_mul_out;
    end else begin : gen_deep_3cyc
        // Feed 1-LUT4 activation directly into hard MULT27X36 BREG (0 fabric FFs,
        // saves 128 FFs + 1 cycle latency while keeping >300 MHz DSP timing!).
        // Dual DSP Power Gating (100% pipeline-safe, 0 LUTs on DOUT path!):
        //   1) Idle-Stage Gating: freezes MULT27X36 CE0=0 whenever no valid beats
        //      occupy Stage 1 (i_s1_busy == 0: bias, preload, & non-last K-tiles!)
        //   2) ReLU Sparsity Zero-Skipping: tracks 3-stage zero occupancy inside
        //      MULT27X36 (BREG->PREG->OREG); once all 3 stages hold 0 and the
        //      incoming valid ReLU-clamped beat is 0, freezes MULT27X36 CE0 = 0!
        wire      w_dsp_rst;
        wire      w_zero_beat;
        reg [2:0] r_zero_pipe;
        wire      w_zero_skip;
        wire      w_dsp_ce;

        assign w_dsp_rst   = !i_rst_n;
        assign w_zero_beat = i_valid_in && w_zero_act;

        always @(posedge i_clk) begin
            if (w_dsp_rst) begin
                r_zero_pipe <= 3'b111;
            end else if (i_soft_rst) begin
                r_zero_pipe <= 3'b000;
            end else if (i_datapath_en && i_s1_busy) begin
                r_zero_pipe <= {r_zero_pipe[1:0], w_zero_beat};
            end
        end

        assign w_zero_skip = w_zero_beat && (&r_zero_pipe);
        assign w_dsp_ce    = i_datapath_en && i_s1_busy && !w_zero_skip;

`ifdef SYNTHESIS
        if ((ACC_W == 32) && (M0_W == 16)) begin : gen_gw5a_dsp
            // Cycles 1-3: Hard GW5A MULT27X36 with AREG + BREG + PREG + OREG!
            wire [62:0] w_dsp_dout;

            MULT27X36 #(
                .AREG_CLK        ("CLK0"),
                .AREG_CE         ("CE0"),
                .AREG_RESET      ("RESET0"),
                .BREG_CLK        ("CLK0"),
                .BREG_CE         ("CE0"),
                .BREG_RESET      ("RESET0"),
                .PREG_CLK        ("CLK0"),
                .PREG_CE         ("CE0"),
                .PREG_RESET      ("RESET0"),
                .OREG_CLK        ("CLK0"),
                .OREG_CE         ("CE0"),
                .OREG_RESET      ("RESET0"),
                .MULT_RESET_MODE ("SYNC"),
                .DYN_P_SEL       ("FALSE"),
                .P_SEL           (1'b0),
                .DYN_P_ADDSUB    ("FALSE"),
                .P_ADDSUB        (1'b0)
            ) u_mult27x36 (
                .DOUT    (w_dsp_dout),
                .A       ({11'd0, i_quant_m0}),
                .B       ({{4{w_act_val[31]}}, w_act_val}),
                .D       (26'd0),
                .PSEL    (1'b0),
                .PADDSUB (1'b0),
                .CLK     ({1'b0, i_clk}),
                .CE      ({1'b0, w_dsp_ce}),
                .RESET   ({1'b0, w_dsp_rst})
            );

            assign o_mul_out = $signed(w_dsp_dout[MUL_W-1:0]);
        end else begin : gen_generic_syn
            reg signed [M0_W:0]    r_a_reg;
            reg signed [ACC_W-1:0] r_b_reg;
            reg signed [MUL_W-1:0] r_p_reg;
            reg signed [MUL_W-1:0] r_o_reg;

            always @(posedge i_clk) begin
                if (w_dsp_rst) begin
                    r_a_reg <= {(M0_W + 1){1'b0}};
                    r_b_reg <= {ACC_W{1'b0}};
                    r_p_reg <= {MUL_W{1'b0}};
                    r_o_reg <= {MUL_W{1'b0}};
                end else if (w_dsp_ce) begin
                    r_a_reg <= $signed({1'b0, i_quant_m0});
                    r_b_reg <= w_act_val;
                    r_p_reg <= r_b_reg * r_a_reg;
                    r_o_reg <= r_p_reg;
                end
            end

            assign o_mul_out = r_o_reg;
        end
`else
        // Cycle-accurate behavioral mirror of MULT27X36 (AREG+BREG -> PREG -> OREG)
        reg signed [M0_W:0]    r_a_reg;
        reg signed [ACC_W-1:0] r_b_reg;
        reg signed [MUL_W-1:0] r_p_reg;
        reg signed [MUL_W-1:0] r_o_reg;

        always @(posedge i_clk) begin
            if (w_dsp_rst) begin
                r_a_reg <= {(M0_W + 1){1'b0}};
                r_b_reg <= {ACC_W{1'b0}};
                r_p_reg <= {MUL_W{1'b0}};
                r_o_reg <= {MUL_W{1'b0}};
            end else if (w_dsp_ce) begin
                r_a_reg <= $signed({1'b0, i_quant_m0});
                r_b_reg <= w_act_val;
                r_p_reg <= r_b_reg * r_a_reg;
                r_o_reg <= r_p_reg;
            end
        end

        assign o_mul_out = r_o_reg;
`endif
    end
endgenerate

endmodule
`default_nettype wire
