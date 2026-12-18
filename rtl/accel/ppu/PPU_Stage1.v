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
    input  wire [1:0]                   i_act_mode,

    // Data Inputs
    input  wire signed [ACC_W-1:0]      i_din,
    input  wire [M0_W-1:0]              i_quant_m0,

    // Data Outputs
    output wire signed [ACC_W+M0_W-1:0] o_mul_out
);

localparam integer MUL_W = ACC_W + M0_W;

reg  signed [ACC_W-1:0] c_act_val;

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

generate
    if (PIPE_DEEP == 0) begin : gen_legacy_1cyc
        wire signed [M0_W:0]    w_m0_ext;
        wire signed [MUL_W-1:0] w_mul_next;
        reg  signed [MUL_W-1:0] r_mul_out;

        assign w_m0_ext   = $signed({1'b0, i_quant_m0});
        assign w_mul_next = c_act_val * w_m0_ext;

        always @(posedge i_clk) begin
            if (!i_rst_n || i_soft_rst) begin
                r_mul_out <= {MUL_W{1'b0}};
            end else if (i_datapath_en) begin
                r_mul_out <= w_mul_next;
            end
        end

        assign o_mul_out = r_mul_out;
    end else begin : gen_deep_4cyc
        // Cycle 1: Non-reset data register before DSP input pins (qualified by
        // ppu_vector r_valid_pipe, cutting 128+ FFs off o_soft_rst fanout)
        reg signed [ACC_W-1:0] r_act_val;
        wire                   w_dsp_rst;

        assign w_dsp_rst = !i_rst_n;

        always @(posedge i_clk) begin
            if (i_datapath_en) begin
                r_act_val <= c_act_val;
            end
        end

`ifdef SYNTHESIS
        if ((ACC_W == 32) && (M0_W == 16)) begin : gen_gw5a_dsp
            // Cycles 2-4: Hard GW5A MULT27X36 with AREG + BREG + PREG + OREG!
            // Zero combinational logic at DSP pins -> >333 MHz on GW5A-LV25.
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
                .B       ({{4{r_act_val[31]}}, r_act_val}),
                .D       (26'd0),
                .PSEL    (1'b0),
                .PADDSUB (1'b0),
                .CLK     ({1'b0, i_clk}),
                .CE      ({1'b0, i_datapath_en}),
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
                end else if (i_datapath_en) begin
                    r_a_reg <= $signed({1'b0, i_quant_m0});
                    r_b_reg <= r_act_val;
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
            end else if (i_datapath_en) begin
                r_a_reg <= $signed({1'b0, i_quant_m0});
                r_b_reg <= r_act_val;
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
