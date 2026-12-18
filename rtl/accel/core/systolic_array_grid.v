// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : systolic_array_grid
// Author       : Member 1 (RTL - Systolic Core & Gate 6 Bring-Up)
// Created      : 2026-11-27
// Description  : Parameterized N x N weight-stationary systolic array mesh.
//                - Legacy mode (USE_GW5A_DSP=0): N x N structural mesh of
//                  mac_pe cells (used by unit TBs and N!=4 configs).
//                - Silicon Turbo mode (USE_GW5A_DSP=1, N=4, DATA_W=8):
//                  Packs 2 INT8xINT8 MACs per GW5A MULTADDALU12X12 DSP with
//                  hard CASO->CASI cascade and ALL internal DSP registers
//                  enabled (A0/B0/A1/B1 IREG + PREG0/PREG1 + OREG -> >333 MHz),
//                  requiring only 8 DSPs for all 16 PEs at identical 4-cycle
//                  column latency (7 = 2*N-1 cycles after deskew).
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module systolic_array_grid #(
    parameter integer N            = 4,
    parameter integer DATA_W       = 8,
    parameter integer ACC_W        = 32,
    parameter integer USE_OP_ISOL  = 0,
    parameter integer USE_GW5A_DSP = 0
) (
    // Clocks and Resets
    input  wire                i_clk,
    input  wire                i_rst_n,

    // Control / Handshake
    input  wire                i_datapath_en,
    input  wire [N-1:0]        i_swap_w_vec,
    input  wire [N-1:0]        i_load_w_vec,

    // Data Inputs
    input  wire [N*DATA_W-1:0] i_act_vec,
    input  wire [N*DATA_W-1:0] i_w_col_vec,
    input  wire [N*ACC_W-1:0]  i_psum_top_vec,

    // Data Outputs
    output wire [N*ACC_W-1:0]  o_psum_bot_vec
);

genvar r;
genvar c;

generate
    if ((USE_GW5A_DSP != 0) && (N == 4) && (DATA_W == 8)) begin : gen_gw5a_dsp_4x4
        // --------------------------------------------------------------------
        // 8-DSP Dual-MAC Cascaded 4x4 Systolic Array (2 MULTADDALU12X12 / col)
        //   Input i_act_vec is unskewed across rows; horizontal pipeline adds
        //   c cycles to column c (matching u_w_skew). DSP0 computes rows 0+1
        //   at t+c (IREG->PREG->OREG->CASO at t+c+3); DSP1 computes rows 2+3
        //   delayed 1 cycle at t+c+1 (IREG->PREG at t+c+3 + CASI -> OREG at
        //   t+c+4). Exact 4-cycle column latency -> 7 cycles after deskew!
        // --------------------------------------------------------------------
        /* verilator lint_off UNUSED */
        wire w_unused_top = &{1'b0, i_psum_top_vec, i_swap_w_vec[3:1], i_load_w_vec[3:1]};
        /* verilator lint_on UNUSED */

        wire [31:0] w_act_col  [0:3];
        wire        w_swap_col [0:3];
        wire        w_load_col [0:3];

        assign w_act_col[0]  = i_act_vec;
        assign w_swap_col[0] = i_swap_w_vec[0];
        assign w_load_col[0] = i_load_w_vec[0];

        // West-to-East systolic pipeline registers between columns (1 cyc/col)
        for (c = 0; c < 3; c = c + 1) begin : gen_hpipe
            reg [31:0] r_act_east;
            (* syn_preserve = 1 *) reg r_swap_east;
            (* syn_preserve = 1 *) reg r_load_east;

            always @(posedge i_clk) begin
                if (!i_rst_n) begin
                    r_act_east  <= 32'd0;
                    r_swap_east <= 1'b0;
                    r_load_east <= 1'b0;
                end else if (i_datapath_en) begin
                    r_act_east  <= w_act_col[c];
                    r_swap_east <= w_swap_col[c];
                    r_load_east <= w_load_col[c];
                end
            end

            assign w_act_col[c + 1]  = r_act_east;
            assign w_swap_col[c + 1] = r_swap_east;
            assign w_load_col[c + 1] = r_load_east;
        end

        // 4 Independent Cascaded DSP Columns (2 MULTADDALU12X12 per column)
        for (c = 0; c < 4; c = c + 1) begin : gen_dsp_col
            wire [7:0] w_w_in;
            wire [7:0] w_a0;
            wire [7:0] w_a1;

            reg  [7:0] r_w_sh0, r_w_sh1, r_w_sh2, r_w_sh3;
            reg  [7:0] r_w_act0, r_w_act1, r_w_act2, r_w_act3;
            reg        r_load_d1, r_load_d2, r_load_d3;
            reg  [7:0] r_a2_d1, r_a3_d1;
            (* syn_preserve = 1 *) reg r_swap_d1;

            wire [7:0] w_b0, w_b1, w_b2, w_b3;
            wire [47:0] w_dsp1_dout;

            assign w_w_in = i_w_col_vec[c*8 +: 8];
            assign w_a0   = w_act_col[c][7:0];
            assign w_a1   = w_act_col[c][15:8];

            // Zero-bubble weight selection (feeds DSP internal B0REG/B1REG)
            assign w_b0 = w_swap_col[c] ? r_w_sh0 : r_w_act0;
            assign w_b1 = w_swap_col[c] ? r_w_sh1 : r_w_act1;
            assign w_b2 = r_swap_d1     ? r_w_sh2 : r_w_act2;
            assign w_b3 = r_swap_d1     ? r_w_sh3 : r_w_act3;

            // Shadow weight capture shift chain & race-free active promotion
            always @(posedge i_clk) begin
                if (!i_rst_n) begin
                    r_load_d1 <= 1'b0;
                    r_load_d2 <= 1'b0;
                    r_load_d3 <= 1'b0;
                    r_swap_d1 <= 1'b0;
                    r_a2_d1   <= 8'd0;
                    r_a3_d1   <= 8'd0;
                    r_w_act0  <= 8'd0;
                    r_w_act1  <= 8'd0;
                    r_w_act2  <= 8'd0;
                    r_w_act3  <= 8'd0;
                end else if (i_datapath_en) begin
                    r_load_d1 <= w_load_col[c];
                    r_load_d2 <= r_load_d1;
                    r_load_d3 <= r_load_d2;
                    r_swap_d1 <= w_swap_col[c];
                    r_a2_d1   <= w_act_col[c][23:16];
                    r_a3_d1   <= w_act_col[c][31:24];

                    if (w_swap_col[c]) begin
                        r_w_act0 <= r_w_sh0;
                        r_w_act1 <= r_w_sh1;
                    end
                    if (r_swap_d1) begin
                        r_w_act2 <= r_w_sh2;
                        r_w_act3 <= r_w_sh3;
                    end
                end
            end

            // Non-reset shadow weight registers (always loaded before swap_w)
            always @(posedge i_clk) begin
                if (i_datapath_en) begin
                    if (w_load_col[c]) r_w_sh0 <= w_w_in;
                    if (r_load_d1)     r_w_sh1 <= w_w_in;
                    if (r_load_d2)     r_w_sh2 <= w_w_in;
                    if (r_load_d3)     r_w_sh3 <= w_w_in;
                end
            end

`ifdef SYNTHESIS
            wire [47:0] w_dsp0_dout_unused;
            wire [47:0] w_caso0;
            wire [47:0] w_caso1_unused;
            wire        w_dsp_rst;

            assign w_dsp_rst = !i_rst_n;

            // DSP0: Rows 0 & 1 (A0*B0 + A1*B1 -> CASO0 with IREG+PREG+OREG)
            MULTADDALU12X12 #(
                .A0REG_CLK       ("CLK0"),
                .A0REG_CE        ("CE0"),
                .A0REG_RESET     ("RESET0"),
                .A1REG_CLK       ("CLK0"),
                .A1REG_CE        ("CE0"),
                .A1REG_RESET     ("RESET0"),
                .B0REG_CLK       ("CLK0"),
                .B0REG_CE        ("CE0"),
                .B0REG_RESET     ("RESET0"),
                .B1REG_CLK       ("CLK0"),
                .B1REG_CE        ("CE0"),
                .B1REG_RESET     ("RESET0"),
                .PREG0_CLK       ("CLK0"),
                .PREG0_CE        ("CE0"),
                .PREG0_RESET     ("RESET0"),
                .PREG1_CLK       ("CLK0"),
                .PREG1_CE        ("CE0"),
                .PREG1_RESET     ("RESET0"),
                .OREG_CLK        ("CLK0"),
                .OREG_CE         ("CE0"),
                .OREG_RESET      ("RESET0"),
                .MULT_RESET_MODE ("SYNC"),
                .DYN_CASI_SEL    ("FALSE"),
                .CASI_SEL        (1'b0),
                .DYN_ACC_SEL     ("FALSE"),
                .ACC_SEL         (1'b0)
            ) u_dsp0 (
                .DOUT    (w_dsp0_dout_unused),
                .CASO    (w_caso0),
                .A0      ({{4{w_a0[7]}}, w_a0}),
                .B0      ({{4{w_b0[7]}}, w_b0}),
                .A1      ({{4{w_a1[7]}}, w_a1}),
                .B1      ({{4{w_b1[7]}}, w_b1}),
                .CASI    (48'd0),
                .ACCSEL  (2'b00),
                .CASISEL (1'b0),
                .ADDSUB  (2'b00),
                .CLK     ({1'b0, i_clk}),
                .CE      ({1'b0, i_datapath_en}),
                .RESET   ({1'b0, w_dsp_rst})
            );

            // DSP1: Rows 2 & 3 (CASI + A2*B2 + A3*B3 -> DOUT with IREG+PREG+OREG)
            MULTADDALU12X12 #(
                .A0REG_CLK       ("CLK0"),
                .A0REG_CE        ("CE0"),
                .A0REG_RESET     ("RESET0"),
                .A1REG_CLK       ("CLK0"),
                .A1REG_CE        ("CE0"),
                .A1REG_RESET     ("RESET0"),
                .B0REG_CLK       ("CLK0"),
                .B0REG_CE        ("CE0"),
                .B0REG_RESET     ("RESET0"),
                .B1REG_CLK       ("CLK0"),
                .B1REG_CE        ("CE0"),
                .B1REG_RESET     ("RESET0"),
                .PREG0_CLK       ("CLK0"),
                .PREG0_CE        ("CE0"),
                .PREG0_RESET     ("RESET0"),
                .PREG1_CLK       ("CLK0"),
                .PREG1_CE        ("CE0"),
                .PREG1_RESET     ("RESET0"),
                .OREG_CLK        ("CLK0"),
                .OREG_CE         ("CE0"),
                .OREG_RESET      ("RESET0"),
                .MULT_RESET_MODE ("SYNC"),
                .DYN_CASI_SEL    ("FALSE"),
                .CASI_SEL        (1'b1),
                .DYN_ACC_SEL     ("FALSE"),
                .ACC_SEL         (1'b0)
            ) u_dsp1 (
                .DOUT    (w_dsp1_dout),
                .CASO    (w_caso1_unused),
                .A0      ({{4{r_a2_d1[7]}}, r_a2_d1}),
                .B0      ({{4{w_b2[7]}}, w_b2}),
                .A1      ({{4{r_a3_d1[7]}}, r_a3_d1}),
                .B1      ({{4{w_b3[7]}}, w_b3}),
                .CASI    (w_caso0),
                .ACCSEL  (2'b00),
                .CASISEL (1'b1),
                .ADDSUB  (2'b00),
                .CLK     ({1'b0, i_clk}),
                .CE      ({1'b0, i_datapath_en}),
                .RESET   ({1'b0, w_dsp_rst})
            );
`else
            // Cycle-accurate behavioral mirror of cascaded DSP0 -> DSP1
            reg signed [7:0]  r_d0_a0, r_d0_b0, r_d0_a1, r_d0_b1;
            reg signed [15:0] r_d0_p0, r_d0_p1;
            reg signed [47:0] r_d0_o;

            reg signed [7:0]  r_d1_a0, r_d1_b0, r_d1_a1, r_d1_b1;
            reg signed [15:0] r_d1_p0, r_d1_p1;
            reg signed [47:0] r_d1_o;

            always @(posedge i_clk) begin
                if (!i_rst_n) begin
                    r_d0_a0 <= 8'sd0;  r_d0_b0 <= 8'sd0;
                    r_d0_a1 <= 8'sd0;  r_d0_b1 <= 8'sd0;
                    r_d0_p0 <= 16'sd0; r_d0_p1 <= 16'sd0;
                    r_d0_o  <= 48'sd0;
                    r_d1_a0 <= 8'sd0;  r_d1_b0 <= 8'sd0;
                    r_d1_a1 <= 8'sd0;  r_d1_b1 <= 8'sd0;
                    r_d1_p0 <= 16'sd0; r_d1_p1 <= 16'sd0;
                    r_d1_o  <= 48'sd0;
                end else if (i_datapath_en) begin
                    // DSP0: IREG -> PREG -> OREG (CASO0)
                    r_d0_a0 <= $signed(w_a0);
                    r_d0_b0 <= $signed(w_b0);
                    r_d0_a1 <= $signed(w_a1);
                    r_d0_b1 <= $signed(w_b1);
                    r_d0_p0 <= r_d0_a0 * r_d0_b0;
                    r_d0_p1 <= r_d0_a1 * r_d0_b1;
                    r_d0_o  <= {{32{r_d0_p0[15]}}, r_d0_p0}
                             + {{32{r_d0_p1[15]}}, r_d0_p1};

                    // DSP1: IREG -> PREG + CASI(r_d0_o) -> OREG (DOUT1)
                    r_d1_a0 <= $signed(r_a2_d1);
                    r_d1_b0 <= $signed(w_b2);
                    r_d1_a1 <= $signed(r_a3_d1);
                    r_d1_b1 <= $signed(w_b3);
                    r_d1_p0 <= r_d1_a0 * r_d1_b0;
                    r_d1_p1 <= r_d1_a1 * r_d1_b1;
                    r_d1_o  <= r_d0_o
                             + {{32{r_d1_p0[15]}}, r_d1_p0}
                             + {{32{r_d1_p1[15]}}, r_d1_p1};
                end
            end

            assign w_dsp1_dout = r_d1_o;
`endif
            assign o_psum_bot_vec[c*ACC_W +: ACC_W] = w_dsp1_dout[ACC_W-1:0];
        end
    end else begin : gen_generic_mesh
        // --------------------------------------------------------------------
        // Parameterized N x N Structural Mesh of mac_pe Cells (N=4 / N=8)
        // --------------------------------------------------------------------
        wire [DATA_W-1:0] w_act_h  [0:N-1][0:N];
        wire              w_swap_h [0:N-1][0:N];
        wire              w_load_h [0:N-1][0:N];
        wire [ACC_W-1:0]  w_psum_v [0:N][0:N-1];
        wire [DATA_W-1:0] w_w_col  [0:N-1];

        for (r = 0; r < N; r = r + 1) begin : gen_west_bnd
            assign w_act_h[r][0]  = i_act_vec[(r + 1) * DATA_W - 1 : r * DATA_W];
            assign w_swap_h[r][0] = i_swap_w_vec[r];
            assign w_load_h[r][0] = i_load_w_vec[r];
        end

        for (c = 0; c < N; c = c + 1) begin : gen_ns_bnd
            assign w_w_col[c]     = i_w_col_vec[(c + 1) * DATA_W - 1 : c * DATA_W];
            assign w_psum_v[0][c] = i_psum_top_vec[(c + 1) * ACC_W - 1 : c * ACC_W];
            assign o_psum_bot_vec[(c + 1) * ACC_W - 1 : c * ACC_W] = w_psum_v[N][c];
        end

        for (r = 0; r < N; r = r + 1) begin : gen_row
            for (c = 0; c < N; c = c + 1) begin : gen_col
                mac_pe #(
                    .DATA_W       (DATA_W),
                    .ACC_W        (ACC_W),
                    .USE_OP_ISOL  (USE_OP_ISOL),
                    .USE_DSP_MULT ((r < 2) ? 1 : 0)
                ) u_mac_pe (
                    .i_clk         (i_clk),
                    .i_rst_n       (i_rst_n),
                    .i_datapath_en (i_datapath_en),
                    .i_swap_w      (w_swap_h[r][c]),
                    .i_load_w      (w_load_h[r][c]),
                    .o_swap_w      (w_swap_h[r][c + 1]),
                    .o_load_w      (w_load_h[r][c + 1]),
                    .i_act         (w_act_h[r][c]),
                    .i_w_col       (w_w_col[c]),
                    .i_psum        (w_psum_v[r][c]),
                    .o_act         (w_act_h[r][c + 1]),
                    .o_psum        (w_psum_v[r + 1][c])
                );
            end
        end
    end
endgenerate

endmodule
`default_nettype wire
