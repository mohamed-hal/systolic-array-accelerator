// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : PPU_Stage2
// Author       : Bassam Khodary - Member 4 (RTL - PPU & Shared AXI4-Lite)
// Created      : 2026-12-06
// Description  : Stage 2 of a single vector PPU channel. Executes deterministic
//                Round-Half-Up (ties toward +inf), arithmetic right shift,
//                signed output zero-point addition, and signed INT8 clamping.
//                When PIPE_DEEP=1 (200+ MHz silicon mode), splits into 2 clean
//                pipeline stages:
//                  Stage 2a: Narrow 8-bit barrel right shift + parallel 39-bit
//                            masked XOR-OR pre-overflow check -> registered.
//                  Stage 2b: Narrow 10-bit signed adder (X + out_zp + rnd) +
//                            3-bit range check + INT8 saturation clamp -> reg.
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n) & safe clear (i_soft_rst)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module PPU_Stage2 #(
    parameter integer DATA_W    = 8,
    parameter integer ACC_W     = 32,
    parameter integer M0_W      = 16,
    parameter integer SHIFT_W   = 5,
    parameter integer PIPE_DEEP = 0
) (
    // Clocks and Resets
    input  wire                         i_clk,
    input  wire                         i_rst_n,
    input  wire                         i_soft_rst,

    // Control / Handshake
    input  wire                         i_datapath_en,

    // Data Inputs
    input  wire signed [ACC_W+M0_W-1:0]       i_mul_in,
    input  wire [ACC_W+M0_W-DATA_W-2:0]       i_ovf_mask,
    input  wire signed [DATA_W-1:0]           i_out_zp,
    input  wire [SHIFT_W-1:0]                 i_quant_shift,

    // Data Outputs
    output reg  signed [DATA_W-1:0]           o_dout
);

localparam integer        MUL_W      = ACC_W + M0_W;
localparam integer        MAX_SHIFT  = (1 << SHIFT_W) - 1;
localparam integer        SH_IN_W    = ((DATA_W + MAX_SHIFT) < MUL_W)
                                     ? (DATA_W + MAX_SHIFT) : MUL_W;
localparam integer        OVF_BITS   = MUL_W - 1 - DATA_W;
localparam integer        SUM_W      = DATA_W + 2;
localparam [DATA_W-1:0]   MAX_BITS   = {1'b0, {(DATA_W-1){1'b1}}};
localparam [DATA_W-1:0]   MIN_BITS   = {1'b1, {(DATA_W-1){1'b0}}};

wire                          w_sign;
wire [OVF_BITS-1:0]           w_sign_diff;

// Stage 2a -> 2b handoff wires (combinational if PIPE_DEEP==0, registered if 1)
wire                          w_s2_sign;
wire [DATA_W-1:0]             w_s2_shift_low;
wire                          w_s2_round_bit;
wire                          w_s2_pre_ovf;

// Narrow (DATA_W+2)-bit = 10-bit Signed Zero-Point + Round Adder
wire signed [SUM_W-1:0]       w_x_ext;
wire signed [SUM_W-1:0]       w_zp_ext;
wire [SUM_W:0]                w_sum_ci;
wire signed [SUM_W-1:0]       w_sum_ext;
wire                          w_sum_all_zero;
wire                          w_sum_all_one;
wire                          w_sum_in_range;
wire                          w_clamp_neg;
wire [DATA_W-1:0]             w_dout_next;

genvar g;

assign w_sign = i_mul_in[MUL_W-1];

// Parallel pre-overflow sign-diff on i_mul_in[46:8] (uses shared i_ovf_mask)
generate
    for (g = 0; g < OVF_BITS; g = g + 1) begin : gen_ovf
        localparam integer BIT_POS = DATA_W + g;
        assign w_sign_diff[g] = i_mul_in[BIT_POS] ^ w_sign;
    end
endgenerate

// Optional mid-stage pipeline registers:
//   - PIPE_DEEP=0: legacy single-cycle shift + add + clamp
//   - PIPE_DEEP=1: 3-stage fused pipeline (Stage 2a coarse 8:1 shift + 4x10b OVF
//     -> Stage 2b fine 4:1 shift + 10-bit sum -> Stage 2c 3-bit range & clamp).
//     Fuses {shift_low, round_bit} into ONE shifter on {i_mul_in, 1'b0},
//     deleting the 32:1 round_bit mux and sharing i_ovf_mask across N lanes!
generate
    if (PIPE_DEEP == 0) begin : gen_s2_comb
        localparam [SHIFT_W-1:0] SHIFT_ZERO = {SHIFT_W{1'b0}};
        localparam [SHIFT_W-1:0] SHIFT_ONE  = {{(SHIFT_W-1){1'b0}}, 1'b1};

        wire [SHIFT_W-1:0] w_round_idx = i_quant_shift - SHIFT_ONE;
        wire               w_round_bit = (i_quant_shift != SHIFT_ZERO)
                                       ? i_mul_in[w_round_idx] : 1'b0;
        wire [SH_IN_W-1:0] w_sh_slice  = i_mul_in[SH_IN_W-1:0] >> i_quant_shift;
        wire [DATA_W-1:0]  w_shift_low = w_sh_slice[DATA_W-1:0];
        wire               w_pre_ovf   = |(w_sign_diff & i_ovf_mask);

        assign w_s2_sign      = w_sign;
        assign w_s2_shift_low = w_shift_low;
        assign w_s2_round_bit = w_round_bit;
        assign w_s2_pre_ovf   = w_pre_ovf;

        // Narrow 10-bit signed sum: X[9:0] + out_zp + round_bit (single carry chain)
        assign w_x_ext   = $signed({w_s2_sign, w_s2_sign, w_s2_shift_low});
        assign w_zp_ext  = $signed({i_out_zp[DATA_W-1], i_out_zp[DATA_W-1], i_out_zp});
        assign w_sum_ci  = {w_x_ext, 1'b1} + {w_zp_ext, w_s2_round_bit};
        assign w_sum_ext = $signed(w_sum_ci[SUM_W:1]);

        // Fast 3-bit range check on sum[9:7] and final INT8 clamp
        assign w_sum_all_zero = ~(|w_sum_ext[SUM_W-1:DATA_W-1]);
        assign w_sum_all_one  = &w_sum_ext[SUM_W-1:DATA_W-1];
        assign w_sum_in_range = w_sum_all_zero | w_sum_all_one;

        assign w_clamp_neg = w_s2_pre_ovf ? w_s2_sign : w_sum_ext[SUM_W-1];
        assign w_dout_next = (!w_s2_pre_ovf && w_sum_in_range)
                           ? w_sum_ext[DATA_W-1:0]
                           : (w_clamp_neg ? MIN_BITS : MAX_BITS);
    end else begin : gen_s2_reg
        // Fused {shift_low, round_bit} vector: ({i_mul_in, 1'b0} >> s)[DATA_W:0]
        // yields round_bit at bit 0 and shift_low at bits [DATA_W:1] using a
        // compact 12-bit 8:1 mux. Overflow check is factored into 8 coarse
        // nibbles (in[46:11]) + 3 fine boundary bits already in r_s2a_mid[11:9]
        // -> saves ~140 LUTs + 12 FFs across 4 lanes while staying bit-exact!
        wire [SH_IN_W:0]    w_v_ext = {i_mul_in[SH_IN_W-1:0], 1'b0};
        wire [7:0]          w_grp_ovf;

        // 3-bit + sign LUT4 pre-grouping avoids GW5A >=4b ALU comparator inference
        // (cuts 36 ALUs -> 18 LUT4s per lane = -104 Logic across 4 lanes!).
        (* syn_keep = 1 *) wire [9:0] w_tri_ovf;
        assign w_tri_ovf[0] = w_sign_diff[3]  | w_sign_diff[4]  | w_sign_diff[5];
        assign w_tri_ovf[1] = w_sign_diff[7]  | w_sign_diff[8]  | w_sign_diff[9];
        assign w_tri_ovf[2] = w_sign_diff[11] | w_sign_diff[12] | w_sign_diff[13];
        assign w_tri_ovf[3] = w_sign_diff[15] | w_sign_diff[16] | w_sign_diff[17];
        assign w_tri_ovf[4] = w_sign_diff[19] | w_sign_diff[20] | w_sign_diff[21];
        assign w_tri_ovf[5] = w_sign_diff[23] | w_sign_diff[24] | w_sign_diff[25];
        assign w_tri_ovf[6] = w_sign_diff[27] | w_sign_diff[28] | w_sign_diff[29];
        assign w_tri_ovf[7] = w_sign_diff[31] | w_sign_diff[32] | w_sign_diff[33];
        assign w_tri_ovf[8] = w_sign_diff[34] | w_sign_diff[35] | w_sign_diff[36];
        assign w_tri_ovf[9] = w_sign_diff[37] | w_sign_diff[38];

        assign w_grp_ovf[0] = (w_tri_ovf[0] | w_sign_diff[6])  & i_ovf_mask[3];
        assign w_grp_ovf[1] = (w_tri_ovf[1] | w_sign_diff[10]) & i_ovf_mask[7];
        assign w_grp_ovf[2] = (w_tri_ovf[2] | w_sign_diff[14]) & i_ovf_mask[11];
        assign w_grp_ovf[3] = (w_tri_ovf[3] | w_sign_diff[18]) & i_ovf_mask[15];
        assign w_grp_ovf[4] = (w_tri_ovf[4] | w_sign_diff[22]) & i_ovf_mask[19];
        assign w_grp_ovf[5] = (w_tri_ovf[5] | w_sign_diff[26]) & i_ovf_mask[23];
        assign w_grp_ovf[6] = (w_tri_ovf[6] | w_sign_diff[30]) & i_ovf_mask[27];
        assign w_grp_ovf[7] = w_tri_ovf[7] | w_tri_ovf[8] | w_tri_ovf[9];

        reg [DATA_W+3:0]    c_sh_coarse;
        always @(*) begin
            case (i_quant_shift[SHIFT_W-1:2])
                3'd0:    c_sh_coarse = w_v_ext[11:0];
                3'd1:    c_sh_coarse = w_v_ext[15:4];
                3'd2:    c_sh_coarse = w_v_ext[19:8];
                3'd3:    c_sh_coarse = w_v_ext[23:12];
                3'd4:    c_sh_coarse = w_v_ext[27:16];
                3'd5:    c_sh_coarse = w_v_ext[31:20];
                3'd6:    c_sh_coarse = w_v_ext[35:24];
                default: c_sh_coarse = w_v_ext[39:28];
            endcase
        end

        // Stage 2a registers (after coarse 8:1 mux & 8-nibble coarse OVF)
        reg              r_s2a_sign;
        reg [DATA_W+3:0] r_s2a_mid;
        reg              r_s2a_coarse_ovf;

        always @(posedge i_clk) begin
            if (i_datapath_en) begin
                r_s2a_sign       <= w_sign;
                r_s2a_mid        <= c_sh_coarse;
                r_s2a_coarse_ovf <= |w_grp_ovf;
            end
        end

        // Stage 2b: fine 4:1 mux + 3-bit boundary OVF check + 10-bit adder
        wire [DATA_W+3:0] w_sh_fine  = r_s2a_mid >> i_quant_shift[1:0];
        wire              w_fine_ovf =
            ((r_s2a_mid[9]  ^ r_s2a_sign) && (i_quant_shift[1:0] == 2'd0)) ||
            ((r_s2a_mid[10] ^ r_s2a_sign) && !i_quant_shift[1]) ||
            ((r_s2a_mid[11] ^ r_s2a_sign) && (i_quant_shift[1:0] != 2'd3));

        assign w_s2_sign      = r_s2a_sign;
        assign w_s2_shift_low = w_sh_fine[DATA_W:1];
        assign w_s2_round_bit = w_sh_fine[0];
        assign w_s2_pre_ovf   = r_s2a_coarse_ovf | w_fine_ovf;

        assign w_x_ext   = $signed({w_s2_sign, w_s2_sign, w_s2_shift_low});
        assign w_zp_ext  = $signed({i_out_zp[DATA_W-1], i_out_zp[DATA_W-1], i_out_zp});
        assign w_sum_ci  = {w_x_ext, 1'b1} + {w_zp_ext, w_s2_round_bit};
        assign w_sum_ext = $signed(w_sum_ci[SUM_W:1]);

        reg signed [SUM_W-1:0] r_s2b_sum;
        reg                    r_s2b_sign;
        reg                    r_s2b_pre_ovf;

        always @(posedge i_clk) begin
            if (i_datapath_en) begin
                r_s2b_sum     <= w_sum_ext;
                r_s2b_sign    <= w_s2_sign;
                r_s2b_pre_ovf <= w_s2_pre_ovf;
            end
        end

        // Stage 2c: pure 1-LUT 3-bit range check & INT8 saturation clamp
        assign w_sum_all_zero = ~(|r_s2b_sum[SUM_W-1:DATA_W-1]);
        assign w_sum_all_one  = &r_s2b_sum[SUM_W-1:DATA_W-1];
        assign w_sum_in_range = w_sum_all_zero | w_sum_all_one;

        assign w_clamp_neg = r_s2b_pre_ovf ? r_s2b_sign : r_s2b_sum[SUM_W-1];
        assign w_dout_next = (!r_s2b_pre_ovf && w_sum_in_range)
                           ? r_s2b_sum[DATA_W-1:0]
                           : (w_clamp_neg ? MIN_BITS : MAX_BITS);
    end
endgenerate

// Output register gated by i_datapath_en (non-reset in PIPE_DEEP mode;
// qualified by ppu_vector o_valid_out which clears synchronously on reset/soft_rst)
generate
    if (PIPE_DEEP == 0) begin : gen_out_rst
        always @(posedge i_clk) begin
            if (!i_rst_n || i_soft_rst) begin
                o_dout <= {DATA_W{1'b0}};
            end else if (i_datapath_en) begin
                o_dout <= $signed(w_dout_next);
            end
        end
    end else begin : gen_out_norst
        /* verilator lint_off UNUSED */
        wire w_unused_rst = &{1'b0, i_rst_n, i_soft_rst};
        /* verilator lint_on UNUSED */
        always @(posedge i_clk) begin
            if (i_datapath_en) begin
                o_dout <= $signed(w_dout_next);
            end
        end
    end
endgenerate

endmodule
`default_nettype wire
