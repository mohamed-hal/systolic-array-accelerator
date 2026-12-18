// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : mac_pe
// Author       : Member 1 (RTL - Systolic Core & Gate 6 Bring-Up)
// Created      : 2026-11-27
// Description  : Weight-stationary INT8xINT8->INT32 MAC processing element
//                with shadow weight register, race-free K-tile weight swap,
//                and optional latch-free zero-skipping operand isolation.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module mac_pe #(
    parameter integer DATA_W       = 8,
    parameter integer ACC_W        = 32,
    parameter integer USE_OP_ISOL  = 0,
    parameter integer USE_DSP_MULT = 1
) (
    // Clocks and Resets
    input  wire              i_clk,
    input  wire              i_rst_n,

    // Control / Handshake
    // syn_preserve prevents synthesis from merging equivalent anti-diagonal
    // o_swap_w/o_load_w pipeline FFs across distant DSP columns (~2 ns saved).
    input  wire              i_datapath_en,
    input  wire              i_swap_w,
    input  wire              i_load_w,
    (* syn_preserve = 1 *) output reg o_swap_w,
    (* syn_preserve = 1 *) output reg o_load_w,

    // Data Inputs
    input  wire [DATA_W-1:0] i_act,
    input  wire [DATA_W-1:0] i_w_col,
    input  wire [ACC_W-1:0]  i_psum,

    // Data Outputs
    output reg  [DATA_W-1:0] o_act,
    output reg  [ACC_W-1:0]  o_psum
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer PROD_W = 2 * DATA_W;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Weight Storage Registers
reg  [DATA_W-1:0]        r_w_active;
reg  [DATA_W-1:0]        r_w_shadow;

// Combinational Datapath Wires
wire [DATA_W-1:0]        w_used_weight;
wire signed [DATA_W-1:0] w_op_act;
wire signed [DATA_W-1:0] w_op_weight;
wire signed [PROD_W-1:0] w_product;
wire signed [ACC_W-1:0]  w_product_ext;
wire signed [ACC_W-1:0]  w_mac_sum;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Combinational weight selection: zero-bubble promotion on swap_w cycle
assign w_used_weight = (i_swap_w) ? r_w_shadow : r_w_active;

// Shared signed INT8 x INT8 MAC datapath (multiplier generated in Section 8)
assign w_product_ext = {{(ACC_W - PROD_W){w_product[PROD_W-1]}}, w_product};
assign w_mac_sum     = $signed(i_psum) + w_product_ext;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Sequential Datapath & Shadow/Active Weight Control
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        r_w_active <= {DATA_W{1'b0}};
        r_w_shadow <= {DATA_W{1'b0}};
        o_swap_w   <= 1'b0;
        o_load_w   <= 1'b0;
        o_act      <= {DATA_W{1'b0}};
        o_psum     <= {ACC_W{1'b0}};
    end else if (i_datapath_en) begin
        // Eastward and southward systolic pipeline registers
        o_swap_w <= i_swap_w;
        o_load_w <= i_load_w;
        o_act    <= i_act;
        o_psum   <= w_mac_sum;

        // Race-free non-blocking weight promotion and shadow capture
        if (i_swap_w) begin
            r_w_active <= r_w_shadow;
        end
        if (i_load_w) begin
            r_w_shadow <= i_w_col;
        end
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Multiplier implementation: hard DSP MAC (Rows 0-1 -> MULTADDALU12X12) vs
// local LUT+ALU signed shift-add tree (Rows 2+ avoids long Row-19 DSP trips)
generate
    if (USE_DSP_MULT != 0) begin : gen_dsp_mult
        assign w_product = w_op_act * w_op_weight;
    end else begin : gen_logic_mult
        if (DATA_W == 8) begin : gen_tree8
            // Width-exact 2-bit-grouped signed partial-product tree:
            //   s0..s3: 10b signed ([-384, +383] in [-512, +511])
            //   t0..t1: 12b signed ([-1920, +1913] in [-2048, +2047])
            //   prod  : 16b signed ([-16256, +16384] in [-32768, +32767])
            // Cuts ~380 ALUs & ~300 LUTs vs full 16b tree with zero DSP trip.
            wire signed [9:0]  w_a10 = $signed({{2{w_op_act[7]}}, w_op_act});
            wire signed [9:0]  w_a2x = $signed({w_op_act[7], w_op_act, 1'b0});

            wire signed [9:0]  w_s0  = (w_op_weight[0] ? w_a10 : 10'sd0)
                                     + (w_op_weight[1] ? w_a2x : 10'sd0);
            wire signed [9:0]  w_s1  = (w_op_weight[2] ? w_a10 : 10'sd0)
                                     + (w_op_weight[3] ? w_a2x : 10'sd0);
            wire signed [9:0]  w_s2  = (w_op_weight[4] ? w_a10 : 10'sd0)
                                     + (w_op_weight[5] ? w_a2x : 10'sd0);
            wire signed [9:0]  w_s3  = (w_op_weight[6] ? w_a10 : 10'sd0)
                                     - (w_op_weight[7] ? w_a2x : 10'sd0);

            wire signed [11:0] w_t0  = $signed({{2{w_s0[9]}}, w_s0})
                                     + $signed({w_s1, 2'b00});
            wire signed [11:0] w_t1  = $signed({{2{w_s2[9]}}, w_s2})
                                     + $signed({w_s3, 2'b00});

            assign w_product = $signed({{4{w_t0[11]}}, w_t0})
                             + $signed({w_t1, 4'b0000});
        end else begin : gen_generic_mult
            assign w_product = w_op_act * w_op_weight;
        end
    end
endgenerate

generate
    if (USE_OP_ISOL != 0) begin : gen_op_isol
        // Pre-computed weight-zero flags (removes 8-bit NOR from weight path)
        reg  r_w_active_zero;
        reg  r_w_shadow_zero;

        wire w_weight_zero;
        wire w_zero_skip;

        assign w_weight_zero = (i_swap_w) ? r_w_shadow_zero : r_w_active_zero;
        assign w_zero_skip   = (i_act == {DATA_W{1'b0}}) || w_weight_zero;

        // Clamp multiplier inputs to 0 (no post-multiplier mux for DSP packing)
        assign w_op_act      = (w_zero_skip) ? $signed({DATA_W{1'b0}})
                                             : $signed(i_act);
        assign w_op_weight   = (w_zero_skip) ? $signed({DATA_W{1'b0}})
                                             : $signed(w_used_weight);

        always @(posedge i_clk) begin
            if (!i_rst_n) begin
                r_w_active_zero <= 1'b1;
                r_w_shadow_zero <= 1'b1;
            end else if (i_datapath_en) begin
                if (i_swap_w) begin
                    r_w_active_zero <= r_w_shadow_zero;
                end
                if (i_load_w) begin
                    r_w_shadow_zero <= (i_w_col == {DATA_W{1'b0}});
                end
            end
        end
    end else begin : gen_direct
        assign w_op_act    = $signed(i_act);
        assign w_op_weight = $signed(w_used_weight);
    end
endgenerate

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
