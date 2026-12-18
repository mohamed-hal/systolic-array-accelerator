// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : systolic_array_grid
// Author       : Member 1 (RTL - Systolic Core & Gate 6 Bring-Up)
// Created      : 2026-11-27
// Description  : Parameterized N x N weight-stationary systolic array mesh
//                instantiating mac_pe cells with west-to-east activation/ctrl
//                forwarding, north-to-south partial sums, and column weights.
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
module systolic_array_grid #(
    parameter integer N           = 4,
    parameter integer DATA_W      = 8,
    parameter integer ACC_W       = 32,
    parameter integer USE_OP_ISOL = 0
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

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
// None (all parameters declared in ANSI module header)

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Horizontal Systolic Interconnects (West-to-East)
wire [DATA_W-1:0] w_act_h  [0:N-1][0:N];
wire              w_swap_h [0:N-1][0:N];
wire              w_load_h [0:N-1][0:N];

// Vertical Systolic Interconnects (North-to-South)
wire [ACC_W-1:0]  w_psum_v [0:N][0:N-1];
wire [DATA_W-1:0] w_w_col  [0:N-1];

// Generate Loop Indices
genvar            r;
genvar            c;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Boundary unpacking handled via generate blocks in Section 8

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// None (purely structural mesh of registered mac_pe cells)

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Unpack West Boundary (Column 0) and North/South Boundaries
generate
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
endgenerate

// 2D Mesh of N x N Weight-Stationary Processing Elements
generate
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
endgenerate

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
