// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : deskew_unit
// Author       : Member 2 (RTL - Ingress & Skew/Deskew)
// Created      : 2026-11-27
// Description  : Output deskew unit realigning column c via (N - 1 - c)
//                active register stages so all N INT32 partial sums exit
//                simultaneously at exact latency 2*N - 1 active cycles.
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
module deskew_unit #(
    parameter integer N     = 4,
    parameter integer ACC_W = 32
) (
    // Clocks and Resets
    input  wire               i_clk,
    input  wire               i_rst_n,

    // Control / Handshake
    input  wire               i_datapath_en,

    // Data Inputs
    input  wire [N*ACC_W-1:0] i_din_vec,

    // Data Outputs
    output wire [N*ACC_W-1:0] o_dout_vec
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
// Exposed for static elaboration check against control_fsm.META_DEPTH
/* verilator lint_off UNUSEDPARAM */
localparam integer LATENCY = 2 * N - 1;
/* verilator lint_on UNUSEDPARAM */

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Generate Loop Index
genvar c;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// None (column assignments handled inside generate blocks)

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// None (delay shift registers generated per column in Section 8)

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Inverse Triangular Delay Lines: Column c delayed by (N - 1 - c) cycles
generate
    for (c = 0; c < N; c = c + 1) begin : gen_col
        localparam integer DELAY_STAGES = N - 1 - c;
        wire [ACC_W-1:0] w_col_in;

        assign w_col_in = i_din_vec[(c + 1) * ACC_W - 1 : c * ACC_W];

        if (DELAY_STAGES == 0) begin : gen_bypass
            // Column N-1: 0-cycle direct wire
            assign o_dout_vec[(c + 1) * ACC_W - 1 : c * ACC_W] = w_col_in;
        end else begin : gen_delay_chain
            reg [ACC_W-1:0] r_shift [0:DELAY_STAGES-1];
            integer         s;

            always @(posedge i_clk) begin
                if (!i_rst_n) begin
                    for (s = 0; s < DELAY_STAGES; s = s + 1) begin
                        r_shift[s] <= {ACC_W{1'b0}};
                    end
                end else if (i_datapath_en) begin
                    r_shift[0] <= w_col_in;
                    for (s = 1; s < DELAY_STAGES; s = s + 1) begin
                        r_shift[s] <= r_shift[s - 1];
                    end
                end
            end

            assign o_dout_vec[(c + 1) * ACC_W - 1 : c * ACC_W] =
                r_shift[DELAY_STAGES - 1];
        end
    end
endgenerate

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
