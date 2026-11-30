// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : skew_unit
// Author       : Member 1 (RTL - Systolic Core & Alignment)
// Created      : 2026-11-27
// Description  : Parameterized triangular skew delay unit. Delays lane k
//                by k active cycles (0 .. N-1) when i_datapath_en is high.
//                Instantiated for act_skew (LANE_W=10) and w_skew (LANE_W=8).
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

// ----------------------------------------------------------------------------
// 2. Compiler Directives
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ----------------------------------------------------------------------------
// 3. Module Declaration & Port List
// ----------------------------------------------------------------------------
module skew_unit #(
    parameter integer N      = 4,
    parameter integer LANE_W = 10
) (
    // Clocks and Resets
    input  wire                i_clk,
    input  wire                i_rst_n,

    // Control / Handshake
    input  wire                i_datapath_en,

    // Data Inputs
    input  wire [N*LANE_W-1:0] i_din_vec,

    // Data Outputs
    output wire [N*LANE_W-1:0] o_dout_vec
);

// ----------------------------------------------------------------------------
// 4. Parameters & Localparams
// ----------------------------------------------------------------------------
// None

// ----------------------------------------------------------------------------
// 5. Internal Signal Declarations
// ----------------------------------------------------------------------------
genvar k;

// ----------------------------------------------------------------------------
// 6. Continuous Assignments
// ----------------------------------------------------------------------------
// None (lane assignments handled inside generate blocks)

// ----------------------------------------------------------------------------
// 7. Combinational & Sequential always Blocks
// ----------------------------------------------------------------------------
// None (delay shift registers generated per lane in Section 8)

// ----------------------------------------------------------------------------
// 8. Sub-Module Instantiations & generate Blocks
// ----------------------------------------------------------------------------
// Triangular Delay Lines: Lane k delayed by k active cycles
generate
    for (k = 0; k < N; k = k + 1) begin : gen_lane
        wire [LANE_W-1:0] w_lane_in;

        assign w_lane_in = i_din_vec[(k + 1) * LANE_W - 1 : k * LANE_W];

        if (k == 0) begin : gen_bypass
            // Lane 0: 0-cycle direct wire
            assign o_dout_vec[LANE_W-1:0] = w_lane_in;
        end else begin : gen_delay_chain
            reg [LANE_W-1:0] r_shift [0:k-1];
            integer          s;

            always @(posedge i_clk) begin
                if (!i_rst_n) begin
                    for (s = 0; s < k; s = s + 1) begin
                        r_shift[s] <= {LANE_W{1'b0}};
                    end
                end else if (i_datapath_en) begin
                    r_shift[0] <= w_lane_in;
                    for (s = 1; s < k; s = s + 1) begin
                        r_shift[s] <= r_shift[s - 1];
                    end
                end
            end

            assign o_dout_vec[(k + 1) * LANE_W - 1 : k * LANE_W] = r_shift[k - 1];
        end
    end
endgenerate

// ----------------------------------------------------------------------------
// 9. endmodule & Nettype Restore
// ----------------------------------------------------------------------------
endmodule
`default_nettype wire
