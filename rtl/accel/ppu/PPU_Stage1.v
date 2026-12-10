// ============================================================================
// Project      : Systolic Array Accelerator
// Module       : PPU_Stage1
// Author       : Bassam Khodary
// Created      : Bassam Khodary
// Description  : Stage 1 of the vector post-processing unit.
//                Performs activation and multiplication by quant_m0.
// Clock Domain : clk (frequency not specified)
// Reset Type   : Synchronous active-low (rst_n)
// ============================================================================

// ------------------------------------------------------------------------
// Section 2: Compiler Directives
// ------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Section 3: Module Declaration & Port List
// ------------------------------------------------------------------------

module PPU_Stage1 #(
    parameter N       = 4,
    parameter DATA_W  = 8,
    parameter ACC_W   = 32,
    parameter M0_W    = 16,
    parameter SHIFT_W = 5
) (
    // --------------------------------------------------------------------
    // Clocks and Resets
    // --------------------------------------------------------------------

    input  wire                       clk,
    input  wire                       rst_n,

    // --------------------------------------------------------------------
    // Control Inputs
    // --------------------------------------------------------------------

    input  wire                       datapath_en,
    input  wire                       valid_in,
    input  wire                       tlast_in,

    // --------------------------------------------------------------------
    // Data Inputs
    // --------------------------------------------------------------------

    input  wire signed [ACC_W-1:0]    din_vec_1,

    // --------------------------------------------------------------------
    // Activation and Quantization Controls
    // --------------------------------------------------------------------

    input  wire [1:0]                 act_mode,
    input  wire [M0_W-1:0]            quant_m0,

    // --------------------------------------------------------------------
    // Control Outputs
    // --------------------------------------------------------------------

    output reg                        valid_out,
    output reg                        tlast_out,

    // --------------------------------------------------------------------
    // Data Outputs
    // --------------------------------------------------------------------

    output reg signed [M0_W+ACC_W-1:0] int32_A_Mul
);

// ------------------------------------------------------------------------
// Section 4: Parameters & Localparams
// ------------------------------------------------------------------------

// Parameters are declared in the module parameter list.

// ------------------------------------------------------------------------
// Section 5: Internal Signal Declarations
// ------------------------------------------------------------------------

// Activation and Multiplication Signals

wire signed [M0_W+ACC_W-1:0] w_out_next;
wire signed [M0_W:0]         w_m0_extended;

// Combinational Activation Register

reg signed [ACC_W-1:0]       c_passed;

// ------------------------------------------------------------------------
// Section 6: Continuous Assignments
// ------------------------------------------------------------------------

// Extend Quantization Multiplier

assign w_m0_extended = $signed({1'b0, quant_m0});

// Multiplication Result

assign w_out_next = c_passed * w_m0_extended;

// ------------------------------------------------------------------------
// Section 7: Combinational & Sequential always Blocks
// ------------------------------------------------------------------------

// ------------------------------------------------------------------------
// Stage 1: Activation + Multiplication Pipeline Register
// ------------------------------------------------------------------------

always @(posedge clk) begin

    if (!rst_n) begin

        int32_A_Mul <= 0;
        valid_out   <= 1'b0;
        tlast_out   <= 1'b0;

    end
    else if (datapath_en) begin

        int32_A_Mul <= w_out_next;
        valid_out   <= valid_in;
        tlast_out   <= tlast_in;

    end

end

// ------------------------------------------------------------------------
// Activation Passing Logic
// ------------------------------------------------------------------------

always @(*) begin

    c_passed = din_vec_1;

    if (act_mode == 2'b00 || act_mode == 2'b11) begin

        c_passed = din_vec_1;

    end
    else if (act_mode == 2'b01) begin

        if (din_vec_1[ACC_W-1]) begin

            c_passed = 0;

        end
        else begin

            c_passed = din_vec_1;

        end

    end
    else if (act_mode == 2'b10) begin

        if (din_vec_1[ACC_W-1]) begin

            c_passed = din_vec_1 >>> 3;

        end
        else begin

            c_passed = din_vec_1;

        end

    end

end

// ------------------------------------------------------------------------
// Section 8: Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------

// No sub-module instantiations or generate blocks in this module.

// ------------------------------------------------------------------------
// Section 9: endmodule & Nettype Restore
// ------------------------------------------------------------------------

endmodule

`default_nettype wire