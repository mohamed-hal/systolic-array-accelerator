
// ============================================================================
// Project      : Systolic Array Accelerator
// Module       : PPU_Stage2
// Author       : Bassam Khodary
// Created      : Bassam Khodary
// Description  : Stage 2 of the vector post-processing unit.
//                Performs rounding, arithmetic shifting, zero-point addition,
//                and signed saturation.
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

module PPU_Stage2 #(
    parameter DATA_W  = 8,
    parameter ACC_W   = 32,
    parameter M0_W    = 16,
    parameter SHIFT_W = 5
) (
    // --------------------------------------------------------------------
    // Clocks and Resets
    // --------------------------------------------------------------------

    input  wire                         clk,
    input  wire                         rst_n,

    // --------------------------------------------------------------------
    // Control Inputs
    // --------------------------------------------------------------------

    input  wire                         datapath_en,
    input  wire                         valid_in,
    input  wire                         tlast_in,

    // --------------------------------------------------------------------
    // Data Inputs
    // --------------------------------------------------------------------

    input  wire signed [ACC_W+M0_W-1:0]  int32_A_Mul,

    // --------------------------------------------------------------------
    // Quantization Parameters
    // --------------------------------------------------------------------

    input  wire signed [DATA_W-1:0]     out_zp,
    input  wire [SHIFT_W-1:0]           quant_shift,

    // --------------------------------------------------------------------
    // Control Outputs
    // --------------------------------------------------------------------

    output reg                          valid_out,
    output reg                          tlast_out,

    // --------------------------------------------------------------------
    // Data Outputs
    // --------------------------------------------------------------------

    output reg signed [DATA_W-1:0]      dout_vec_1
);

// ------------------------------------------------------------------------
// Section 4: Parameters & Localparams
// ------------------------------------------------------------------------

localparam MUL_W = ACC_W + M0_W;

// Maximum and Minimum Values According to DATA_W

localparam [DATA_W-1:0] MAX_BITS =
    {1'b0, {(DATA_W-1){1'b1}}};

localparam [DATA_W-1:0] MIN_BITS =
    {1'b1, {(DATA_W-1){1'b0}}};

// ------------------------------------------------------------------------
// Section 5: Internal Signal Declarations
// ------------------------------------------------------------------------

// Sign-Extended Clamping Limits

wire signed [MUL_W-1:0] w_max_value;
wire signed [MUL_W-1:0] w_min_value;

// Rounding Signals

wire signed [MUL_W-1:0] w_round_value;
wire signed [MUL_W-1:0] w_rounded_value;

// Shift and Zero-Point Signals

wire signed [MUL_W-1:0] w_shifted_value;
wire signed [MUL_W-1:0] w_zero_point_value;
wire signed [MUL_W-1:0] w_shifted_zp_value;

// ------------------------------------------------------------------------
// Section 6: Continuous Assignments
// ------------------------------------------------------------------------

// Sign Extension of Clamping Limits

assign w_max_value =
    {{(MUL_W-DATA_W){1'b0}}, MAX_BITS};

assign w_min_value =
    {{(MUL_W-DATA_W){1'b1}}, MIN_BITS};

// ------------------------------------------------------------------------
// 1. Round-Half-Up
// ------------------------------------------------------------------------

assign w_round_value =
    (quant_shift > 0) ?
    ({{(MUL_W-1){1'b0}}, 1'b1} << (quant_shift - 1)) :
    {MUL_W{1'b0}};

assign w_rounded_value = int32_A_Mul + w_round_value;

// ------------------------------------------------------------------------
// 2. Arithmetic Right Shift
// ------------------------------------------------------------------------

assign w_shifted_value = w_rounded_value >>> quant_shift;

// ------------------------------------------------------------------------
// 3. Sign Extension of Zero Point
// ------------------------------------------------------------------------

assign w_zero_point_value =
    {{(MUL_W-DATA_W){out_zp[DATA_W-1]}}, out_zp};

// Zero-Point Addition

assign w_shifted_zp_value =
    w_shifted_value + w_zero_point_value;

// ------------------------------------------------------------------------
// Section 7: Combinational & Sequential always Blocks
// ------------------------------------------------------------------------

// ------------------------------------------------------------------------
// 4. Saturation + Sequential Logic
// ------------------------------------------------------------------------

always @(posedge clk) begin

    if (!rst_n) begin

        dout_vec_1 <= 0;
        valid_out  <= 1'b0;
        tlast_out  <= 1'b0;

    end
    else if (datapath_en) begin

        // Clamping

        if (w_shifted_zp_value > w_max_value)
            dout_vec_1 <= MAX_BITS;

        else if (w_shifted_zp_value < w_min_value)
            dout_vec_1 <= MIN_BITS;

        else
            dout_vec_1 <= w_shifted_zp_value[DATA_W-1:0];

        // Control Signals

        valid_out <= valid_in;
        tlast_out <= tlast_in;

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
