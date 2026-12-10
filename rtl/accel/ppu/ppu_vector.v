// ============================================================================
// Project      : Systolic Array Accelerator
// Module       : ppu_vector
// Author       : Bassam Khodary
// Created      : Bassam Khodary
// Description  : Fused two-stage vector post-processing unit.
//                Processes N parallel channels through activation and quantization.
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

module ppu_vector #(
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

    input  wire [N*ACC_W-1:0]         din_vec,
    input  wire [1:0]                 act_mode,

    input  wire signed [DATA_W-1:0]   out_zp,
    input  wire [M0_W-1:0]            quant_m0,
    input  wire [SHIFT_W-1:0]         quant_shift,

    // --------------------------------------------------------------------
    // Data Outputs
    // --------------------------------------------------------------------

    output wire                       valid_out,
    output wire                       tlast_out,
    output wire [N*DATA_W-1:0]        dout_vec
);

// ------------------------------------------------------------------------
// Section 4: Parameters & Localparams
// ------------------------------------------------------------------------

// Parameters are declared in the module parameter list.

// ------------------------------------------------------------------------
// Section 5: Internal Signal Declarations
// ------------------------------------------------------------------------

// Stage 1 Control Signals

wire [N-1:0] w_valid_stage1;
wire [N-1:0] w_tlast_stage1;

// Stage 2 Control Signals

wire [N-1:0] w_valid_stage2;
wire [N-1:0] w_tlast_stage2;

// Stage 1 Datapath Signals

wire signed [ACC_W+M0_W-1:0] w_stage1_data [0:N-1];

// Stage 2 Datapath Signals

wire signed [DATA_W-1:0] w_stage2_data [0:N-1];

// Generate Loop Variable

genvar gen_i;

// ------------------------------------------------------------------------
// Section 6: Continuous Assignments
// ------------------------------------------------------------------------

// Pack Parallel Channel Outputs

// Common Control Outputs

assign valid_out = w_valid_stage2[0];
assign tlast_out = w_tlast_stage2[0];

// ------------------------------------------------------------------------
// Section 7: Combinational & Sequential always Blocks
// ------------------------------------------------------------------------

// No always blocks in this module.

// ------------------------------------------------------------------------
// Section 8: Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------

// Generate N Parallel Processing Channels

generate

    for (gen_i = 0; gen_i < N; gen_i = gen_i + 1) begin : gen_ppu_channel

        // ----------------------------------------------------------------
        // Stage 1 Instance
        // ----------------------------------------------------------------

        PPU_Stage1 #(
            .N       (N),
            .DATA_W  (DATA_W),
            .ACC_W   (ACC_W),
            .M0_W    (M0_W),
            .SHIFT_W (SHIFT_W)
        ) u_stage1 (
            .clk          (clk),
            .rst_n        (rst_n),
            .datapath_en  (datapath_en),

            .valid_in     (valid_in),
            .tlast_in     (tlast_in),

            .din_vec_1    (din_vec[gen_i*ACC_W +: ACC_W]),

            .act_mode     (act_mode),
            .quant_m0     (quant_m0),

            .valid_out    (w_valid_stage1[gen_i]),
            .tlast_out    (w_tlast_stage1[gen_i]),

            .int32_A_Mul  (w_stage1_data[gen_i])
        );

        // ----------------------------------------------------------------
        // Stage 2 Instance
        // ----------------------------------------------------------------

        PPU_Stage2 #(
            .DATA_W  (DATA_W),
            .ACC_W   (ACC_W),
            .M0_W    (M0_W),
            .SHIFT_W (SHIFT_W)
        ) u_stage2 (
            .clk          (clk),
            .rst_n        (rst_n),
            .datapath_en  (datapath_en),

            .valid_in     (w_valid_stage1[gen_i]),
            .tlast_in     (w_tlast_stage1[gen_i]),

            .int32_A_Mul  (w_stage1_data[gen_i]),

            .out_zp       (out_zp),
            .quant_shift  (quant_shift),

            .valid_out    (w_valid_stage2[gen_i]),
            .tlast_out    (w_tlast_stage2[gen_i]),

            .dout_vec_1   (w_stage2_data[gen_i])
        );

        // ----------------------------------------------------------------
        // Pack Channel Output
        // ----------------------------------------------------------------

        assign dout_vec[gen_i*DATA_W +: DATA_W] =
               w_stage2_data[gen_i];

    end

endgenerate

// ------------------------------------------------------------------------
// Section 9: endmodule & Nettype Restore
// ------------------------------------------------------------------------

endmodule

`default_nettype wire