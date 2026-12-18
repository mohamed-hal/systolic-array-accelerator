// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_pll_gw5a
// Author       : Team Spec2Signoff (Tang Primer 25K On-Chip Clock Generation)
// Created      : 2026-12-18
// Description  : Parameterized Gowin GW5A-LV25 PLLA clock generator deriving
//                a clean, 50% duty-cycle high-frequency SoC clock directly
//                from the Tang Primer 25K 50 MHz crystal (pin E2):
//                  f_VCO     = (50 MHz / IDIV_SEL) * MDIV_SEL   [800..1600 MHz]
//                  o_clk_soc = f_VCO / ODIV0_SEL
//                Eliminates external IBUF duty-cycle distortion (~204 MHz wall)
//                and runs the entire SoC live at 200+ MHz on hardware.
//                Includes clean SIMULATION bypass for ModelSim.
// Clock Domain : i_clk_50m -> o_clk_soc
// Reset Type   : None (self-locking on power-up; o_pll_lock gates SoC reset)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module soc_pll_gw5a #(
    parameter integer IDIV_SEL  = 1,
    parameter integer MDIV_SEL  = 26,
    parameter integer ODIV0_SEL = 6,
    parameter integer ODIV1_SEL = 26
) (
    // Clocks & Hardware DFS Turbo Request (1 = 216.67 MHz Turbo, 0 = 50 MHz Eco)
    input  wire i_clk_50m,
    input  wire i_turbo_req,

    // Generated Glitch-Free DFS Clock & Lock Status
    output wire o_clk_soc,
    output wire o_pll_lock
);

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
`ifdef SIMULATION
wire       w_unused_params;
`else
wire       w_clk_turbo;
wire       w_clk_eco;
wire       w_clkout2;
wire       w_clkout3;
wire       w_clkout4;
wire       w_clkout5;
wire       w_clkout6;
wire       w_clkfbout;
wire [7:0] w_mdrdo;
wire       w_gnd;
wire [3:0] w_dcs_sel;
`endif

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
`ifdef SIMULATION
assign w_unused_params = (IDIV_SEL != 0) & (MDIV_SEL != 0) & (ODIV0_SEL != 0) & (ODIV1_SEL != 0);
assign o_clk_soc       = i_clk_50m;
assign o_pll_lock      = w_unused_params & (i_turbo_req | ~i_turbo_req);
`else
assign w_gnd     = 1'b0;
// Strict one-hot Glitchless DCS select: bit0 = 216.667 MHz Turbo, bit1 = 50.000 MHz Eco
assign w_dcs_sel = {2'b00, ~i_turbo_req, i_turbo_req};
`endif

// ------------------------------------------------------------------------
// Sub-Module Instantiations
// ------------------------------------------------------------------------
`ifndef SIMULATION
PLLA #(
    .FCLKIN           ("50"),
    .IDIV_SEL         (IDIV_SEL),
    .FBDIV_SEL        (1),
    .CLKFB_SEL        ("INTERNAL"),
    .MDIV_SEL         (MDIV_SEL),
    .MDIV_FRAC_SEL    (0),
    .ODIV0_SEL        (ODIV0_SEL),
    .ODIV0_FRAC_SEL   (0),
    .ODIV1_SEL        (ODIV1_SEL),
    .ODIV2_SEL        (8),
    .ODIV3_SEL        (8),
    .ODIV4_SEL        (8),
    .ODIV5_SEL        (8),
    .ODIV6_SEL        (8),
    .CLKOUT0_EN       ("TRUE"),
    .CLKOUT1_EN       ("TRUE"),
    .CLKOUT2_EN       ("FALSE"),
    .CLKOUT3_EN       ("FALSE"),
    .CLKOUT4_EN       ("FALSE"),
    .CLKOUT5_EN       ("FALSE"),
    .CLKOUT6_EN       ("FALSE"),
    .CLKOUT0_DT_DIR   (1'b1),
    .CLKOUT1_DT_DIR   (1'b1),
    .CLKOUT2_DT_DIR   (1'b1),
    .CLKOUT3_DT_DIR   (1'b1),
    .CLK0_IN_SEL      (1'b0),
    .CLK0_OUT_SEL     (1'b0),
    .CLK1_IN_SEL      (1'b0),
    .CLK1_OUT_SEL     (1'b0),
    .CLK2_IN_SEL      (1'b0),
    .CLK2_OUT_SEL     (1'b0),
    .CLK3_IN_SEL      (1'b0),
    .CLK3_OUT_SEL     (1'b0),
    .CLK4_IN_SEL      (2'b00),
    .CLK4_OUT_SEL     (1'b0),
    .CLK5_IN_SEL      (1'b0),
    .CLK5_OUT_SEL     (1'b0),
    .CLK6_IN_SEL      (1'b0),
    .CLK6_OUT_SEL     (1'b0),
    .CLKOUT0_PE_COARSE(0),
    .CLKOUT0_PE_FINE  (0),
    .CLKOUT1_PE_COARSE(0),
    .CLKOUT1_PE_FINE  (0),
    .CLKOUT2_PE_COARSE(0),
    .CLKOUT2_PE_FINE  (0),
    .CLKOUT3_PE_COARSE(0),
    .CLKOUT3_PE_FINE  (0),
    .CLKOUT4_PE_COARSE(0),
    .CLKOUT4_PE_FINE  (0),
    .CLKOUT5_PE_COARSE(0),
    .CLKOUT5_PE_FINE  (0),
    .CLKOUT6_PE_COARSE(0),
    .CLKOUT6_PE_FINE  (0),
    .DE0_EN           ("FALSE"),
    .DE1_EN           ("FALSE"),
    .DE2_EN           ("FALSE"),
    .DE3_EN           ("FALSE"),
    .DE4_EN           ("FALSE"),
    .DE5_EN           ("FALSE"),
    .DE6_EN           ("FALSE"),
    .DYN_DPA_EN       ("FALSE"),
    .DYN_PE0_SEL      ("FALSE"),
    .DYN_PE1_SEL      ("FALSE"),
    .DYN_PE2_SEL      ("FALSE"),
    .DYN_PE3_SEL      ("FALSE"),
    .DYN_PE4_SEL      ("FALSE"),
    .DYN_PE5_SEL      ("FALSE"),
    .DYN_PE6_SEL      ("FALSE"),
    .RESET_I_EN       ("FALSE"),
    .RESET_O_EN       ("FALSE"),
    .LPF_CAP          (2'b00),
    .SSC_EN           ("FALSE"),
    .CLKOUT0_DT_STEP  (0),
    .CLKOUT1_DT_STEP  (0),
    .CLKOUT2_DT_STEP  (0),
    .CLKOUT3_DT_STEP  (0)
) u_plla (
    .LOCK         (o_pll_lock),
    .CLKOUT0      (w_clk_turbo),
    .CLKOUT1      (w_clk_eco),
    .CLKOUT2      (w_clkout2),
    .CLKOUT3      (w_clkout3),
    .CLKOUT4      (w_clkout4),
    .CLKOUT5      (w_clkout5),
    .CLKOUT6      (w_clkout6),
    .CLKFBOUT     (w_clkfbout),
    .MDRDO        (w_mdrdo),
    .CLKIN        (i_clk_50m),
    .CLKFB        (w_gnd),
    .RESET        (w_gnd),
    .PLLPWD       (w_gnd),
    .RESET_I      (w_gnd),
    .RESET_O      (w_gnd),
    .PSSEL        (3'b000),
    .PSDIR        (w_gnd),
    .PSPULSE      (w_gnd),
    .SSCPOL       (w_gnd),
    .SSCON        (w_gnd),
    .SSCMDSEL     (7'd0),
    .SSCMDSEL_FRAC(3'd0),
    .MDCLK        (w_gnd),
    .MDOPC        (2'b00),
    .MDAINC       (w_gnd),
    .MDWDI        (8'd0)
);

// Hard Silicon Glitch-Free Dynamic Clock Selector (GW5A DCS, UG306 §3.2):
// Hot-switches the entire SoC between 216.667 MHz Turbo (CLK0) and
// 50.000 MHz Eco Standby (CLK1) with zero glitches and zero CDC!
DCS #(
    .DCS_MODE ("RISING")
) u_dcs_dfs (
    .CLKOUT   (o_clk_soc),
    .CLKIN0   (w_clk_turbo),
    .CLKIN1   (w_clk_eco),
    .CLKIN2   (w_gnd),
    .CLKIN3   (w_gnd),
    .CLKSEL   (w_dcs_sel),
    .SELFORCE (w_gnd)
);
`endif

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
