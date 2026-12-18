// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : systolic_accelerator_top
// Author       : Mohamed Hal - Member 3 (RTL - K-Tiling Accum & Accel Top)
// Created      : 2026-12-10
// Description  : Top-level wrapper for the 2D weight-stationary systolic array
//                AI accelerator integrating Modules 1-11 (AXI4-Lite control,
//                dual AXI4-Stream ingress, skew/grid/deskew, K-tile accum,
//                2-stage vector PPU, and standalone AXI4-Stream egress IP).
// Clock Domain : i_clk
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
module systolic_accelerator_top #(
    parameter integer N             = 4,
    parameter integer DATA_W        = 8,
    parameter integer ACC_W         = 32,
    parameter integer MAX_TILE_ROWS = 16,
    parameter integer ROW_ADDR_W    = $clog2(MAX_TILE_ROWS),
    parameter integer ROW_CNT_W     = $clog2(MAX_TILE_ROWS + 1),
    parameter integer TK_W          = 8,
    parameter integer TM_W          = 8,
    parameter integer TP_W          = 8,
    parameter integer M0_W          = 16,
    parameter integer SHIFT_W       = 5,
    parameter integer EGRESS_FIFO_D = 3,
    parameter integer AXIL_AW       = 6,
    parameter integer AXIL_DW       = 32,
    parameter integer USE_OP_ISOL   = 0,
    parameter integer USE_DCE_CG    = 0
) (
    // Clocks and Resets
    input  wire                   i_clk,
    input  wire                   i_rst_n,

    // Control / Handshake (AXI4-Lite Slave & AXI4-Stream Ingress/Egress)
    input  wire                   i_s_axil_awvalid,
    output wire                   o_s_axil_awready,
    input  wire                   i_s_axil_wvalid,
    output wire                   o_s_axil_wready,
    output wire                   o_s_axil_bvalid,
    input  wire                   i_s_axil_bready,
    input  wire                   i_s_axil_arvalid,
    output wire                   o_s_axil_arready,
    output wire                   o_s_axil_rvalid,
    input  wire                   i_s_axil_rready,
    input  wire                   i_s_axis_act_tvalid,
    input  wire                   i_s_axis_act_tlast,
    output wire                   o_s_axis_act_tready,
    input  wire                   i_s_axis_w_tvalid,
    input  wire                   i_s_axis_w_tlast,
    input  wire                   i_s_axis_w_tuser,
    output wire                   o_s_axis_w_tready,
    output wire                   o_m_axis_out_tvalid,
    output wire                   o_m_axis_out_tlast,
    input  wire                   i_m_axis_out_tready,

    // Data Inputs
    input  wire [AXIL_AW-1:0]     i_s_axil_awaddr,
    input  wire [AXIL_DW-1:0]     i_s_axil_wdata,
    input  wire [(AXIL_DW/8)-1:0] i_s_axil_wstrb,
    input  wire [AXIL_AW-1:0]     i_s_axil_araddr,
    input  wire [N*DATA_W-1:0]    i_s_axis_act_tdata,
    input  wire [N*DATA_W-1:0]    i_s_axis_w_tdata,

    // Data Outputs
    output wire [AXIL_DW-1:0]     o_s_axil_rdata,
    output wire [N*DATA_W-1:0]    o_m_axis_out_tdata,

    // Status / Error / Interrupt Outputs
    output wire [1:0]             o_s_axil_bresp,
    output wire [1:0]             o_s_axil_rresp,
    output wire                   o_done_irq,
    output wire                   o_busy_flag
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    localparam integer             ACT_LANE_W      = DATA_W + 2;
    localparam integer             PIPE_DEEP       = 1;
    localparam integer             USE_GW5A_DSP    = ((N == 4) && (DATA_W == 8)) ? 1 : 0;
    localparam integer             PPU_EXTRA_PIPE  = (PIPE_DEEP != 0) ? 5 : 0;
    localparam integer             EFF_EGRESS_D    = (PIPE_DEEP != 0) ? 4 : EGRESS_FIFO_D;
    // Exact lossless internal systolic partial-sum width for N rows of signed
    // DATA_W x DATA_W products starting from 0: max = N * 2^(2*DATA_W - 2),
    // fitting in (2*DATA_W + $clog2(N)) signed bits (18b for N=4, 19b for N=8).
    // Cuts 14 adder/FF bits per PE & deskew stage and unlocks GW5A hard DSP MAC.
    localparam integer             GRID_PSUM_RAW_W = (2 * DATA_W) + ((N > 1) ? $clog2(N) : 1);
    localparam integer             GRID_PSUM_W     = (GRID_PSUM_RAW_W < ACC_W) ? GRID_PSUM_RAW_W : ACC_W;
    localparam [N*GRID_PSUM_W-1:0] PSUM_TOP_ZERO   = {(N * GRID_PSUM_W){1'b0}};

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // AXI4-Lite Register Bus (M10 <-> M11)
    wire                       w_reg_wr_en;
    wire [AXIL_AW-1:0]         w_reg_wr_addr;
    wire [AXIL_DW-1:0]         w_reg_wr_data;
    wire [(AXIL_DW/8)-1:0]     w_reg_wr_strb;
    wire                       w_reg_rd_en;
    wire [AXIL_AW-1:0]         w_reg_rd_addr;
    wire [AXIL_DW-1:0]         w_reg_rd_data;
    wire                       w_reg_wr_err;
    wire                       w_reg_rd_err;

    // Register File <-> Control FSM & PPU Configuration
    wire                       w_start_pulse;
    wire                       w_soft_rst;
    wire                       w_fsm_busy;
    wire                       w_fsm_done;
    wire                       w_fsm_tile_done_pulse;
    wire                       w_stall_flag;
    wire [31:0]                w_fsm_cycle_cnt;
    wire [31:0]                w_fsm_active_cyc_cnt;
    wire [TK_W-1:0]            w_cfg_tk;
    wire [ROW_CNT_W-1:0]       w_cfg_m_rows;
    wire [TM_W-1:0]            w_cfg_tm;
    wire [TP_W-1:0]            w_cfg_tp;
    wire [1:0]                 w_act_mode;
    wire                       w_bias_en;
    wire [DATA_W-1:0]          w_out_zp;
    wire [M0_W-1:0]            w_quant_m0;
    wire [SHIFT_W-1:0]         w_quant_shift;

    // Ingress & Sequencer Handshakes (M7 <-> M9)
    wire                       w_fsm_act_pop;
    wire                       w_fsm_w_pop;
    wire                       w_load_bias_en;
    wire                       w_act_valid;
    wire                       w_act_last;
    wire                       w_w_valid;
    wire                       w_bias_done;
    wire [N*DATA_W-1:0]        w_act_vec;
    wire [N*DATA_W-1:0]        w_w_vec;
    wire [N*ACC_W-1:0]         w_bias_vec;

    // Unified Datapath Enable & Internal Egress Flow Control (M8 <-> M9)
    wire                       w_datapath_en;
    wire                       w_pipe_en;
    wire                       w_egress_pending;
    wire                       w_egress_ack;

    // 1-Cycle Registered Datapath-Enable Pipeline Cut (PIPE_DEEP=1):
    // Dedicated preserved per-block enable FFs keep fanout small so Gowin PnR
    // keeps every CE net in fast local routing (never PRIMARY/LW global nets!).
    wire                       w_core_dp_en;
    wire                       w_grid_dp_en;
    wire                       w_dsk_dp_en;
    wire                       w_acc_dp_en;
    wire                       w_acc_pipe_en;
    wire                       w_ppu_dp_en;
    wire                       w_master_dp_en;
    wire [N*DATA_W-1:0]        w_core_act_vec;
    wire [N*DATA_W-1:0]        w_core_w_vec;
    wire [N-1:0]               w_core_load_w_ctrl;
    wire [N-1:0]               w_core_swap_w_ctrl;
    wire                       w_core_load_w_raw;
    wire                       w_core_swap_w_raw;
    wire                       w_core_acc_valid;
    wire                       w_core_acc_first_k;
    wire                       w_core_acc_first_k_pre1;
    wire                       w_core_acc_last_k;
    wire                       w_core_acc_tlast;
    wire [ROW_ADDR_W-1:0]      w_core_acc_row_idx;
    wire [ROW_ADDR_W-1:0]      w_core_acc_row_idx_pre2;

    // Skew, Systolic Grid, and Deskew Interconnects (M2, M3, M4)
    wire [N-1:0]               w_load_w_ctrl;
    wire [N-1:0]               w_swap_w_ctrl;
    wire                       w_load_w_raw;
    wire                       w_swap_w_raw;
    wire [N*ACT_LANE_W-1:0]    w_act_skew_din;
    wire [N*ACT_LANE_W-1:0]    w_act_skew_dout;
    wire [N*DATA_W-1:0]        w_grid_act_vec;
    wire [N-1:0]               w_grid_load_w_vec;
    wire [N-1:0]               w_grid_swap_w_vec;
    wire [N*DATA_W-1:0]        w_grid_w_col_vec;
    wire [N*GRID_PSUM_W-1:0]   w_grid_psum_bot_vec;
    wire [N*GRID_PSUM_W-1:0]   w_deskew_out_narrow;
    wire [N*ACC_W-1:0]         w_deskew_out;

    // Accumulator, PPU, and Egress Datapath Interconnects (M5, M6, M8, M9)
    wire                       w_acc_valid;
    wire                       w_acc_first_k;
    wire                       w_acc_first_k_pre1;
    wire                       w_acc_last_k;
    wire                       w_acc_tlast;
    wire [ROW_ADDR_W-1:0]      w_acc_row_idx;
    wire [ROW_ADDR_W-1:0]      w_acc_row_idx_pre2;
    wire                       w_ppu_valid_in;
    wire                       w_ppu_tlast_in;
    wire [N*ACC_W-1:0]         w_ppu_data_in;
    wire                       w_ppu_valid_out;
    wire                       w_ppu_tlast_out;
    wire [N*DATA_W-1:0]        w_ppu_data_out;

    // Hard Silicon Clock-Tree Gating (GW5A DCE) for Heavy Compute Core
    wire                       w_clk_dp;
    reg  [1:0]                 r_cg_tail;
    wire                       w_dp_clk_en;
    (* syn_maxfan = 24 *) reg  r_dp_rst_n;
    wire                       w_dp_rst_n;

    // Generate Loop Index
    genvar                     r;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // Live STATUS[0] busy flag exported at top level
    assign o_busy_flag = w_fsm_busy;

    // Keep gated compute clock alive during reset, start, busy, and 2-cycle drain tail;
    // freezes clock tree (0 MHz) across u_grid/u_deskew/u_accum/u_ppu during idle!
    always @(posedge i_clk) begin
        if (!i_rst_n || w_soft_rst || w_start_pulse || w_fsm_busy) begin
            r_cg_tail <= 2'b11;
        end else if (r_cg_tail != 2'b00) begin
            r_cg_tail <= r_cg_tail - 2'b01;
        end
    end
    assign w_dp_clk_en = (!i_rst_n) || w_soft_rst || w_start_pulse || w_fsm_busy || (r_cg_tail != 2'b00);

    generate
        if ((PIPE_DEEP != 0) && (USE_DCE_CG != 0)) begin : gen_dp_dce
`ifndef SIMULATION
            DCE u_dp_dce (
                .CLKIN  (i_clk),
                .CE     (w_dp_clk_en),
                .CLKOUT (w_clk_dp)
            );
            // Local reset register inside w_clk_dp domain (0 cross-clock reset skew!)
            always @(posedge w_clk_dp or negedge i_rst_n) begin
                if (!i_rst_n) r_dp_rst_n <= 1'b0;
                else          r_dp_rst_n <= 1'b1;
            end
            assign w_dp_rst_n = r_dp_rst_n;
`else
            /* verilator lint_off UNUSED */
            wire w_unused_cg = w_dp_clk_en;
            /* verilator lint_on UNUSED */
            assign w_clk_dp   = i_clk;
            always @(posedge i_clk) r_dp_rst_n <= i_rst_n;
            assign w_dp_rst_n = i_rst_n & (r_dp_rst_n | ~r_dp_rst_n);
`endif
        end else begin : gen_dp_direct_clk
            /* verilator lint_off UNUSED */
            wire w_unused_cg = w_dp_clk_en;
            /* verilator lint_on UNUSED */
            assign w_clk_dp   = i_clk;
            always @(posedge i_clk) r_dp_rst_n <= i_rst_n;
            assign w_dp_rst_n = i_rst_n & (r_dp_rst_n | ~r_dp_rst_n);
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Combinational & Sequential always Blocks
    // ------------------------------------------------------------------------
    generate
        if (PIPE_DEEP != 0) begin : gen_dp_en_pipe
            (* syn_preserve = 1 *) (* syn_maxfan = 32 *) reg r_dp_en_d1;
            (* syn_preserve = 1 *) (* syn_maxfan = 32 *) reg r_dp_en_grid_d1;
            (* syn_preserve = 1 *) (* syn_maxfan = 32 *) reg r_dp_en_dsk_d1;
            (* syn_preserve = 1 *) (* syn_maxfan = 32 *) reg r_dp_en_acc_d1;
            (* syn_preserve = 1 *) (* syn_maxfan = 32 *) reg r_pipe_en_acc_d1;
            (* syn_preserve = 1 *) (* syn_maxfan = 32 *) reg r_pipe_en_d1;
            reg                                        r_master_pipe_en_d1;
            reg [N*DATA_W-1:0]                         r_act_vec_d1;
            reg [N*DATA_W-1:0]                         r_w_vec_d1;
            reg [N-1:0]                                r_load_w_ctrl_d1;
            reg [N-1:0]                                r_swap_w_ctrl_d1;
            reg                                        r_load_w_raw_d1;
            reg                                        r_swap_w_raw_d1;
            reg                                        r_acc_valid_d1;
            reg                                        r_acc_first_k_d1;
            reg                                        r_acc_first_k_pre1_d1;
            reg                                        r_acc_last_k_d1;
            reg                                        r_acc_tlast_d1;
            reg [ROW_ADDR_W-1:0]                       r_acc_row_idx_d1;
            reg [ROW_ADDR_W-1:0]                       r_acc_row_idx_pre2_d1;

            // Dedicated always-on enable FF for u_axis_master (stays strictly in i_clk domain!)
            always @(posedge i_clk) begin
                if (!i_rst_n || w_soft_rst) begin
                    r_master_pipe_en_d1 <= !i_rst_n ? 1'b1 : 1'b0;
                end else begin
                    r_master_pipe_en_d1 <= w_pipe_en && w_fsm_busy;
                end
            end

            // All compute-core pipeline-cut registers live inside DCE-gated w_clk_dp domain
            // -> ZERO high-fanout CE nets cross w_clk_soc -> w_clk_dp!
            always @(posedge w_clk_dp) begin
                if (!w_dp_rst_n) begin
                    r_dp_en_d1      <= 1'b0;
                    r_dp_en_grid_d1 <= 1'b0;
                    r_dp_en_dsk_d1  <= 1'b0;
                    r_dp_en_acc_d1  <= 1'b0;
                end else begin
                    r_dp_en_d1      <= w_datapath_en;
                    r_dp_en_grid_d1 <= w_datapath_en;
                    r_dp_en_dsk_d1  <= w_datapath_en;
                    r_dp_en_acc_d1  <= w_datapath_en;
                end
            end

            always @(posedge w_clk_dp) begin
                if (!w_dp_rst_n || w_soft_rst) begin
                    r_pipe_en_acc_d1 <= !w_dp_rst_n ? 1'b1 : 1'b0;
                    r_pipe_en_d1     <= !w_dp_rst_n ? 1'b1 : 1'b0;
                    r_load_w_ctrl_d1 <= {N{1'b0}};
                    r_swap_w_ctrl_d1 <= {N{1'b0}};
                    r_load_w_raw_d1  <= 1'b0;
                    r_swap_w_raw_d1  <= 1'b0;
                    r_acc_valid_d1   <= 1'b0;
                end else begin
                    // Gate PPU/Accum egress CE with w_fsm_busy -> shuts off 4x MULT27X36
                    // DSPs + 264 PPU/Accum FFs during accelerator idle (0 cycle/timing cost!)
                    r_pipe_en_acc_d1 <= w_pipe_en && w_fsm_busy;
                    r_pipe_en_d1     <= w_pipe_en && w_fsm_busy;
                    r_load_w_ctrl_d1 <= w_load_w_ctrl;
                    r_swap_w_ctrl_d1 <= w_swap_w_ctrl;
                    r_load_w_raw_d1  <= w_load_w_raw;
                    r_swap_w_raw_d1  <= w_swap_w_raw;
                    r_acc_valid_d1   <= w_acc_valid;
                end
            end

            always @(posedge w_clk_dp) begin
                r_act_vec_d1          <= w_act_vec;
                r_w_vec_d1            <= w_w_vec;
                r_acc_first_k_d1      <= w_acc_first_k;
                r_acc_first_k_pre1_d1 <= w_acc_first_k_pre1;
                r_acc_last_k_d1       <= w_acc_last_k;
                r_acc_tlast_d1        <= w_acc_tlast;
                r_acc_row_idx_d1      <= w_acc_row_idx;
                r_acc_row_idx_pre2_d1 <= w_acc_row_idx_pre2;
            end

            assign w_core_dp_en            = r_dp_en_d1;
            assign w_grid_dp_en            = r_dp_en_grid_d1;
            assign w_dsk_dp_en             = r_dp_en_dsk_d1;
            assign w_acc_dp_en             = r_dp_en_acc_d1;
            assign w_acc_pipe_en           = r_pipe_en_acc_d1;
            assign w_ppu_dp_en             = r_pipe_en_d1;
            assign w_master_dp_en          = r_master_pipe_en_d1;
            assign w_core_act_vec          = r_act_vec_d1;
            assign w_core_w_vec            = r_w_vec_d1;
            assign w_core_load_w_ctrl      = r_load_w_ctrl_d1;
            assign w_core_swap_w_ctrl      = r_swap_w_ctrl_d1;
            assign w_core_load_w_raw       = r_load_w_raw_d1;
            assign w_core_swap_w_raw       = r_swap_w_raw_d1;
            assign w_core_acc_valid        = r_acc_valid_d1;
            assign w_core_acc_first_k      = r_acc_first_k_d1;
            assign w_core_acc_first_k_pre1 = r_acc_first_k_pre1_d1;
            assign w_core_acc_last_k       = r_acc_last_k_d1;
            assign w_core_acc_tlast        = r_acc_tlast_d1;
            assign w_core_acc_row_idx      = r_acc_row_idx_d1;
            assign w_core_acc_row_idx_pre2 = r_acc_row_idx_pre2_d1;
        end else begin : gen_dp_en_direct
            assign w_core_dp_en            = w_datapath_en;
            assign w_grid_dp_en            = w_datapath_en;
            assign w_dsk_dp_en             = w_datapath_en;
            assign w_acc_dp_en             = w_datapath_en;
            assign w_acc_pipe_en           = w_datapath_en;
            assign w_ppu_dp_en             = w_datapath_en;
            assign w_master_dp_en          = w_datapath_en;
            assign w_core_act_vec          = w_act_vec;
            assign w_core_w_vec            = w_w_vec;
            assign w_core_load_w_ctrl      = w_load_w_ctrl;
            assign w_core_swap_w_ctrl      = w_swap_w_ctrl;
            assign w_core_load_w_raw       = w_load_w_raw;
            assign w_core_swap_w_raw       = w_swap_w_raw;
            assign w_core_acc_valid        = w_acc_valid;
            assign w_core_acc_first_k      = w_acc_first_k;
            assign w_core_acc_first_k_pre1 = w_acc_first_k_pre1;
            assign w_core_acc_last_k       = w_acc_last_k;
            assign w_core_acc_tlast        = w_acc_tlast;
            assign w_core_acc_row_idx      = w_acc_row_idx;
            assign w_core_acc_row_idx_pre2 = w_acc_row_idx_pre2;
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Sub-Module Instantiations & generate Blocks
    // ------------------------------------------------------------------------
    // Activation Skew: bypassed in 8-DSP cascaded mode (rows 0+1 enter DSP0
    // together and rows 2+3 enter DSP1 +1 cyc later); kept for generic N!=4.
    generate
        if (USE_GW5A_DSP == 0) begin : gen_act_skew_mesh
            /* verilator lint_off UNUSED */
            wire w_unused_raw = &{1'b0, w_core_load_w_raw, w_core_swap_w_raw};
            /* verilator lint_on UNUSED */
            for (r = 0; r < N; r = r + 1) begin : gen_act_lane
                assign w_act_skew_din[r*ACT_LANE_W +: ACT_LANE_W] = {
                    w_core_load_w_ctrl[r],
                    w_core_swap_w_ctrl[r],
                    w_core_act_vec[r*DATA_W +: DATA_W]
                };

                assign w_grid_act_vec[r*DATA_W +: DATA_W] =
                       w_act_skew_dout[r*ACT_LANE_W +: DATA_W];
                assign w_grid_swap_w_vec[r] =
                       w_act_skew_dout[(r*ACT_LANE_W) + DATA_W];
                assign w_grid_load_w_vec[r] =
                       w_act_skew_dout[(r*ACT_LANE_W) + DATA_W + 1];
            end

            skew_unit #(
                .N      (N),
                .LANE_W (ACT_LANE_W)
            ) u_act_skew (
                .i_clk         (i_clk),
                .i_rst_n       (i_rst_n),
                .i_datapath_en (w_core_dp_en),
                .i_din_vec     (w_act_skew_din),
                .o_dout_vec    (w_act_skew_dout)
            );
        end else begin : gen_act_direct_dsp
            /* verilator lint_off UNUSED */
            wire w_unused_ctrl = &{1'b0, w_core_load_w_ctrl, w_core_swap_w_ctrl};
            /* verilator lint_on UNUSED */
            assign w_act_skew_din    = {(N * ACT_LANE_W){1'b0}};
            assign w_act_skew_dout   = {(N * ACT_LANE_W){1'b0}};
            assign w_grid_act_vec    = w_core_act_vec;
            assign w_grid_swap_w_vec = {N{w_core_swap_w_raw}};
            assign w_grid_load_w_vec = {N{w_core_load_w_raw}};
        end
    endgenerate

    // Module 10: Shared AXI4-Lite Slave Bridge
    axi_lite_slave_if #(
        .AXIL_AW (AXIL_AW),
        .AXIL_DW (AXIL_DW)
    ) u_axil_if (
        .i_clk            (i_clk),
        .i_rst_n          (i_rst_n),
        .i_s_axil_awvalid (i_s_axil_awvalid),
        .o_s_axil_awready (o_s_axil_awready),
        .i_s_axil_wvalid  (i_s_axil_wvalid),
        .o_s_axil_wready  (o_s_axil_wready),
        .o_s_axil_bvalid  (o_s_axil_bvalid),
        .i_s_axil_bready  (i_s_axil_bready),
        .i_s_axil_arvalid (i_s_axil_arvalid),
        .o_s_axil_arready (o_s_axil_arready),
        .o_s_axil_rvalid  (o_s_axil_rvalid),
        .i_s_axil_rready  (i_s_axil_rready),
        .o_reg_wr_en      (w_reg_wr_en),
        .i_reg_wr_err     (w_reg_wr_err),
        .o_reg_rd_en      (w_reg_rd_en),
        .i_reg_rd_err     (w_reg_rd_err),
        .i_s_axil_awaddr  (i_s_axil_awaddr),
        .i_s_axil_wdata   (i_s_axil_wdata),
        .i_s_axil_wstrb   (i_s_axil_wstrb),
        .i_s_axil_araddr  (i_s_axil_araddr),
        .i_reg_rd_data    (w_reg_rd_data),
        .o_s_axil_rdata   (o_s_axil_rdata),
        .o_reg_wr_addr    (w_reg_wr_addr),
        .o_reg_wr_data    (w_reg_wr_data),
        .o_reg_wr_strb    (w_reg_wr_strb),
        .o_reg_rd_addr    (w_reg_rd_addr),
        .o_s_axil_bresp   (o_s_axil_bresp),
        .o_s_axil_rresp   (o_s_axil_rresp)
    );

    // Module 11: Accelerator MMIO Configuration & Performance Register Bank
    accel_reg_file #(
        .N             (N),
        .AXIL_AW       (AXIL_AW),
        .AXIL_DW       (AXIL_DW),
        .DATA_W        (DATA_W),
        .TK_W          (TK_W),
        .TM_W          (TM_W),
        .TP_W          (TP_W),
        .MAX_TILE_ROWS (MAX_TILE_ROWS),
        .ROW_CNT_W     (ROW_CNT_W),
        .M0_W          (M0_W),
        .SHIFT_W       (SHIFT_W)
    ) u_reg_file (
        .i_clk                 (i_clk),
        .i_rst_n               (i_rst_n),
        .i_reg_wr_en           (w_reg_wr_en),
        .i_reg_wr_strb         (w_reg_wr_strb),
        .i_reg_rd_en           (w_reg_rd_en),
        .o_reg_wr_err          (w_reg_wr_err),
        .o_reg_rd_err          (w_reg_rd_err),
        .i_fsm_busy            (w_fsm_busy),
        .i_fsm_done            (w_fsm_done),
        .i_fsm_tile_done_pulse (w_fsm_tile_done_pulse),
        .i_stall_flag          (w_stall_flag),
        .o_start_pulse         (w_start_pulse),
        .o_soft_rst            (w_soft_rst),
        .i_reg_wr_addr         (w_reg_wr_addr),
        .i_reg_wr_data         (w_reg_wr_data),
        .i_reg_rd_addr         (w_reg_rd_addr),
        .i_fsm_cycle_cnt       (w_fsm_cycle_cnt),
        .i_fsm_active_cyc_cnt  (w_fsm_active_cyc_cnt),
        .o_reg_rd_data         (w_reg_rd_data),
        .o_cfg_tk              (w_cfg_tk),
        .o_cfg_m_rows          (w_cfg_m_rows),
        .o_cfg_tm              (w_cfg_tm),
        .o_cfg_tp              (w_cfg_tp),
        .o_act_mode            (w_act_mode),
        .o_bias_en             (w_bias_en),
        .o_out_zp              (w_out_zp),
        .o_quant_m0            (w_quant_m0),
        .o_quant_shift         (w_quant_shift),
        .o_done_irq            (o_done_irq)
    );

    // Module 9: Multi-Tile & K-Tiling Sequencer + (2*N - 1) Metadata Pipe
    control_fsm #(
        .N             (N),
        .TK_W          (TK_W),
        .TM_W          (TM_W),
        .TP_W          (TP_W),
        .MAX_TILE_ROWS (MAX_TILE_ROWS),
        .ROW_ADDR_W    (ROW_ADDR_W),
        .ROW_CNT_W     (ROW_CNT_W),
        .EXTRA_PIPE    (PPU_EXTRA_PIPE)
    ) u_fsm (
        .i_clk              (i_clk),
        .i_rst_n            (i_rst_n),
        .i_soft_rst         (w_soft_rst),
        .i_start_pulse      (w_start_pulse),
        .i_bias_en          (w_bias_en),
        .i_act_valid        (w_act_valid),
        .i_act_last         (w_act_last),
        .i_w_valid          (w_w_valid),
        .i_bias_done        (w_bias_done),
        .i_pipe_en          (w_pipe_en),
        .i_egress_pending   (w_egress_pending),
        .o_datapath_en      (w_datapath_en),
        .o_fsm_act_pop      (w_fsm_act_pop),
        .o_fsm_w_pop        (w_fsm_w_pop),
        .o_load_bias_en     (w_load_bias_en),
        .o_load_w_ctrl      (w_load_w_ctrl),
        .o_swap_w_ctrl      (w_swap_w_ctrl),
        .o_load_w_raw       (w_load_w_raw),
        .o_swap_w_raw       (w_swap_w_raw),
        .o_acc_valid        (w_acc_valid),
        .o_acc_first_k      (w_acc_first_k),
        .o_acc_first_k_pre1 (w_acc_first_k_pre1),
        .o_acc_last_k       (w_acc_last_k),
        .o_acc_tlast        (w_acc_tlast),
        .o_egress_ack       (w_egress_ack),
        .i_cfg_tk           (w_cfg_tk),
        .i_cfg_m_rows       (w_cfg_m_rows),
        .i_cfg_tm           (w_cfg_tm),
        .i_cfg_tp           (w_cfg_tp),
        .o_acc_row_idx      (w_acc_row_idx),
        .o_acc_row_idx_pre2 (w_acc_row_idx_pre2),
        .o_busy             (w_fsm_busy),
        .o_done             (w_fsm_done),
        .o_tile_done_pulse  (w_fsm_tile_done_pulse),
        .o_stall_flag       (w_stall_flag),
        .o_cycle_cnt        (w_fsm_cycle_cnt),
        .o_active_cyc_cnt   (w_fsm_active_cyc_cnt)
    );

    // Module 7: Dual-Channel AXI4-Stream Ingress & 4-Beat Bias Collector
    axi_stream_slave_if #(
        .N      (N),
        .DATA_W (DATA_W),
        .ACC_W  (ACC_W)
    ) u_axis_slave (
        .i_clk               (i_clk),
        .i_rst_n             (i_rst_n),
        .i_soft_rst          (w_soft_rst),
        .i_bias_en           (w_bias_en),
        .i_s_axis_act_tvalid (i_s_axis_act_tvalid),
        .i_s_axis_act_tlast  (i_s_axis_act_tlast),
        .o_s_axis_act_tready (o_s_axis_act_tready),
        .i_s_axis_w_tvalid   (i_s_axis_w_tvalid),
        .i_s_axis_w_tlast    (i_s_axis_w_tlast),
        .i_s_axis_w_tuser    (i_s_axis_w_tuser),
        .o_s_axis_w_tready   (o_s_axis_w_tready),
        .i_fsm_act_pop       (w_fsm_act_pop),
        .i_fsm_w_pop         (w_fsm_w_pop),
        .i_load_bias_en      (w_load_bias_en),
        .o_act_valid         (w_act_valid),
        .o_act_last          (w_act_last),
        .o_w_valid           (w_w_valid),
        /* verilator lint_off PINCONNECTEMPTY */
        .o_w_last            (/* unconnected */),
        /* verilator lint_on PINCONNECTEMPTY */
        .o_bias_done         (w_bias_done),
        .i_s_axis_act_tdata  (i_s_axis_act_tdata),
        .i_s_axis_w_tdata    (i_s_axis_w_tdata),
        .o_act_vec           (w_act_vec),
        .o_w_vec             (w_w_vec),
        .o_bias_vec          (w_bias_vec)
    );

    // Module 3 (Weight Column Skew): Delays column c by c active cycles
    skew_unit #(
        .N      (N),
        .LANE_W (DATA_W)
    ) u_w_skew (
        .i_clk         (w_clk_dp),
        .i_rst_n       (w_dp_rst_n),
        .i_datapath_en (w_core_dp_en),
        .i_din_vec     (w_core_w_vec),
        .o_dout_vec    (w_grid_w_col_vec)
    );

    // Module 2: N x N Weight-Stationary Systolic Array Grid (8-DSP cascade for N=4)
    systolic_array_grid #(
        .N            (N),
        .DATA_W       (DATA_W),
        .ACC_W        (GRID_PSUM_W),
        .USE_OP_ISOL  (USE_OP_ISOL),
        .USE_GW5A_DSP (USE_GW5A_DSP)
    ) u_grid (
        .i_clk          (w_clk_dp),
        .i_rst_n        (w_dp_rst_n),
        .i_datapath_en  (w_grid_dp_en),
        .i_swap_w_vec   (w_grid_swap_w_vec),
        .i_load_w_vec   (w_grid_load_w_vec),
        .i_act_vec      (w_grid_act_vec),
        .i_w_col_vec    (w_grid_w_col_vec),
        .i_psum_top_vec (PSUM_TOP_ZERO),
        .o_psum_bot_vec (w_grid_psum_bot_vec)
    );

    // Module 4: Output Deskew Unit (aligns columns in 2*N - 1 active cycles)
    deskew_unit #(
        .N     (N),
        .ACC_W (GRID_PSUM_W)
    ) u_deskew (
        .i_clk         (w_clk_dp),
        .i_rst_n       (w_dp_rst_n),
        .i_datapath_en (w_dsk_dp_en),
        .i_din_vec     (w_grid_psum_bot_vec),
        .o_dout_vec    (w_deskew_out_narrow)
    );

    // Lossless sign-extension from internal GRID_PSUM_W to full ACC_W before u_accum
    generate
        for (r = 0; r < N; r = r + 1) begin : gen_deskew_sext
            if (ACC_W > GRID_PSUM_W) begin : gen_ext
                assign w_deskew_out[r*ACC_W +: ACC_W] = {
                    {(ACC_W - GRID_PSUM_W){w_deskew_out_narrow[(r + 1) * GRID_PSUM_W - 1]}},
                    w_deskew_out_narrow[r*GRID_PSUM_W +: GRID_PSUM_W]
                };
            end else begin : gen_direct
                assign w_deskew_out[r*ACC_W +: ACC_W] =
                    w_deskew_out_narrow[r*GRID_PSUM_W +: ACC_W];
            end
        end
    endgenerate

    // Module 5: K-Tiling Accumulator & Bias Adder (4x SDPB OREG when PIPE_DEEP=1)
    accum_bank #(
        .N             (N),
        .ACC_W         (ACC_W),
        .MAX_TILE_ROWS (MAX_TILE_ROWS),
        .ROW_ADDR_W    (ROW_ADDR_W),
        .PIPE_DEEP     (PIPE_DEEP)
    ) u_accum (
        .i_clk           (w_clk_dp),
        .i_rst_n         (w_dp_rst_n),
        .i_soft_rst      (w_soft_rst),
        .i_datapath_en   (w_acc_dp_en),
        .i_pipe_en       (w_acc_pipe_en),
        .i_valid_in      (w_core_acc_valid),
        .i_tlast_in      (w_core_acc_tlast),
        .i_is_first_k    (w_core_acc_first_k),
        .i_is_first_k_pre1 (w_core_acc_first_k_pre1),
        .i_is_last_k     (w_core_acc_last_k),
        .i_bias_en       (w_bias_en),
        .o_ppu_valid_out (w_ppu_valid_in),
        .o_ppu_tlast_out (w_ppu_tlast_in),
        .i_row_idx       (w_core_acc_row_idx),
        .i_row_idx_pre2  (w_core_acc_row_idx_pre2),
        .i_deskew_in     (w_deskew_out),
        .i_bias_in       (w_bias_vec),
        .o_ppu_data_out  (w_ppu_data_in)
    );

    // Module 6: Fused Vector Post-Processing Unit (6-stage DSP pipeline when PIPE_DEEP=1)
    ppu_vector #(
        .N         (N),
        .DATA_W    (DATA_W),
        .ACC_W     (ACC_W),
        .M0_W      (M0_W),
        .SHIFT_W   (SHIFT_W),
        .PIPE_DEEP (PIPE_DEEP)
    ) u_ppu (
        .i_clk         (w_clk_dp),
        .i_rst_n       (w_dp_rst_n),
        .i_soft_rst    (w_soft_rst),
        .i_datapath_en (w_ppu_dp_en),
        .i_valid_in    (w_ppu_valid_in),
        .i_tlast_in    (w_ppu_tlast_in),
        .o_valid_out   (w_ppu_valid_out),
        .o_tlast_out   (w_ppu_tlast_out),
        .i_din_vec     (w_ppu_data_in),
        .i_act_mode    (w_act_mode),
        .i_out_zp      (w_out_zp),
        .i_quant_m0    (w_quant_m0),
        .i_quant_shift (w_quant_shift),
        .o_dout_vec    (w_ppu_data_out)
    );

    // Module 8: Standalone AXI4-Stream Egress Skid FIFO & Registered pipe_en
    axi_stream_master_if #(
        .N             (N),
        .DATA_W        (DATA_W),
        .EGRESS_FIFO_D (EFF_EGRESS_D)
    ) u_axis_master (
        .i_clk            (i_clk),
        .i_rst_n          (i_rst_n),
        .i_soft_rst       (w_soft_rst),
        .i_datapath_en    (w_master_dp_en),
        .i_ppu_valid_in   (w_ppu_valid_out),
        .i_ppu_tlast_in   (w_ppu_tlast_out),
        .i_m_axis_tready  (i_m_axis_out_tready),
        .i_egress_ack     (w_egress_ack),
        .o_m_axis_tvalid  (o_m_axis_out_tvalid),
        .o_m_axis_tlast   (o_m_axis_out_tlast),
        .o_pipe_en        (w_pipe_en),
        .o_egress_pending (w_egress_pending),
        .i_ppu_data_in    (w_ppu_data_out),
        .o_m_axis_tdata   (o_m_axis_out_tdata)
    );

    // Simulation/Elaboration check: deskew latency must equal FSM metadata depth
    // synthesis translate_off
    initial begin
        if (u_deskew.LATENCY != u_fsm.META_DEPTH) begin
            $fatal(1, "systolic_accelerator_top: LATENCY (%0d) != META_DEPTH (%0d)",
                   u_deskew.LATENCY, u_fsm.META_DEPTH);
        end
    end
    // synthesis translate_on

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
