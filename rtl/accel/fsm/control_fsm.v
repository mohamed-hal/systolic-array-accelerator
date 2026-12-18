// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : control_fsm
// Author       : Belal Mabrouk - Member 6 (RTL - Main Control Sequencer)
// Created      : 2026-12-10
// Description  : Schedule weight loads, activation rows and output tiles.
//                Delay accumulator tags by 2*N-1 enabled edges and retire each
//                tile only after its final output transfer has been observed.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n) and synchronous i_soft_rst
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module control_fsm #(
    parameter integer N             = 4,
    parameter integer TK_W          = 8,
    parameter integer TM_W          = 8,
    parameter integer TP_W          = 8,
    parameter integer MAX_TILE_ROWS = 16,
    parameter integer ROW_ADDR_W    = $clog2(MAX_TILE_ROWS),
    parameter integer ROW_CNT_W     = $clog2(MAX_TILE_ROWS + 1),
    parameter integer EXTRA_PIPE    = 0
) (
    // Clocks and Resets
    input  wire                  i_clk,
    input  wire                  i_rst_n,
    input  wire                  i_soft_rst,

    // Control / Handshake
    input  wire                  i_start_pulse,
    input  wire                  i_bias_en,
    input  wire                  i_act_valid,
    input  wire                  i_act_last,
    input  wire                  i_w_valid,
    input  wire                  i_bias_done,
    input  wire                  i_pipe_en,
    input  wire                  i_egress_pending,
    (* syn_maxfan = 32 *)
    output wire                  o_datapath_en,
    output wire                  o_fsm_act_pop,
    output wire                  o_fsm_w_pop,
    output wire                  o_load_bias_en,
    output wire [N-1:0]          o_load_w_ctrl,
    output wire [N-1:0]          o_swap_w_ctrl,
    output wire                  o_load_w_raw,
    output wire                  o_swap_w_raw,
    output wire                  o_acc_valid,
    output wire                  o_acc_first_k,
    output wire                  o_acc_first_k_pre1,
    output wire                  o_acc_last_k,
    output wire                  o_acc_tlast,
    output wire                  o_egress_ack,

    // Configuration Inputs
    input  wire [TK_W-1:0]       i_cfg_tk,
    input  wire [ROW_CNT_W-1:0]  i_cfg_m_rows,
    input  wire [TM_W-1:0]       i_cfg_tm,
    input  wire [TP_W-1:0]       i_cfg_tp,

    // Accumulator Address (current + 2-cycle lookahead for pipelined BSRAM)
    output wire [ROW_ADDR_W-1:0] o_acc_row_idx,
    output wire [ROW_ADDR_W-1:0] o_acc_row_idx_pre2,

    // Status and Performance
    output wire                  o_busy,
    output wire                  o_done,
    output wire                  o_tile_done_pulse,
    output wire                  o_stall_flag,
    output reg  [31:0]           o_cycle_cnt,
    output reg  [31:0]           o_active_cyc_cnt
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    localparam integer META_DEPTH    = 2 * N - 1;
    localparam integer META_W        = ROW_ADDR_W + 4;
    localparam integer PRELOAD_W     = (N > 1) ? $clog2(N) : 1;
    localparam integer PRELOAD_LAST  = N - 1;
    localparam integer DRAIN_CYCLES  = 2 * N + 2 + EXTRA_PIPE;
    localparam integer DRAIN_W       = $clog2(DRAIN_CYCLES + 1);
    localparam [ROW_ADDR_W-1:0] ROW_ZERO = {ROW_ADDR_W{1'b0}};

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // Sequencer one-hot state FFs & independent phase counters (zero comparators)
    (* syn_maxfan = 8 *) reg r_busy;
    reg                   r_act_pop_d1;
    reg                   r_st_idle;
    reg                   r_st_bias;
    reg                   r_st_preload;
    reg                   r_st_compute;
    reg                   r_st_drain;
    reg  [PRELOAD_W-1:0]  r_preload_cnt;
    reg                   r_last_preload;
    reg                   r_first_preload;
    reg  [DRAIN_W-1:0]    r_drain_cnt;
    reg                   r_drain_done;
    reg  [ROW_ADDR_W-1:0] r_row_cnt;
    reg  [ROW_CNT_W-1:0]  r_row_rem;
    reg                   r_first_row;
    reg                   r_last_row;
    reg  [TK_W-1:0]       r_k_rem;
    reg                   r_last_k;
    reg                   r_first_k;
    reg                   r_need_w_preload;
    reg  [TM_W-1:0]       r_i_rem;
    reg                   r_last_i;
    reg  [TP_W-1:0]       r_j_rem;
    reg                   r_last_j;

    // Phase boundaries and advance conditions
    wire                  w_reset;
    wire                  w_start;
    wire                  w_preload;
    wire                  w_compute;
    wire                  w_drain;
    wire                  w_last_preload;
    wire                  w_drain_complete;
    wire                  w_first_row;
    wire [ROW_CNT_W-1:0]  w_row_number;
    wire                  w_last_row;
    wire                  w_first_k;
    wire                  w_last_k;
    wire                  w_last_i;
    wire                  w_last_j;
    wire                  w_need_w_preload;
    wire                  w_advance;
    wire                  w_start_weight_load;
    /* verilator lint_off UNUSED */
    wire                  w_unused_act_last;
    /* verilator lint_on UNUSED */

    // Metadata follows the same enabled edges as the skew, grid and deskew.
    wire [META_W-1:0]     w_meta_in;
    reg  [META_W-1:0]     r_meta_pipe [0:META_DEPTH-1];
    integer               stage;
    integer               stage_hi;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // The register file holds configuration stable during a run.
    assign w_reset          = !i_rst_n || i_soft_rst;
    assign w_start          = !w_reset && !r_busy && i_start_pulse;
    assign w_preload        = r_st_preload;
    assign w_compute        = r_st_compute;
    assign w_drain          = r_st_drain;
    assign w_last_preload   = r_last_preload;
    assign w_drain_complete = r_drain_done;

    // All boundary flags are 1-bit FFs -> zero comparators on o_datapath_en/o_done
    assign w_first_row  = r_first_row;
    assign w_row_number = {{(ROW_CNT_W-ROW_ADDR_W){1'b0}}, r_row_cnt} + 1'b1;
    assign w_last_row   = r_last_row;
    assign w_first_k    = r_first_k;
    assign w_last_k     = r_last_k;
    assign w_last_i     = r_last_i;
    assign w_last_j     = r_last_j;

    // R1-R3. Reserve the first N rows for loading the next K tile in parallel.
    // r_need_w_preload is a pre-registered 1-bit FF -> cuts 1 LUT level off o_datapath_en!
    assign w_need_w_preload = r_need_w_preload;
    assign w_advance        = (w_preload && i_w_valid) ||
                              (w_compute && i_act_valid && (!r_need_w_preload || i_w_valid)) ||
                              w_drain;
    // Exclude i_rst_n from combinational o_datapath_en (r_st_preload/compute/drain
    // already reset to 0 on !i_rst_n) -> cuts 2.1 ns reset LW path off w_clk_dp!
    assign o_datapath_en    = !i_soft_rst && i_pipe_en && w_advance;
    assign o_load_bias_en   = !i_soft_rst && r_st_bias;
    assign o_fsm_act_pop    = !w_reset && i_pipe_en && w_compute && i_act_valid &&
                              (!w_need_w_preload || i_w_valid);
    assign o_fsm_w_pop      = (!w_reset && r_st_bias && i_w_valid) ||
                              (!w_reset && i_pipe_en && i_w_valid &&
                               (w_preload || (w_compute && i_act_valid && w_need_w_preload)));

    // R4-R5. The first accepted W0 beat starts one wave. Compute rows use r_row_cnt.
    // Raw (un-gated) signals feed CE-gated DSP grid directly, cutting o_datapath_en off B0/B1!
    assign w_start_weight_load = (w_preload && r_first_preload) ||
                                 (w_compute && w_first_row && !w_last_k);
    assign o_load_w_raw        = w_start_weight_load;
    assign o_swap_w_raw        = w_compute && w_first_row;
    assign o_load_w_ctrl       = {N{o_datapath_en && w_start_weight_load}};
    assign o_swap_w_ctrl       = {N{o_fsm_act_pop && w_first_row}};

    // R6-R7. Completion is sticky at the master until this controller acknowledges it.
    assign o_busy            = r_busy;
    assign o_stall_flag      = !i_pipe_en;
    assign o_tile_done_pulse = !w_reset && w_drain && w_drain_complete && i_egress_pending;
    // Exclude i_rst_n from combinational o_egress_ack (u_axis_master already
    // resets o_egress_pending with higher priority on !i_rst_n) -> cuts reset LW path!
    assign o_egress_ack      = !i_soft_rst && ((!r_busy && i_start_pulse) ||
                                               (w_drain && w_drain_complete && i_egress_pending));
    assign o_done            = o_tile_done_pulse && w_last_i && w_last_j;

    // R9-R10. Input TLAST is a framing hint for verification. Counters own output TLAST.
    assign w_unused_act_last = &{1'b0, i_act_last};
    assign w_meta_in         = o_fsm_act_pop ?
                               {1'b1, w_first_k, w_last_k, r_row_cnt, w_last_row && w_last_k} :
                               {META_W{1'b0}};
    assign {o_acc_valid, o_acc_first_k, o_acc_last_k, o_acc_row_idx, o_acc_tlast} =
        r_meta_pipe[META_DEPTH-1];
    assign o_acc_first_k_pre1 = r_meta_pipe[META_DEPTH-2][META_W-2];
    assign o_acc_row_idx_pre2 = r_meta_pipe[META_DEPTH-4][ROW_ADDR_W:1];

    // ------------------------------------------------------------------------
    // Combinational & Sequential Always Blocks
    // ------------------------------------------------------------------------
    // Explicit 1-hot transition pulses (<= 2 LUT4 levels, cuts o_empty->r_busy!)
    wire w_start_int       = !r_busy && i_start_pulse;
    wire w_bias_done_tr    = r_st_bias    && i_w_valid && i_bias_done;
    wire w_preload_done_tr = r_st_preload && i_pipe_en && i_w_valid && w_last_preload;
    wire w_compute_done_tr = r_st_compute && i_pipe_en && i_act_valid &&
                             (!w_need_w_preload || i_w_valid) && w_last_row && w_last_k;
    wire w_tile_done_int   = w_drain && w_drain_complete && i_egress_pending;
    wire w_done_int        = w_tile_done_int && w_last_i && w_last_j;
    wire w_next_tile_tr    = w_tile_done_int && !w_done_int;

    // Synchronous reset applies to the complete one-hot sequencer.
    always @(posedge i_clk) begin
        if (w_reset) begin
            r_busy       <= 1'b0;
            r_st_idle    <= 1'b1;
            r_st_bias    <= 1'b0;
            r_st_preload <= 1'b0;
            r_st_compute <= 1'b0;
            r_st_drain   <= 1'b0;
        end else begin
            r_busy       <= r_busy ? !w_done_int : w_start_int;
            r_st_idle    <= (r_st_idle && !w_start_int) || w_done_int;
            r_st_bias    <= (r_st_bias && !w_bias_done_tr) ||
                            ((w_start_int || w_next_tile_tr) && i_bias_en);
            r_st_preload <= (r_st_preload && !w_preload_done_tr) ||
                            w_bias_done_tr ||
                            ((w_start_int || w_next_tile_tr) && !i_bias_en);
            r_st_compute <= (r_st_compute && !w_compute_done_tr) ||
                            w_preload_done_tr;
            r_st_drain   <= (r_st_drain && !w_tile_done_int) ||
                            w_compute_done_tr;
        end
    end

    // Count successful W0 pops only. The row counter stays at zero during preload.
    always @(posedge i_clk) begin
        if (w_reset || !w_preload) begin
            r_preload_cnt   <= {PRELOAD_W{1'b0}};
            r_first_preload <= 1'b1;
            r_last_preload  <= (PRELOAD_LAST == 0);
        end else if (o_fsm_w_pop) begin
            r_preload_cnt   <= r_preload_cnt + 1'b1;
            r_first_preload <= 1'b0;
            r_last_preload  <= (r_preload_cnt == (PRELOAD_LAST[PRELOAD_W-1:0] - 1'b1));
        end
    end

    // R19. Each accepted activation advances one row, with K as the outer counter.
    // Countdown registers + pre-registered terminal flags cut comparators off CE.
    always @(posedge i_clk) begin
        if (w_reset) begin
            r_row_cnt   <= ROW_ZERO;
            r_row_rem   <= {ROW_CNT_W{1'b0}};
            r_first_row      <= 1'b1;
            r_last_row       <= 1'b0;
            r_k_rem          <= {TK_W{1'b0}};
            r_last_k         <= 1'b0;
            r_first_k        <= 1'b1;
            r_need_w_preload <= 1'b0;
        end else if (w_start) begin
            r_row_cnt        <= ROW_ZERO;
            r_row_rem        <= i_cfg_m_rows - {{(ROW_CNT_W-1){1'b0}}, 1'b1};
            r_first_row      <= 1'b1;
            r_last_row       <= (i_cfg_m_rows == {{(ROW_CNT_W-1){1'b0}}, 1'b1});
            r_k_rem          <= i_cfg_tk - {{(TK_W-1){1'b0}}, 1'b1};
            r_last_k         <= (i_cfg_tk == {{(TK_W-1){1'b0}}, 1'b1});
            r_first_k        <= 1'b1;
            r_need_w_preload <= (i_cfg_tk != {{(TK_W-1){1'b0}}, 1'b1});
        end else if (o_fsm_act_pop) begin
            if (r_last_row) begin
                r_row_cnt   <= ROW_ZERO;
                r_row_rem   <= i_cfg_m_rows - {{(ROW_CNT_W-1){1'b0}}, 1'b1};
                r_first_row <= 1'b1;
                r_last_row  <= (i_cfg_m_rows == {{(ROW_CNT_W-1){1'b0}}, 1'b1});
                if (r_last_k) begin
                    r_k_rem          <= i_cfg_tk - {{(TK_W-1){1'b0}}, 1'b1};
                    r_last_k         <= (i_cfg_tk == {{(TK_W-1){1'b0}}, 1'b1});
                    r_first_k        <= 1'b1;
                    r_need_w_preload <= (i_cfg_tk != {{(TK_W-1){1'b0}}, 1'b1});
                end else begin
                    r_k_rem          <= r_k_rem - {{(TK_W-1){1'b0}}, 1'b1};
                    r_last_k         <= (r_k_rem == {{(TK_W-1){1'b0}}, 1'b1});
                    r_first_k        <= 1'b0;
                    r_need_w_preload <= (r_k_rem != {{(TK_W-1){1'b0}}, 1'b1});
                end
            end else begin
                r_row_cnt        <= r_row_cnt + 1'b1;
                r_row_rem        <= r_row_rem - {{(ROW_CNT_W-1){1'b0}}, 1'b1};
                r_first_row      <= 1'b0;
                r_last_row       <= (r_row_rem == {{(ROW_CNT_W-1){1'b0}}, 1'b1});
                r_need_w_preload <= !r_last_k && (w_row_number < N[ROW_CNT_W-1:0]);
            end
        end
    end

    // R18. Traverse all row tiles for a fixed column tile before advancing j.
    always @(posedge i_clk) begin
        if (w_reset) begin
            r_i_rem  <= {TM_W{1'b0}};
            r_last_i <= 1'b0;
            r_j_rem  <= {TP_W{1'b0}};
            r_last_j <= 1'b0;
        end else if (w_start) begin
            r_i_rem  <= i_cfg_tm - {{(TM_W-1){1'b0}}, 1'b1};
            r_last_i <= (i_cfg_tm == {{(TM_W-1){1'b0}}, 1'b1});
            r_j_rem  <= i_cfg_tp - {{(TP_W-1){1'b0}}, 1'b1};
            r_last_j <= (i_cfg_tp == {{(TP_W-1){1'b0}}, 1'b1});
        end else if (o_tile_done_pulse && !o_done) begin
            if (r_last_i) begin
                r_i_rem  <= i_cfg_tm - {{(TM_W-1){1'b0}}, 1'b1};
                r_last_i <= (i_cfg_tm == {{(TM_W-1){1'b0}}, 1'b1});
                r_j_rem  <= r_j_rem - {{(TP_W-1){1'b0}}, 1'b1};
                r_last_j <= (r_j_rem == {{(TP_W-1){1'b0}}, 1'b1});
            end else begin
                r_i_rem  <= r_i_rem - {{(TM_W-1){1'b0}}, 1'b1};
                r_last_i <= (r_i_rem == {{(TM_W-1){1'b0}}, 1'b1});
            end
        end
    end

    // Count DRAIN_CYCLES enabled edges, then hold until master reports final beat.
    // During ST_DRAIN, datapath_en == !w_reset && i_pipe_en (cuts o_empty off r_drain_cnt!)
    always @(posedge i_clk) begin
        if (w_reset || !w_drain) begin
            r_drain_cnt  <= {DRAIN_W{1'b0}};
            r_drain_done <= 1'b0;
        end else if (i_pipe_en && !r_drain_done) begin
            r_drain_cnt  <= r_drain_cnt + 1'b1;
            r_drain_done <= (r_drain_cnt == (DRAIN_CYCLES[DRAIN_W-1:0] - 1'b1));
        end
    end

    // Shift an invalid entry during preload and drain. Freeze every tag on a stall.
    // Split CE across lo/hi stages (fanout 24+32 instead of 56) for >210 MHz!
    (* syn_keep = 1 *) wire w_meta_ce_lo = o_datapath_en;
    (* syn_keep = 1 *) wire w_meta_ce_hi = o_datapath_en;
    localparam integer META_HALF = META_DEPTH / 2;

    always @(posedge i_clk) begin
        if (w_reset || w_start) begin
            for (stage = 0; stage < META_HALF; stage = stage + 1) begin
                r_meta_pipe[stage] <= {META_W{1'b0}};
            end
        end else if (w_meta_ce_lo) begin
            r_meta_pipe[0] <= w_meta_in;
            for (stage = 1; stage < META_HALF; stage = stage + 1) begin
                r_meta_pipe[stage] <= r_meta_pipe[stage-1];
            end
        end
    end

    always @(posedge i_clk) begin
        if (w_reset || w_start) begin
            for (stage_hi = META_HALF; stage_hi < META_DEPTH; stage_hi = stage_hi + 1) begin
                r_meta_pipe[stage_hi] <= {META_W{1'b0}};
            end
        end else if (w_meta_ce_hi) begin
            for (stage_hi = META_HALF; stage_hi < META_DEPTH; stage_hi = stage_hi + 1) begin
                r_meta_pipe[stage_hi] <= r_meta_pipe[stage_hi-1];
            end
        end
    end

    // The registered pending flag is visible in the cycle after the final handshake.
    // r_act_pop_d1 decouples u_act_fifo/o_empty off 32-bit o_active_cyc_cnt CE!
    always @(posedge i_clk) begin
        if (w_reset || w_start) begin
            r_act_pop_d1     <= 1'b0;
            o_cycle_cnt      <= 32'd0;
            o_active_cyc_cnt <= 32'd0;
        end else begin
            r_act_pop_d1 <= o_fsm_act_pop;
            if (o_busy && !o_done) begin
                o_cycle_cnt <= o_cycle_cnt + 32'd1;
            end
            if (r_act_pop_d1) begin
                o_active_cyc_cnt <= o_active_cyc_cnt + 32'd1;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Sub-Module Instantiations & generate Blocks
    // ------------------------------------------------------------------------
    // None

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
