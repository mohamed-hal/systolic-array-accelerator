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
    parameter integer ROW_CNT_W     = $clog2(MAX_TILE_ROWS + 1)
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
    output wire                  o_datapath_en,
    output wire                  o_fsm_act_pop,
    output wire                  o_fsm_w_pop,
    output wire                  o_load_bias_en,
    output wire [N-1:0]          o_load_w_ctrl,
    output wire [N-1:0]          o_swap_w_ctrl,
    output wire                  o_acc_valid,
    output wire                  o_acc_first_k,
    output wire                  o_acc_last_k,
    output wire                  o_acc_tlast,
    output wire                  o_egress_ack,

    // Configuration Inputs
    input  wire [TK_W-1:0]       i_cfg_tk,
    input  wire [ROW_CNT_W-1:0]  i_cfg_m_rows,
    input  wire [TM_W-1:0]       i_cfg_tm,
    input  wire [TP_W-1:0]       i_cfg_tp,

    // Accumulator Address
    output wire [ROW_ADDR_W-1:0] o_acc_row_idx,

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
    localparam [2:0] ST_IDLE       = 3'd0;
    localparam [2:0] ST_LOAD_BIAS  = 3'd1;
    localparam [2:0] ST_PRELOAD_W0 = 3'd2;
    localparam [2:0] ST_COMPUTE    = 3'd3;
    localparam [2:0] ST_DRAIN      = 3'd4;

    localparam integer META_DEPTH    = 2 * N - 1;
    localparam integer META_W        = ROW_ADDR_W + 4;
    localparam integer PRELOAD_W     = (N > 1) ? $clog2(N) : 1;
    localparam integer PRELOAD_LAST  = N - 1;
    localparam integer DRAIN_CYCLES  = 2 * N + 2;
    localparam integer DRAIN_W       = $clog2(DRAIN_CYCLES + 1);
    localparam [ROW_ADDR_W-1:0] ROW_ZERO = {ROW_ADDR_W{1'b0}};

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // Sequencer and independent phase counters
    reg  [2:0]            r_state;
    reg  [2:0]            c_state_next;
    reg  [PRELOAD_W-1:0]  r_preload_cnt;
    reg  [DRAIN_W-1:0]    r_drain_cnt;
    reg  [ROW_ADDR_W-1:0] r_row_cnt;
    reg  [TK_W-1:0]       r_k_cnt;
    reg  [TM_W-1:0]       r_tile_i;
    reg  [TP_W-1:0]       r_tile_j;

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

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // The register file holds configuration stable during a run.
    assign w_reset          = !i_rst_n || i_soft_rst;
    assign w_start          = !w_reset && (r_state == ST_IDLE) && i_start_pulse;
    assign w_preload        = (r_state == ST_PRELOAD_W0);
    assign w_compute        = (r_state == ST_COMPUTE);
    assign w_drain          = (r_state == ST_DRAIN);
    assign w_last_preload   = (r_preload_cnt == PRELOAD_LAST[PRELOAD_W-1:0]);
    assign w_drain_complete = (r_drain_cnt == DRAIN_CYCLES[DRAIN_W-1:0]);

    // Widen before adding one so row index 15 can be compared with a count of 16.
    assign w_first_row  = (r_row_cnt == ROW_ZERO);
    assign w_row_number = {{(ROW_CNT_W-ROW_ADDR_W){1'b0}}, r_row_cnt} + 1'b1;
    assign w_last_row   = (w_row_number == i_cfg_m_rows);
    assign w_first_k    = (r_k_cnt == {TK_W{1'b0}});
    assign w_last_k     = (r_k_cnt == i_cfg_tk - 1'b1);
    assign w_last_i     = (r_tile_i == i_cfg_tm - 1'b1);
    assign w_last_j     = (r_tile_j == i_cfg_tp - 1'b1);

    // R1-R3. Reserve the first N rows for loading the next K tile in parallel.
    assign w_need_w_preload = !w_last_k && (w_row_number <= N[ROW_CNT_W-1:0]);
    assign w_advance        = (w_preload && i_w_valid) ||
                              (w_compute && i_act_valid && (!w_need_w_preload || i_w_valid)) ||
                              w_drain;
    assign o_datapath_en    = !w_reset && i_pipe_en && w_advance;
    assign o_load_bias_en   = !w_reset && (r_state == ST_LOAD_BIAS);
    assign o_fsm_act_pop    = w_compute && o_datapath_en;
    assign o_fsm_w_pop      = (o_load_bias_en && i_w_valid) ||
                              (o_datapath_en && (w_preload || (w_compute && w_need_w_preload)));

    // R4-R5. The first accepted W0 beat starts one wave. Compute rows use r_row_cnt.
    assign w_start_weight_load = (w_preload && (r_preload_cnt == {PRELOAD_W{1'b0}})) ||
                                 (w_compute && w_first_row && !w_last_k);
    assign o_load_w_ctrl       = {N{o_datapath_en && w_start_weight_load}};
    assign o_swap_w_ctrl       = {N{o_fsm_act_pop && w_first_row}};

    // R6-R7. Completion is sticky at the master until this controller acknowledges it.
    assign o_busy            = (r_state != ST_IDLE);
    assign o_stall_flag      = !i_pipe_en;
    assign o_tile_done_pulse = !w_reset && w_drain && w_drain_complete && i_egress_pending;
    assign o_egress_ack      = w_start || o_tile_done_pulse;
    assign o_done            = o_tile_done_pulse && w_last_i && w_last_j;

    // R9-R10. Input TLAST is a framing hint for verification. Counters own output TLAST.
    assign w_unused_act_last = &{1'b0, i_act_last};
    assign w_meta_in         = o_fsm_act_pop ?
                               {1'b1, w_first_k, w_last_k, r_row_cnt, w_last_row && w_last_k} :
                               {META_W{1'b0}};
    assign {o_acc_valid, o_acc_first_k, o_acc_last_k, o_acc_row_idx, o_acc_tlast} =
        r_meta_pipe[META_DEPTH-1];

    // ------------------------------------------------------------------------
    // Combinational & Sequential Always Blocks
    // ------------------------------------------------------------------------
    // Start the next tile only after the current tile has left the output FIFO.
    always @(*) begin
        c_state_next = r_state;
        case (r_state)
            ST_IDLE: begin
                if (w_start) begin
                    c_state_next = i_bias_en ? ST_LOAD_BIAS : ST_PRELOAD_W0;
                end
            end
            ST_LOAD_BIAS: begin
                if (o_fsm_w_pop && i_bias_done) begin
                    c_state_next = ST_PRELOAD_W0;
                end
            end
            ST_PRELOAD_W0: begin
                if (o_fsm_w_pop && w_last_preload) begin
                    c_state_next = ST_COMPUTE;
                end
            end
            ST_COMPUTE: begin
                if (o_fsm_act_pop && w_last_row && w_last_k) begin
                    c_state_next = ST_DRAIN;
                end
            end
            ST_DRAIN: begin
                if (o_done) begin
                    c_state_next = ST_IDLE;
                end else if (o_tile_done_pulse) begin
                    c_state_next = i_bias_en ? ST_LOAD_BIAS : ST_PRELOAD_W0;
                end
            end
            default: c_state_next = ST_IDLE;
        endcase
    end

    // Synchronous reset applies to the complete sequencer.
    always @(posedge i_clk) begin
        if (w_reset) begin
            r_state <= ST_IDLE;
        end else begin
            r_state <= c_state_next;
        end
    end

    // Count successful W0 pops only. The row counter stays at zero during preload.
    always @(posedge i_clk) begin
        if (w_reset || !w_preload) begin
            r_preload_cnt <= {PRELOAD_W{1'b0}};
        end else if (o_fsm_w_pop) begin
            r_preload_cnt <= r_preload_cnt + 1'b1;
        end
    end

    // R19. Each accepted activation advances one row, with K as the outer counter.
    always @(posedge i_clk) begin
        if (w_reset || w_start) begin
            r_row_cnt <= ROW_ZERO;
            r_k_cnt   <= {TK_W{1'b0}};
        end else if (o_fsm_act_pop) begin
            if (w_last_row) begin
                r_row_cnt <= ROW_ZERO;
                r_k_cnt   <= w_last_k ? {TK_W{1'b0}} : r_k_cnt + 1'b1;
            end else begin
                r_row_cnt <= r_row_cnt + 1'b1;
            end
        end
    end

    // R18. Traverse all row tiles for a fixed column tile before advancing j.
    always @(posedge i_clk) begin
        if (w_reset || w_start) begin
            r_tile_i <= {TM_W{1'b0}};
            r_tile_j <= {TP_W{1'b0}};
        end else if (o_tile_done_pulse && !o_done) begin
            if (w_last_i) begin
                r_tile_i <= {TM_W{1'b0}};
                r_tile_j <= r_tile_j + 1'b1;
            end else begin
                r_tile_i <= r_tile_i + 1'b1;
            end
        end
    end

    // Count 2*N+2 enabled edges, then hold until the master reports the last transfer.
    always @(posedge i_clk) begin
        if (w_reset || !w_drain) begin
            r_drain_cnt <= {DRAIN_W{1'b0}};
        end else if (o_datapath_en && !w_drain_complete) begin
            r_drain_cnt <= r_drain_cnt + 1'b1;
        end
    end

    // Shift an invalid entry during preload and drain. Freeze every tag on a stall.
    always @(posedge i_clk) begin
        if (w_reset || w_start) begin
            for (stage = 0; stage < META_DEPTH; stage = stage + 1) begin
                r_meta_pipe[stage] <= {META_W{1'b0}};
            end
        end else if (o_datapath_en) begin
            r_meta_pipe[0] <= w_meta_in;
            for (stage = 1; stage < META_DEPTH; stage = stage + 1) begin
                r_meta_pipe[stage] <= r_meta_pipe[stage-1];
            end
        end
    end

    // The registered pending flag is visible in the cycle after the final handshake.
    always @(posedge i_clk) begin
        if (w_reset || w_start) begin
            o_cycle_cnt      <= 32'd0;
            o_active_cyc_cnt <= 32'd0;
        end else begin
            if (o_busy && !o_done) begin
                o_cycle_cnt <= o_cycle_cnt + 32'd1;
            end
            if (o_fsm_act_pop) begin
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
