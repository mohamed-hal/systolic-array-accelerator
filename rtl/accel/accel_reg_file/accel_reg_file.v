// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : accel_reg_file
// Author       : Member 5 (RTL - Standalone Egress & Regs)
// Created      : 2026-12-06
// Description  : Accelerator MMIO Register Bank (Module 11, 0x00-0x1C).
//                Implements 8 registers with byte-masked WSTRB writes,
//                merged post-strobe range validation (SLVERR), busy lock,
//                sticky STATUS[1]/STATUS[3], and self-clearing CTRL pulses.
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
module accel_reg_file #(
    parameter integer N             = 4,
    parameter integer AXIL_AW       = 6,
    parameter integer AXIL_DW       = 32,
    parameter integer DATA_W        = 8,
    parameter integer TK_W          = 8,
    parameter integer TM_W          = 8,
    parameter integer TP_W          = 8,
    parameter integer MAX_TILE_ROWS = 16,
    parameter integer ROW_CNT_W     = $clog2(MAX_TILE_ROWS + 1),
    parameter integer M0_W          = 16,
    parameter integer SHIFT_W       = 5
) (
    // Clocks and Resets
    input  wire                   i_clk,
    input  wire                   i_rst_n,

    // Control / Handshake
    input  wire                   i_reg_wr_en,
    input  wire [AXIL_DW/8-1:0]   i_reg_wr_strb,
    input  wire                   i_reg_rd_en,
    output reg                    o_reg_wr_err,
    output reg                    o_reg_rd_err,
    input  wire                   i_fsm_busy,
    input  wire                   i_fsm_done,
    input  wire                   i_fsm_tile_done_pulse,
    input  wire                   i_stall_flag,
    output reg                    o_start_pulse,
    (* syn_maxfan = 8 *)
    output reg                    o_soft_rst,

    // Data Inputs
    input  wire [AXIL_AW-1:0]     i_reg_wr_addr,
    input  wire [AXIL_DW-1:0]     i_reg_wr_data,
    input  wire [AXIL_AW-1:0]     i_reg_rd_addr,
    input  wire [31:0]            i_fsm_cycle_cnt,
    input  wire [31:0]            i_fsm_active_cyc_cnt,

    // Data Outputs
    output reg  [AXIL_DW-1:0]     o_reg_rd_data,
    output reg  [TK_W-1:0]        o_cfg_tk,
    output reg  [ROW_CNT_W-1:0]   o_cfg_m_rows,
    output reg  [TM_W-1:0]        o_cfg_tm,
    output reg  [TP_W-1:0]        o_cfg_tp,
    output reg  [1:0]             o_act_mode,
    output reg                    o_bias_en,
    output reg  [DATA_W-1:0]      o_out_zp,
    output reg  [M0_W-1:0]        o_quant_m0,
    output reg  [SHIFT_W-1:0]     o_quant_shift,

    // Status Outputs
    output wire                   o_done_irq
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    localparam [AXIL_AW-1:0] ADDR_CTRL           = 6'h00;
    localparam [AXIL_AW-1:0] ADDR_STATUS         = 6'h04;
    localparam [AXIL_AW-1:0] ADDR_TILE_CFG       = 6'h08;
    localparam [AXIL_AW-1:0] ADDR_PPU_CFG        = 6'h0C;
    localparam [AXIL_AW-1:0] ADDR_QUANT_CFG      = 6'h10;
    localparam [AXIL_AW-1:0] ADDR_CYCLE_CNT      = 6'h14;
    localparam [AXIL_AW-1:0] ADDR_ACTIVE_CYC_CNT = 6'h18;
    localparam [AXIL_AW-1:0] ADDR_TILE_CNT       = 6'h1C;

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // Sticky Status Registers
    reg                r_status_done;
    reg                r_status_tile_done;

    // Combinational Merged Post-WSTRB Candidates
    reg  [7:0]         c_tk_next;
    reg  [7:0]         c_m_rows_next;
    reg  [7:0]         c_tp_next;
    reg  [7:0]         c_tm_next;
    reg  [1:0]         c_act_mode_next;
    reg                c_bias_en_next;
    reg  [7:0]         c_out_zp_next;
    reg  [7:0]         c_m0_b0_next;
    reg  [7:0]         c_m0_b1_next;
    reg  [4:0]         c_shift_next;

    // Combinational Validation & Decode Wires
    wire               w_wr_unaligned;
    wire               w_rd_unaligned;
    wire               w_tile_cfg_invalid;
    wire               w_tile_cnt_invalid;
    wire               w_ctrl_soft_rst_req;
    wire               w_ctrl_wr_base;
    wire               w_wr_base_ok;
    wire               w_valid_wr_commit;
    wire               w_start_wr;
    wire               w_soft_rst_wr;
    wire               w_done_clr_wr;
    wire               w_status_rd;

    // Lint sink: reserved write bits that are intentionally unused
    /* verilator lint_off UNUSED */
    wire               w_unused_reserved_bits;
    /* verilator lint_on UNUSED */

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    assign o_done_irq     = r_status_done;
    assign w_wr_unaligned = (i_reg_wr_addr[1:0] != 2'b00);
    assign w_rd_unaligned = (i_reg_rd_addr[1:0] != 2'b00);

    assign w_tile_cfg_invalid = (c_tk_next == 8'd0) ||
                                (c_m_rows_next < N[7:0]) ||
                                (c_m_rows_next > MAX_TILE_ROWS[7:0]);

    assign w_tile_cnt_invalid = (c_tp_next == 8'd0) ||
                                (c_tm_next == 8'd0);

    assign w_ctrl_soft_rst_req = (i_reg_wr_addr == ADDR_CTRL) &&
                                 i_reg_wr_strb[0] && i_reg_wr_data[1];

    assign w_ctrl_wr_base    = i_reg_wr_en && !w_wr_unaligned &&
                               (i_reg_wr_addr == ADDR_CTRL) && i_reg_wr_strb[0];
    assign w_wr_base_ok      = i_reg_wr_en && !w_wr_unaligned && !i_fsm_busy;
    assign w_valid_wr_commit = i_reg_wr_en && !o_reg_wr_err;
    assign w_start_wr        = w_ctrl_wr_base && !i_fsm_busy &&
                               i_reg_wr_data[0] && !i_reg_wr_data[1];
    assign w_soft_rst_wr     = w_ctrl_wr_base && i_reg_wr_data[1];
    assign w_done_clr_wr     = w_ctrl_wr_base && !i_fsm_busy && i_reg_wr_data[2];
    assign w_status_rd       = i_reg_rd_en && !o_reg_rd_err &&
                               (i_reg_rd_addr == ADDR_STATUS);

    // Reserved bits read as 0 and are ignored on write (Specs.pdf Sec. 2.4):
    //   i_reg_wr_strb[3]     : byte lane 3 (data[31:24]) maps to no register field
    //   i_reg_wr_data[31:21] : above QUANT_CFG.quant_shift[20:16]; reserved in all regs
    assign w_unused_reserved_bits = &{1'b0, i_reg_wr_strb[3], i_reg_wr_data[31:21]};

    // ------------------------------------------------------------------------
    // Combinational Always Blocks
    // ------------------------------------------------------------------------
    // Compute byte-masked post-WSTRB register candidates for range validation.
    always @(*) begin
        c_tk_next     = i_reg_wr_strb[0] ? i_reg_wr_data[7:0]   : o_cfg_tk[7:0];
        c_m_rows_next = i_reg_wr_strb[1] ? i_reg_wr_data[15:8]  :
                        {{(8-ROW_CNT_W){1'b0}}, o_cfg_m_rows};
        c_tp_next     = i_reg_wr_strb[0] ? i_reg_wr_data[7:0]   : o_cfg_tp[7:0];
        c_tm_next     = i_reg_wr_strb[1] ? i_reg_wr_data[15:8]  : o_cfg_tm[7:0];
        c_act_mode_next = i_reg_wr_strb[0] ? i_reg_wr_data[1:0] : o_act_mode;
        c_bias_en_next  = i_reg_wr_strb[0] ? i_reg_wr_data[2]   : o_bias_en;
        c_out_zp_next = i_reg_wr_strb[1] ? i_reg_wr_data[15:8]  : o_out_zp;
        c_m0_b0_next  = i_reg_wr_strb[0] ? i_reg_wr_data[7:0]   : o_quant_m0[7:0];
        c_m0_b1_next  = i_reg_wr_strb[1] ? i_reg_wr_data[15:8]  : o_quant_m0[15:8];
        c_shift_next  = i_reg_wr_strb[2] ? i_reg_wr_data[20:16] : o_quant_shift;
    end

    // Combinational write-error decode (unaligned, RO, undefined, busy lock,
    // or out-of-range configuration writes).
    always @(*) begin
        o_reg_wr_err = 1'b0;
        if (w_wr_unaligned) begin
            o_reg_wr_err = 1'b1;
        end else if (i_fsm_busy && !w_ctrl_soft_rst_req) begin
            o_reg_wr_err = 1'b1;
        end else begin
            case (i_reg_wr_addr)
                ADDR_CTRL      : o_reg_wr_err = 1'b0;
                ADDR_TILE_CFG  : o_reg_wr_err = w_tile_cfg_invalid;
                ADDR_PPU_CFG   : o_reg_wr_err = 1'b0;
                ADDR_QUANT_CFG : o_reg_wr_err = 1'b0;
                ADDR_TILE_CNT  : o_reg_wr_err = w_tile_cnt_invalid;
                default        : o_reg_wr_err = 1'b1; // RO or undefined
            endcase
        end
    end

    // Combinational readback mux and read-error decode.
    always @(*) begin
        o_reg_rd_data = {AXIL_DW{1'b0}};
        o_reg_rd_err  = 1'b0;
        if (w_rd_unaligned) begin
            o_reg_rd_err = 1'b1;
        end else begin
            case (i_reg_rd_addr)
                ADDR_CTRL : begin
                    o_reg_rd_data = 32'd0;
                end
                ADDR_STATUS : begin
                    o_reg_rd_data = {28'd0, r_status_tile_done, i_stall_flag,
                                     r_status_done, i_fsm_busy};
                end
                ADDR_TILE_CFG : begin
                    o_reg_rd_data = {16'd0, {{(8-ROW_CNT_W){1'b0}}, o_cfg_m_rows},
                                     o_cfg_tk};
                end
                ADDR_PPU_CFG : begin
                    o_reg_rd_data = {16'd0, o_out_zp, 5'd0, o_bias_en, o_act_mode};
                end
                ADDR_QUANT_CFG : begin
                    o_reg_rd_data = {11'd0, o_quant_shift, o_quant_m0};
                end
                ADDR_CYCLE_CNT : begin
                    o_reg_rd_data = i_fsm_cycle_cnt;
                end
                ADDR_ACTIVE_CYC_CNT : begin
                    o_reg_rd_data = i_fsm_active_cyc_cnt;
                end
                ADDR_TILE_CNT : begin
                    o_reg_rd_data = {16'd0, o_cfg_tm, o_cfg_tp};
                end
                default : begin
                    o_reg_rd_data = 32'd0;
                    o_reg_rd_err  = 1'b1;
                end
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Sequential Always Blocks
    // ------------------------------------------------------------------------
    // Configuration registers, self-clearing CTRL pulses, and sticky STATUS flags.
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            o_start_pulse      <= 1'b0;
            o_soft_rst         <= 1'b0;
            r_status_done      <= 1'b0;
            r_status_tile_done <= 1'b0;
            o_cfg_tk           <= 8'd1;
            o_cfg_m_rows       <= N[ROW_CNT_W-1:0];
            o_cfg_tp           <= 8'd1;
            o_cfg_tm           <= 8'd1;
            o_act_mode         <= 2'b00;
            o_bias_en          <= 1'b0;
            o_out_zp           <= {DATA_W{1'b0}};
            o_quant_m0         <= 16'd1;
            o_quant_shift      <= 5'd0;
        end else begin
            // Default 1-cycle self-clearing trigger pulses
            o_start_pulse <= w_start_wr;
            o_soft_rst    <= w_soft_rst_wr;

            // Sticky STATUS[1] (done): set on fsm_done, cleared by done_clear/start/soft_rst
            if (w_soft_rst_wr || w_start_wr || w_done_clr_wr) begin
                r_status_done <= 1'b0;
            end else if (i_fsm_done) begin
                r_status_done <= 1'b1;
            end

            // Sticky STATUS[3] (tile_done): set on tile_done_pulse,
            // cleared on STATUS read/start/soft_rst
            if (w_soft_rst_wr || w_start_wr) begin
                r_status_tile_done <= 1'b0;
            end else if (i_fsm_tile_done_pulse) begin
                r_status_tile_done <= 1'b1;
            end else if (w_status_rd) begin
                r_status_tile_done <= 1'b0;
            end

            // Configuration registers (retained across soft_rst and start_pulse)
            // PPU_CFG and QUANT_CFG have no range errors -> bypass range-check wire!
            if (w_wr_base_ok && (i_reg_wr_addr == ADDR_PPU_CFG)) begin
                o_act_mode <= c_act_mode_next;
                o_bias_en  <= c_bias_en_next;
                o_out_zp   <= c_out_zp_next[DATA_W-1:0];
            end
            if (w_wr_base_ok && (i_reg_wr_addr == ADDR_QUANT_CFG)) begin
                o_quant_m0    <= {c_m0_b1_next, c_m0_b0_next};
                o_quant_shift <= c_shift_next;
            end
            if (w_wr_base_ok && (i_reg_wr_addr == ADDR_TILE_CFG) && !w_tile_cfg_invalid) begin
                o_cfg_tk     <= c_tk_next[TK_W-1:0];
                o_cfg_m_rows <= c_m_rows_next[ROW_CNT_W-1:0];
            end
            if (w_wr_base_ok && (i_reg_wr_addr == ADDR_TILE_CNT) && !w_tile_cnt_invalid) begin
                o_cfg_tp <= c_tp_next[TP_W-1:0];
                o_cfg_tm <= c_tm_next[TM_W-1:0];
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
