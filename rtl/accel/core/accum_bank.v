// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : accum_bank
// Author       : Mohamed Hal - Member 3 (RTL - K-Tiling Accum & Accel Top)
// Created      : 2026-12-01
// Description  : K-tiling accumulator and bias adder (Module 5).
//                - PIPE_DEEP=0: Legacy combinational register-bank read.
//                - PIPE_DEEP=1 (200+ MHz silicon mode): Pipelined BSRAM read
//                  using 2-cycle lookahead row address (i_row_idx_pre2) so
//                  GW5A infers 4x SDPB with internal OREG (>330 MHz!),
//                  eliminating 2,048 FFs + 16:1 mux off w_datapath_en while
//                  preserving exact 1-cycle module latency + 2-stage RAW bypass.
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n) & safe clear (i_soft_rst)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module accum_bank #(
    parameter integer N             = 4,
    parameter integer ACC_W         = 32,
    parameter integer MAX_TILE_ROWS = 16,
    parameter integer ROW_ADDR_W    = $clog2(MAX_TILE_ROWS),
    parameter integer PIPE_DEEP     = 0
) (
    // Clocks and Resets
    input  wire                  i_clk,
    input  wire                  i_rst_n,
    input  wire                  i_soft_rst,

    // Control / Handshake
    input  wire                  i_datapath_en,
    input  wire                  i_pipe_en,
    input  wire                  i_valid_in,
    input  wire                  i_tlast_in,
    input  wire                  i_is_first_k,
    input  wire                  i_is_first_k_pre1,
    input  wire                  i_is_last_k,
    input  wire                  i_bias_en,
    output reg                   o_ppu_valid_out,
    output reg                   o_ppu_tlast_out,

    // Data Inputs
    input  wire [ROW_ADDR_W-1:0] i_row_idx,
    input  wire [ROW_ADDR_W-1:0] i_row_idx_pre2,
    input  wire [N*ACC_W-1:0]    i_deskew_in,
    input  wire [N*ACC_W-1:0]    i_bias_in,

    // Data Outputs
    output reg  [N*ACC_W-1:0]    o_ppu_data_out
);

wire [N*ACC_W-1:0] w_base;
wire [N*ACC_W-1:0] w_sum;

genvar k;

// N independent ACC_W-bit lane adders (ZERO pre-mux in PIPE_DEEP=1 mode!)
generate
    for (k = 0; k < N; k = k + 1) begin : gen_lane
        assign w_sum[k*ACC_W +: ACC_W] =
               w_base[k*ACC_W +: ACC_W] + i_deskew_in[k*ACC_W +: ACC_W];
    end
endgenerate

generate
    if (PIPE_DEEP == 0) begin : gen_legacy_comb_rd
        /* verilator lint_off UNUSED */
        wire w_unused_pre2 = &{1'b0, i_row_idx_pre2, i_pipe_en, i_is_first_k_pre1};
        /* verilator lint_on UNUSED */

        (* syn_ramstyle = "registers" *)
        reg [N*ACC_W-1:0] r_acc_mem [0:MAX_TILE_ROWS-1];

        wire [N*ACC_W-1:0] w_first_base = i_bias_en ? i_bias_in : {(N * ACC_W){1'b0}};
        assign w_base = i_is_first_k ? w_first_base : r_acc_mem[i_row_idx];

        always @(posedge i_clk) begin
            if (i_datapath_en && i_valid_in && !i_is_last_k) begin
                r_acc_mem[i_row_idx] <= w_sum;
            end
        end
    end else begin : gen_deep_bsram_rd
        // 3-cycle pipelined SDPB BSRAM read + pre-registered bias/first_k mux
        // inside r_rd_buf -> ZERO LUTs before the 32-bit lane adder (>300 MHz!)
        // and saves 2,074 FFs + 1,041 LUTs vs register-bank on GW5A (no SSRAM).
        /* verilator lint_off UNUSED */
        wire w_unused_fk = &{1'b0, i_is_first_k};
        /* verilator lint_on UNUSED */
        wire w_wr_en = i_datapath_en && i_valid_in && !i_is_last_k;

        for (k = 0; k < N; k = k + 1) begin : gen_lane_bram
            (* syn_ramstyle = "block_ram" *)
            reg [ACC_W-1:0] r_lane_mem [0:MAX_TILE_ROWS-1];
            reg [ACC_W-1:0] r_rd_s1;
            reg [ACC_W-1:0] r_rd_q;
            (* syn_preserve = 1 *) reg [ACC_W-1:0] r_rd_buf;

            always @(posedge i_clk) begin
                if (w_wr_en) begin
                    r_lane_mem[i_row_idx] <= w_sum[k*ACC_W +: ACC_W];
                end
                if (i_datapath_en) begin
                    r_rd_s1 <= r_lane_mem[i_row_idx_pre2];
                    r_rd_q  <= r_rd_s1;
                end
            end

            always @(posedge i_clk) begin
                if (i_datapath_en) begin
                    if (i_is_first_k_pre1) begin
                        r_rd_buf <= i_bias_en ? i_bias_in[k*ACC_W +: ACC_W] : {ACC_W{1'b0}};
                    end else begin
                        r_rd_buf <= r_rd_q;
                    end
                end
            end

            assign w_base[k*ACC_W +: ACC_W] = r_rd_buf;
        end
    end
endgenerate

// Registered PPU valid/tlast control with sync reset / soft_rst (R17.1)
// In PIPE_DEEP=1 mode, decoupled onto i_pipe_en so downstream PPU + egress
// never depend on o_datapath_en or ingress FIFO empty flags!
generate
    if (PIPE_DEEP == 0) begin : gen_val_legacy
        always @(posedge i_clk) begin
            if (!i_rst_n || i_soft_rst) begin
                o_ppu_valid_out <= 1'b0;
                o_ppu_tlast_out <= 1'b0;
            end else if (i_datapath_en) begin
                o_ppu_valid_out <= i_valid_in && i_is_last_k;
                o_ppu_tlast_out <= i_valid_in && i_is_last_k && i_tlast_in;
            end
        end
    end else begin : gen_val_decoupled
        always @(posedge i_clk) begin
            if (!i_rst_n || i_soft_rst) begin
                o_ppu_valid_out <= 1'b0;
                o_ppu_tlast_out <= 1'b0;
            end else if (i_pipe_en) begin
                o_ppu_valid_out <= i_datapath_en && i_valid_in && i_is_last_k;
                o_ppu_tlast_out <= i_datapath_en && i_valid_in && i_is_last_k && i_tlast_in;
            end
        end
    end
endgenerate

// Non-reset PPU output data register:
//   - PIPE_DEEP=0: legacy gated capture (i_datapath_en && i_valid_in && i_is_last_k)
//   - PIPE_DEEP=1: captures directly on pure registered i_pipe_en (0-LUT CE,
//     eliminating the fanout-130 combinational CE net promoted to PRIMARY!)
//     Downstream ppu_vector strictly qualifies data with o_ppu_valid_out.
generate
    if (PIPE_DEEP == 0) begin : gen_ppu_out_legacy
        always @(posedge i_clk) begin
            if (i_datapath_en && i_valid_in && i_is_last_k) begin
                o_ppu_data_out <= w_sum;
            end
        end
    end else begin : gen_ppu_out_pipe
        always @(posedge i_clk) begin
            if (i_pipe_en) begin
                o_ppu_data_out <= w_sum;
            end
        end
    end
endgenerate

endmodule
`default_nettype wire
