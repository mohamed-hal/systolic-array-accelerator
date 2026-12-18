// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_rst_sync
// Author       : Team Spec2Signoff (Stage 2 SoC Integration)
// Created      : 2026-12-18
// Description  : 2-FF asynchronous-assert, synchronous-deassert reset
//                synchronizer (§6.5). Generates clean synchronous active-low
//                o_rst_n for the single 50 MHz SoC clock domain.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Async assert (i_arst_n), sync release (o_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_rst_sync (
    input  wire i_clk,
    input  wire i_arst_n,
    output wire o_rst_n
);

    (* ASYNC_REG = "TRUE" *) reg r_rst_meta_n;
    (* ASYNC_REG = "TRUE" *) reg r_rst_sync_n;

    always @(posedge i_clk or negedge i_arst_n) begin
        if (!i_arst_n) begin
            r_rst_meta_n <= 1'b0;
            r_rst_sync_n <= 1'b0;
        end else begin
            r_rst_meta_n <= 1'b1;
            r_rst_sync_n <= r_rst_meta_n;
        end
    end

    assign o_rst_n = r_rst_sync_n;

endmodule

`default_nettype wire
