// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : spi_fifo
// Author       : Member_7
// Created      : 2026-12-03
// Description  : Parameterized synchronous SPI FIFO (default depth 8) with
//                synchronous flush, occupancy count, and combinational read
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n), plus synchronous i_flush
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module spi_fifo #(
    parameter integer DATA_W = 8,
    parameter integer DEPTH  = 8,
    parameter integer PTR_W  = $clog2(DEPTH)
) (
    // Clocks and Resets
    input  wire                 i_clk,
    input  wire                 i_rst_n,

    // Control / Handshake
    input  wire                 i_flush,
    input  wire                 i_wr_en,
    input  wire                 i_rd_en,
    output wire                 o_full,
    output wire                 o_empty,

    // Data Interfaces
    input  wire [DATA_W-1:0]    i_wr_data,
    output wire [DATA_W-1:0]    o_rd_data,

    // Status
    output reg  [PTR_W:0]       o_count
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    // (none - see parameter list in module header)

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // Datapath Registers
    reg  [DATA_W-1:0]           r_mem [0:DEPTH-1];
    reg  [PTR_W-1:0]            r_wr_ptr;
    reg  [PTR_W-1:0]            r_rd_ptr;

    // Handshake Qualifiers
    wire                        w_do_rd;
    wire                        w_do_wr;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // Qualified read/write requests (write allowed when full only if reading)
    assign w_do_rd   = i_rd_en && !o_empty;
    assign w_do_wr   = i_wr_en && (!o_full || w_do_rd);

    // Status flags and combinational read port
    assign o_full    = (o_count == DEPTH);
    assign o_empty   = (o_count == 0);
    assign o_rd_data = r_mem[r_rd_ptr];

    // ------------------------------------------------------------------------
    // Combinational & Sequential always Blocks
    // ------------------------------------------------------------------------
    // Sequential: pointers, memory write, and occupancy counter
    always @(posedge i_clk) begin
        if (!i_rst_n || i_flush) begin
            r_wr_ptr <= {PTR_W{1'b0}};
            r_rd_ptr <= {PTR_W{1'b0}};
            o_count  <= {(PTR_W+1){1'b0}};
        end
        else begin
            if (w_do_wr) begin
                r_mem[r_wr_ptr] <= i_wr_data;
                r_wr_ptr        <= (r_wr_ptr == DEPTH - 1) ? {PTR_W{1'b0}}
                                                           : r_wr_ptr + 1'b1;
            end

            if (w_do_rd) begin
                r_rd_ptr <= (r_rd_ptr == DEPTH - 1) ? {PTR_W{1'b0}}
                                                    : r_rd_ptr + 1'b1;
            end

            o_count <= o_count + w_do_wr - w_do_rd;
        end
    end

    // ------------------------------------------------------------------------
    // Sub-Module Instantiations & generate Blocks
    // ------------------------------------------------------------------------
    // (none)

endmodule
`default_nettype wire