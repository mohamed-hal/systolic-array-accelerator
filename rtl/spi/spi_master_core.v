// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : spi_master_core
// Author       : Member 8 (RTL & Unit DV - SPI Core Engine)
// Created      : 2026-12-11
// Description  : Parameterized 8-bit full-duplex SPI Master engine (Module 13)
//                supporting Modes 0-3 (R11), defensive clk_div >= 1 clamping,
//                configurable 0..3 sys-clk MISO capture delay, and 1-cycle
//                o_rx_done strobe.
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
module spi_master_core #(
    parameter integer DIV_W = 16,
    parameter integer SPI_W = 8
) (
    // Clocks and Resets
    input  wire             i_clk,
    input  wire             i_rst_n,

    // Control / Handshake
    input  wire             i_tx_start,
    input  wire             i_cpol,
    input  wire             i_cpha,
    input  wire [1:0]       i_sample_delay,
    output reg              o_spi_sclk,
    output reg              o_spi_mosi,
    output reg              o_rx_done,
    output reg              o_busy,

    // Data Inputs
    input  wire             i_spi_miso,
    input  wire [DIV_W-1:0] i_clk_div,
    input  wire [SPI_W-1:0] i_tx_data,

    // Data Outputs
    output reg  [SPI_W-1:0] o_rx_data
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam [1:0]         ST_IDLE     = 2'd0;
localparam [1:0]         ST_TRANSFER = 2'd1;
localparam [1:0]         ST_FINISH   = 2'd2;

localparam integer       TOTAL_EDGES = 2 * SPI_W;
localparam integer       EDGE_W      = $clog2(TOTAL_EDGES + 1);
localparam integer       LAST_EDGE_I = TOTAL_EDGES - 1;
localparam integer       ONE_I       = 1;

localparam [DIV_W-1:0]   DIV_ZERO    = {DIV_W{1'b0}};
localparam [DIV_W-1:0]   DIV_ONE     = ONE_I[DIV_W-1:0];
localparam [EDGE_W-1:0]  EDGE_ZERO   = {EDGE_W{1'b0}};
localparam [EDGE_W-1:0]  EDGE_ONE    = ONE_I[EDGE_W-1:0];
localparam [EDGE_W-1:0]  EDGE_LAST   = LAST_EDGE_I[EDGE_W-1:0];

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Engine State & Latched Transfer Config Registers
reg  [1:0]        r_state;
reg               r_cpol;
reg               r_cpha;
reg  [1:0]        r_sample_delay;
reg  [DIV_W-1:0]  r_eff_div;
reg  [DIV_W-1:0]  r_div_cnt;
reg               r_div_tick;
reg  [EDGE_W-1:0] r_edge_cnt;
reg               r_first_edge_skip;

// Shift Registers & Delayed MISO Capture State
reg  [SPI_W-1:0]  r_tx_shreg;
reg  [SPI_W-1:0]  r_rx_shreg;
reg               r_cap_pending;
reg  [1:0]        r_dly_cnt;

// Combinational Timing & Edge Decode Wires
wire [DIV_W-1:0]  w_eff_div_in;
wire              w_sample_rising;
wire              w_next_is_rising;
wire              w_is_sample_edge;
wire              w_is_drive_edge;
wire              w_tick;

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Defensive prescaler clamp (clk_div == 0 treated as 1)
assign w_eff_div_in     = (i_clk_div == DIV_ZERO) ? DIV_ONE : i_clk_div;

// Rule R11: sample on rising edge iff CPOL == CPHA; drive on opposite edge
assign w_sample_rising  = (r_cpol == r_cpha);
assign w_next_is_rising = ~o_spi_sclk;
assign w_is_sample_edge = w_sample_rising ? w_next_is_rising : ~w_next_is_rising;
assign w_is_drive_edge  = ~w_is_sample_edge;
assign w_tick           = r_div_tick;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Full-duplex SPI Modes 0-3 FSM, shift registers, and delayed MISO capture
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        r_state           <= ST_IDLE;
        r_cpol            <= 1'b0;
        r_cpha            <= 1'b0;
        r_sample_delay    <= 2'd0;
        r_eff_div         <= DIV_ONE;
        r_div_cnt         <= DIV_ZERO;
        r_div_tick        <= 1'b0;
        r_edge_cnt        <= EDGE_ZERO;
        r_first_edge_skip <= 1'b0;
        r_tx_shreg        <= {SPI_W{1'b0}};
        r_rx_shreg        <= {SPI_W{1'b0}};
        r_cap_pending     <= 1'b0;
        r_dly_cnt         <= 2'd0;
        o_spi_sclk        <= 1'b0;
        o_spi_mosi        <= 1'b0;
        o_rx_data         <= {SPI_W{1'b0}};
        o_rx_done         <= 1'b0;
        o_busy            <= 1'b0;
    end else begin
        // Default: 1-cycle internal rx_done pulse
        o_rx_done <= 1'b0;

        // Handle delayed MISO capture countdown when sample_delay > 0
        if (r_cap_pending) begin
            if (r_dly_cnt == 2'd1) begin
                r_rx_shreg    <= {r_rx_shreg[SPI_W-2:0], i_spi_miso};
                r_cap_pending <= 1'b0;
                r_dly_cnt     <= 2'd0;
                if (r_state == ST_FINISH) begin
                    o_rx_data <= {r_rx_shreg[SPI_W-2:0], i_spi_miso};
                    o_rx_done <= 1'b1;
                    o_busy    <= 1'b0;
                    r_state   <= ST_IDLE;
                end
            end else begin
                r_dly_cnt <= r_dly_cnt - 2'd1;
            end
        end

        case (r_state)
            ST_IDLE : begin
                o_spi_sclk <= i_cpol;
                o_busy     <= 1'b0;
                if (i_tx_start) begin
                    r_cpol            <= i_cpol;
                    r_cpha            <= i_cpha;
                    r_sample_delay    <= i_sample_delay;
                    r_eff_div         <= w_eff_div_in;
                    r_div_cnt         <= w_eff_div_in;
                    r_div_tick        <= 1'b0;
                    r_edge_cnt        <= EDGE_ZERO;
                    r_first_edge_skip <= i_cpha;
                    // Pre-drive MSB onto MOSI before leading SCLK edge (R11.3)
                    o_spi_mosi        <= i_tx_data[SPI_W-1];
                    r_tx_shreg        <= {i_tx_data[SPI_W-2:0], 1'b0};
                    r_rx_shreg        <= {SPI_W{1'b0}};
                    r_cap_pending     <= 1'b0;
                    r_dly_cnt         <= 2'd0;
                    o_spi_sclk        <= i_cpol;
                    o_busy            <= 1'b1;
                    r_state           <= ST_TRANSFER;
                end
            end

            ST_TRANSFER : begin
                if (w_tick) begin
                    r_div_cnt  <= r_eff_div;
                    r_div_tick <= 1'b0;
                    o_spi_sclk <= ~o_spi_sclk;

                    if (w_is_sample_edge) begin
                        if (r_sample_delay == 2'd0) begin
                            r_rx_shreg <= {r_rx_shreg[SPI_W-2:0], i_spi_miso};
                        end else begin
                            r_cap_pending <= 1'b1;
                            r_dly_cnt     <= r_sample_delay;
                        end
                    end

                    if (w_is_drive_edge) begin
                        if (r_first_edge_skip) begin
                            // CPHA == 1: skip shift on leading edge to keep MSB
                            r_first_edge_skip <= 1'b0;
                        end else if (r_edge_cnt != EDGE_LAST) begin
                            o_spi_mosi <= r_tx_shreg[SPI_W-1];
                            r_tx_shreg <= {r_tx_shreg[SPI_W-2:0], 1'b0};
                        end
                    end

                    if (r_edge_cnt == EDGE_LAST) begin
                        if (w_is_sample_edge && (r_sample_delay == 2'd0)) begin
                            o_rx_data <= {r_rx_shreg[SPI_W-2:0], i_spi_miso};
                            o_rx_done <= 1'b1;
                            o_busy    <= 1'b0;
                            r_state   <= ST_IDLE;
                        end else if (w_is_sample_edge && (r_sample_delay != 2'd0)) begin
                            r_state <= ST_FINISH;
                        end else if (r_cap_pending) begin
                            r_state <= ST_FINISH;
                        end else begin
                            o_rx_data <= r_rx_shreg;
                            o_rx_done <= 1'b1;
                            o_busy    <= 1'b0;
                            r_state   <= ST_IDLE;
                        end
                    end else begin
                        r_edge_cnt <= r_edge_cnt + EDGE_ONE;
                    end
                end else begin
                    r_div_cnt  <= r_div_cnt - DIV_ONE;
                    r_div_tick <= (r_div_cnt == DIV_ONE);
                end
            end

            ST_FINISH : begin
                // Wait for final delayed MISO capture above to complete
                o_spi_sclk <= r_cpol;
            end

            default : begin
                r_state <= ST_IDLE;
                o_busy  <= 1'b0;
            end
        endcase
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
