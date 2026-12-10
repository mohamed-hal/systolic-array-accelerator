// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : spi_reg_file
// Author       : Member_7
// Created      : 2026-12-03
// Description  : AXI-Lite-facing SPI register file (CTRL/STATUS/DIV/TX/RX) with
//                WSTRB byte-merge, address-decode error flags, FIFO strobes,
//                and a sticky RX overrun flag
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module spi_reg_file #(
    parameter AXIL_AW = 6,
    parameter AXIL_DW = 32,
    parameter DIV_W   = 16,
    parameter SPI_W   = 8
) (
    // Clocks and Resets
    input  wire                      i_clk,
    input  wire                      i_rst_n,

    // Control / Handshake
    // Bus side (from axi_lite_slave_if, M10)
    input  wire                      i_reg_wr_en,
    input  wire                      i_reg_rd_en,
    output wire                      o_reg_wr_err,       // combinational
    output wire                      o_reg_rd_err,       // combinational
    // Core side (M13)
    input  wire                      i_core_rx_done,     // 1-cycle pulse from core
    // FIFO strobes
    output wire                      o_tx_push,
    output wire                      o_rx_pop,

    // Data Inputs
    input  wire [AXIL_AW-1:0]        i_reg_wr_addr,
    input  wire [AXIL_DW-1:0]        i_reg_wr_data,
    input  wire [AXIL_DW/8-1:0]      i_reg_wr_strb,
    input  wire [AXIL_AW-1:0]        i_reg_rd_addr,
    input  wire [SPI_W-1:0]          i_rx_fifo_data,     // FWFT head of RX FIFO

    // Data Outputs
    output reg  [AXIL_DW-1:0]        o_reg_rd_data,      // combinational
    output wire [SPI_W-1:0]          o_tx_push_data,

    // Configuration Outputs
    output wire                      o_cfg_cpol,
    output wire                      o_cfg_cpha,
    output wire [1:0]                o_cfg_dly,
    output wire [DIV_W-1:0]          o_cfg_div,
    output wire                      o_spi_irq_en,
    output wire                      o_spi_cs_n,
    output wire                      o_aux_dc,
    output wire                      o_aux_rst_n,

    // Status (live flags from FIFOs (M14) and core (M13))
    input  wire                      i_tx_full,
    input  wire                      i_tx_empty,
    input  wire                      i_rx_full,
    input  wire                      i_rx_empty,
    input  wire                      i_core_busy,
    // Sticky overrun level (used by M16 to build spi_irq)
    output wire                      o_rx_overrun
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    // Register map
    localparam [AXIL_AW-1:0] ADDR_CTRL   = 'h00;
    localparam [AXIL_AW-1:0] ADDR_STATUS = 'h04;
    localparam [AXIL_AW-1:0] ADDR_DIV    = 'h08;
    localparam [AXIL_AW-1:0] ADDR_TX     = 'h0C;
    localparam [AXIL_AW-1:0] ADDR_RX     = 'h10;

    // Reset values
    localparam [7:0]         CTRL_RST    = 8'b0000_0101; // cs_n=1, aux_rst_n=1
    localparam [DIV_W-1:0]   DIV_RST     = 124;

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // ------------------------------------------------------------------------
    // State Registers
    reg  [7:0]                  r_ctrl;
    reg  [DIV_W-1:0]            r_div;
    reg                         r_rx_overrun;

    // Write Strobe Mask (combinational)
    reg  [AXIL_DW-1:0]          c_wmask;
    integer                     b;

    // Write Address Decode
    wire                        w_wr_ctrl;
    wire                        w_wr_status;
    wire                        w_wr_div;
    wire                        w_wr_tx;
    wire                        w_wr_rx;
    wire                        w_wr_known;

    // Read Address Decode
    wire                        w_rd_ctrl;
    wire                        w_rd_status;
    wire                        w_rd_div;
    wire                        w_rd_tx;
    wire                        w_rd_rx;
    wire                        w_rd_known;

    // WSTRB Byte-Merge
    wire [7:0]                  w_ctrl_merged;
    wire [AXIL_DW-1:0]          w_div_ext;
    wire [AXIL_DW-1:0]          w_div_merged_w;
    wire [DIV_W-1:0]            w_div_merged;

    // Write-Side Checks and Strobes
    wire                        w_div_zero_wr;
    wire                        w_tx_attempt;
    wire                        w_tx_full_err;

    // Sticky Overrun / Status
    wire                        w_status_rd;
    wire                        w_overrun_set;
    wire [6:0]                  w_status_bits;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // Address decode (write and read are decoded independently)
    assign w_wr_ctrl   = (i_reg_wr_addr == ADDR_CTRL);
    assign w_wr_status = (i_reg_wr_addr == ADDR_STATUS);
    assign w_wr_div    = (i_reg_wr_addr == ADDR_DIV);
    assign w_wr_tx     = (i_reg_wr_addr == ADDR_TX);
    assign w_wr_rx     = (i_reg_wr_addr == ADDR_RX);
    assign w_wr_known  = w_wr_ctrl | w_wr_status | w_wr_div | w_wr_tx | w_wr_rx;

    assign w_rd_ctrl   = (i_reg_rd_addr == ADDR_CTRL);
    assign w_rd_status = (i_reg_rd_addr == ADDR_STATUS);
    assign w_rd_div    = (i_reg_rd_addr == ADDR_DIV);
    assign w_rd_tx     = (i_reg_rd_addr == ADDR_TX);
    assign w_rd_rx     = (i_reg_rd_addr == ADDR_RX);
    assign w_rd_known  = w_rd_ctrl | w_rd_status | w_rd_div | w_rd_tx | w_rd_rx;

    // WSTRB byte-merge: bytes with strobe=0 keep their old value
    assign w_ctrl_merged  = (r_ctrl & ~c_wmask[7:0]) | (i_reg_wr_data[7:0] & c_wmask[7:0]);

    // Merge on the full 32-bit word, then take the DIV_W low bits (DIV_W <= 32)
    assign w_div_ext      = {{(AXIL_DW-DIV_W){1'b0}}, r_div};
    assign w_div_merged_w = (w_div_ext & ~c_wmask) | (i_reg_wr_data & c_wmask);
    assign w_div_merged   = w_div_merged_w[DIV_W-1:0];

    // Write-side checks and strobes
    assign w_div_zero_wr  = i_reg_wr_en & w_wr_div & (w_div_merged == {DIV_W{1'b0}});
    assign w_tx_attempt   = i_reg_wr_en & w_wr_tx & i_reg_wr_strb[0]; // byte lane 0 required
    assign w_tx_full_err  = w_tx_attempt & i_tx_full;

    // Bus error responses
    assign o_reg_wr_err   = i_reg_wr_en & ( ~w_wr_known     // undefined address
                                          |  w_wr_status    // read-only
                                          |  w_wr_rx        // read-only
                                          |  w_div_zero_wr  // clk_div == 0
                                          |  w_tx_full_err );// TX FIFO full

    assign o_reg_rd_err   = i_reg_rd_en & ( ~w_rd_known                // undefined address
                                          |  w_rd_tx                   // write-only
                                          | (w_rd_rx & i_rx_empty) );  // RX FIFO empty

    // FIFO strobes
    assign o_tx_push      = w_tx_attempt & ~i_tx_full;
    assign o_tx_push_data = i_reg_wr_data[SPI_W-1:0];
    assign o_rx_pop       = i_reg_rd_en & w_rd_rx & ~i_rx_empty;

    // Sticky overrun control terms
    assign w_status_rd    = i_reg_rd_en & w_rd_status;
    assign w_overrun_set  = i_core_rx_done & i_rx_full;

    // Read mux status word (value seen before the sticky clear)
    assign w_status_bits  = { (i_core_busy | ~i_tx_empty),  // [6] busy
                              i_tx_full,                    // [5]
                              r_rx_overrun,                 // [4]
                              2'b00,                        // [3:2] reserved
                              i_tx_empty,                   // [1]
                              ~i_rx_empty };                // [0] rx_valid

    // Outputs straight from the config bits
    assign o_spi_cs_n     = r_ctrl[0];
    assign o_aux_dc       = r_ctrl[1];
    assign o_aux_rst_n    = r_ctrl[2];
    assign o_cfg_cpol     = r_ctrl[3];
    assign o_cfg_cpha     = r_ctrl[4];
    assign o_cfg_dly      = r_ctrl[6:5];
    assign o_spi_irq_en   = r_ctrl[7];
    assign o_cfg_div      = r_div;
    assign o_rx_overrun   = r_rx_overrun;

    // ------------------------------------------------------------------------
    // Combinational & Sequential always Blocks
    // ------------------------------------------------------------------------
    // Combinational: expand per-byte WSTRB into a per-bit write mask
    always @* begin
        for (b = 0; b < AXIL_DW/8; b = b + 1)
            c_wmask[b*8 +: 8] = {8{i_reg_wr_strb[b]}};
    end

    // Sequential: config registers + sticky rx_overrun
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_ctrl       <= CTRL_RST;
            r_div        <= DIV_RST;
            r_rx_overrun <= 1'b0;
        end else begin
            if (i_reg_wr_en && w_wr_ctrl)
                r_ctrl <= w_ctrl_merged;

            if (i_reg_wr_en && w_wr_div && !w_div_zero_wr)
                r_div <= w_div_merged;

            // set wins over clear in the same cycle (an overrun is never lost)
            if (w_overrun_set)
                r_rx_overrun <= 1'b1;
            else if (w_status_rd)
                r_rx_overrun <= 1'b0;
        end
    end

    // Combinational: read mux (value seen before the sticky clear)
    always @* begin
        o_reg_rd_data = {AXIL_DW{1'b0}};
        case (i_reg_rd_addr)
            ADDR_CTRL:   o_reg_rd_data[7:0]       = r_ctrl;
            ADDR_STATUS: o_reg_rd_data[6:0]       = w_status_bits;
            ADDR_DIV:    o_reg_rd_data[DIV_W-1:0] = r_div;
            ADDR_RX:     o_reg_rd_data[SPI_W-1:0] = i_rx_empty ? {SPI_W{1'b0}}
                                                               : i_rx_fifo_data;
            default:     o_reg_rd_data            = {AXIL_DW{1'b0}};
        endcase
    end

    // ------------------------------------------------------------------------
    // Sub-Module Instantiations & generate Blocks
    // ------------------------------------------------------------------------
    // (none)

endmodule
`default_nettype wire