// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : axi_lite_spi_master
// Author       : Member 7 (RTL - SPI FIFOs, Regs, Top & BFM)
// Created      : 2026-12-11
// Description  : Standalone AXI4-Lite SPI Master Peripheral IP (Module 16)
//                integrating shared axi_lite_slave_if (M10), spi_reg_file
//                (M15), depth-8 TX/RX spi_fifo instances (M14), and full-
//                duplex Modes 0-3 spi_master_core (M13) with R12 auto-feed.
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
module axi_lite_spi_master #(
    parameter integer AXIL_AW    = 6,
    parameter integer AXIL_DW    = 32,
    parameter integer DIV_W      = 16,
    parameter integer SPI_W      = 8,
    parameter integer SPI_FIFO_D = 8
) (
    // Clocks and Resets
    input  wire                   i_clk,
    input  wire                   i_rst_n,

    // Control / Handshake (AXI4-Lite Slave)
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

    // Data Inputs (AXI4-Lite & SPI MISO)
    input  wire [AXIL_AW-1:0]     i_s_axil_awaddr,
    input  wire [AXIL_DW-1:0]     i_s_axil_wdata,
    input  wire [(AXIL_DW/8)-1:0] i_s_axil_wstrb,
    input  wire [AXIL_AW-1:0]     i_s_axil_araddr,
    input  wire                   i_spi_miso,

    // Data Outputs (AXI4-Lite & SPI Serial)
    output wire [AXIL_DW-1:0]     o_s_axil_rdata,
    output wire                   o_spi_sclk,
    output wire                   o_spi_mosi,

    // Status / Error / Auxiliary / Interrupt Outputs
    output wire [1:0]             o_s_axil_bresp,
    output wire [1:0]             o_s_axil_rresp,
    output wire                   o_spi_cs_n,
    output wire                   o_aux_dc,
    output wire                   o_aux_rst_n,
    output wire                   o_spi_irq
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer FIFO_PTR_W = $clog2(SPI_FIFO_D);

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// AXI4-Lite Register Bus (M10 <-> M15)
wire                   w_reg_wr_en;
wire [AXIL_AW-1:0]     w_reg_wr_addr;
wire [AXIL_DW-1:0]     w_reg_wr_data;
wire [(AXIL_DW/8)-1:0] w_reg_wr_strb;
wire                   w_reg_rd_en;
wire [AXIL_AW-1:0]     w_reg_rd_addr;
wire [AXIL_DW-1:0]     w_reg_rd_data;
wire                   w_reg_wr_err;
wire                   w_reg_rd_err;

// TX & RX FIFO Interconnects (M14)
wire                   w_tx_push;
wire [SPI_W-1:0]       w_tx_push_data;
wire                   w_tx_fifo_rd_en;
wire [SPI_W-1:0]       w_tx_fifo_rd_data;
wire                   w_tx_full;
wire                   w_tx_empty;
wire                   w_rx_pop;
wire [SPI_W-1:0]       w_rx_fifo_rd_data;
wire                   w_rx_full;
wire                   w_rx_empty;
wire                   w_fifo_flush;

// SPI Core & Register Configuration Interconnects (M13 <-> M15)
wire                   w_cfg_cpol;
wire                   w_cfg_cpha;
wire [1:0]             w_cfg_dly;
wire [DIV_W-1:0]       w_cfg_div;
wire                   w_spi_irq_en;
wire                   w_rx_overrun;
wire                   w_core_busy;
wire [SPI_W-1:0]       w_core_rx_data;
wire                   w_core_rx_done;

// Internal TX Auto-Feed Sequencer (Rule R12)
wire                   w_launch;
reg                    r_tx_start;
reg  [SPI_W-1:0]       r_tx_data;

// Unused FIFO count sinks for Verilator -Wall hygiene
/* verilator lint_off UNUSED */
wire [FIFO_PTR_W:0]    w_tx_count_unused;
wire [FIFO_PTR_W:0]    w_rx_count_unused;
/* verilator lint_on UNUSED */

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
// Rule R12: launch interlock requires ~r_tx_start to prevent 2-cycle double pop
assign w_launch        = ~w_tx_empty && ~w_core_busy && ~r_tx_start;
assign w_tx_fifo_rd_en = w_launch;
assign w_fifo_flush    = 1'b0;

// Rule R16.2: level-sensitive IRQ (rx_overrun | rx_valid) gated by spi_irq_en
assign o_spi_irq       = (w_rx_overrun || ~w_rx_empty) && w_spi_irq_en;

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Register tx_start and FWFT tx_data on launch edge (Rule R12.3)
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        r_tx_start <= 1'b0;
        r_tx_data  <= {SPI_W{1'b0}};
    end else begin
        r_tx_start <= w_launch;
        if (w_launch) begin
            r_tx_data <= w_tx_fifo_rd_data;
        end
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Module 10 (Reused): Shared AXI4-Lite Slave Bridge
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

// Module 15: SPI MMIO Register File
spi_reg_file #(
    .AXIL_AW (AXIL_AW),
    .AXIL_DW (AXIL_DW),
    .DIV_W   (DIV_W),
    .SPI_W   (SPI_W)
) u_spi_regs (
    .i_clk          (i_clk),
    .i_rst_n        (i_rst_n),
    .i_reg_wr_en    (w_reg_wr_en),
    .i_reg_wr_strb  (w_reg_wr_strb),
    .i_reg_rd_en    (w_reg_rd_en),
    .o_reg_wr_err   (w_reg_wr_err),
    .o_reg_rd_err   (w_reg_rd_err),
    .i_tx_full      (w_tx_full),
    .i_tx_empty     (w_tx_empty),
    .i_rx_full      (w_rx_full),
    .i_rx_empty     (w_rx_empty),
    .i_core_busy    (w_core_busy || r_tx_start),
    .i_core_rx_done (w_core_rx_done),
    .o_tx_push      (w_tx_push),
    .o_rx_pop       (w_rx_pop),
    .i_reg_wr_addr  (w_reg_wr_addr),
    .i_reg_wr_data  (w_reg_wr_data),
    .i_reg_rd_addr  (w_reg_rd_addr),
    .i_rx_fifo_data (w_rx_fifo_rd_data),
    .o_reg_rd_data  (w_reg_rd_data),
    .o_tx_push_data (w_tx_push_data),
    .o_cfg_dly      (w_cfg_dly),
    .o_cfg_div      (w_cfg_div),
    .o_cfg_cpol     (w_cfg_cpol),
    .o_cfg_cpha     (w_cfg_cpha),
    .o_spi_irq_en   (w_spi_irq_en),
    .o_rx_overrun   (w_rx_overrun),
    .o_spi_cs_n     (o_spi_cs_n),
    .o_aux_dc       (o_aux_dc),
    .o_aux_rst_n    (o_aux_rst_n)
);

// Module 14 (Instance 1): Depth-8 TX FIFO
spi_fifo #(
    .DATA_W (SPI_W),
    .DEPTH  (SPI_FIFO_D),
    .PTR_W  (FIFO_PTR_W)
) u_tx_fifo (
    .i_clk     (i_clk),
    .i_rst_n   (i_rst_n),
    .i_flush   (w_fifo_flush),
    .i_wr_en   (w_tx_push),
    .i_rd_en   (w_tx_fifo_rd_en),
    .o_full    (w_tx_full),
    .o_empty   (w_tx_empty),
    .i_wr_data (w_tx_push_data),
    .o_rd_data (w_tx_fifo_rd_data),
    .o_count   (w_tx_count_unused)
);

// Module 14 (Instance 2): Depth-8 RX FIFO
spi_fifo #(
    .DATA_W (SPI_W),
    .DEPTH  (SPI_FIFO_D),
    .PTR_W  (FIFO_PTR_W)
) u_rx_fifo (
    .i_clk     (i_clk),
    .i_rst_n   (i_rst_n),
    .i_flush   (w_fifo_flush),
    .i_wr_en   (w_core_rx_done),
    .i_rd_en   (w_rx_pop),
    .o_full    (w_rx_full),
    .o_empty   (w_rx_empty),
    .i_wr_data (w_core_rx_data),
    .o_rd_data (w_rx_fifo_rd_data),
    .o_count   (w_rx_count_unused)
);

// Module 13: Full-Duplex SPI Modes 0-3 Core Engine
spi_master_core #(
    .DIV_W (DIV_W),
    .SPI_W (SPI_W)
) u_spi_core (
    .i_clk          (i_clk),
    .i_rst_n        (i_rst_n),
    .i_tx_start     (r_tx_start),
    .i_cpol         (w_cfg_cpol),
    .i_cpha         (w_cfg_cpha),
    .i_sample_delay (w_cfg_dly),
    .o_spi_sclk     (o_spi_sclk),
    .o_spi_mosi     (o_spi_mosi),
    .o_rx_done      (w_core_rx_done),
    .o_busy         (w_core_busy),
    .i_spi_miso     (i_spi_miso),
    .i_clk_div      (w_cfg_div),
    .i_tx_data      (r_tx_data),
    .o_rx_data      (w_core_rx_data)
);

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
