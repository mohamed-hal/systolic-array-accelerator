// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : axi_lite_spi_master
// Author       : Member 7
// Created      : 2026-12-03
// Description  : AXI4-Lite SPI master top level. Integrates the AXI-Lite slave
//                bridge, SPI register file, TX/RX FIFOs and SPI engine, with a
//                TX auto-feed sequencer and a level-sensitive interrupt.
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module axi_lite_spi_master #(
    parameter AXIL_AW    = 6,
    parameter AXIL_DW    = 32,
    parameter DIV_W      = 16,
    parameter SPI_W      = 8,
    parameter SPI_FIFO_D = 8
) (
    // Clocks and Resets
    input  wire                     i_clk,
    input  wire                     i_rst_n,

    // Control / Handshake (AXI4-Lite slave)
    input  wire                     i_s_axil_awvalid,
    output wire                     o_s_axil_awready,
    input  wire                     i_s_axil_wvalid,
    output wire                     o_s_axil_wready,
    output wire                     o_s_axil_bvalid,
    input  wire                     i_s_axil_bready,
    input  wire                     i_s_axil_arvalid,
    output wire                     o_s_axil_arready,
    output wire                     o_s_axil_rvalid,
    input  wire                     i_s_axil_rready,

    // Data Inputs
    input  wire [AXIL_AW-1:0]       i_s_axil_awaddr,
    input  wire [AXIL_DW-1:0]       i_s_axil_wdata,
    input  wire [AXIL_DW/8-1:0]     i_s_axil_wstrb,
    input  wire [AXIL_AW-1:0]       i_s_axil_araddr,
    input  wire                     i_spi_miso,

    // Data Outputs
    output wire [1:0]               o_s_axil_bresp,
    output wire [AXIL_DW-1:0]       o_s_axil_rdata,
    output wire [1:0]               o_s_axil_rresp,
    output wire                     o_spi_sclk,
    output wire                     o_spi_mosi,
    output wire                     o_spi_cs_n,
    output wire                     o_aux_dc,
    output wire                     o_aux_rst_n,

    // Status: Stage-2 interrupt (level, active high)
    output wire                     o_spi_irq
);

    // ------------------------------------------------------------------------
    // Parameters & Localparams
    // ------------------------------------------------------------------------
    // (none - see parameter list in module header)

    // ------------------------------------------------------------------------
    // Internal Signal Declarations
    // (tx_start / tx_data / tx_fifo_rd_en never leave M16)
    // ------------------------------------------------------------------------
    // TX Auto-Feed Registers
    reg                             r_tx_start;
    reg  [SPI_W-1:0]                r_tx_data;
    reg                             r_fifo_flush_req;

    // TX Auto-Feed / Flush Control
    wire                            w_launch;
    wire                            w_tx_fifo_rd_en;
    wire                            w_core_busy_status;
    wire                            w_flush_pulse_m15;
    wire                            w_tx_fifo_flush;
    wire                            w_rx_fifo_flush;

    // M10 <-> M15 Interconnects
    wire                            w_reg_wr_en;
    wire                            w_reg_rd_en;
    wire [AXIL_AW-1:0]              w_reg_wr_addr;
    wire [AXIL_AW-1:0]              w_reg_rd_addr;
    wire [AXIL_DW-1:0]              w_reg_wr_data;
    wire [AXIL_DW-1:0]              w_reg_rd_data;
    wire [AXIL_DW/8-1:0]            w_reg_wr_strb;
    wire                            w_reg_wr_err;
    wire                            w_reg_rd_err;

    // M15 <-> FIFOs / Core Interconnects
    wire                            w_tx_push;
    wire                            w_rx_pop;
    wire [SPI_W-1:0]                w_tx_push_data;
    wire                            w_cfg_cpol;
    wire                            w_cfg_cpha;
    wire                            w_spi_irq_en;
    wire                            w_rx_overrun;
    wire [1:0]                      w_cfg_dly;
    wire [DIV_W-1:0]                w_cfg_div;

    // FIFO Flags / Data
    wire                            w_tx_full;
    wire                            w_tx_empty;
    wire                            w_rx_full;
    wire                            w_rx_empty;
    wire [SPI_W-1:0]                w_tx_fifo_rd_data;
    wire [SPI_W-1:0]                w_rx_fifo_rd_data;

    // SPI Core Interconnects
    wire                            w_core_busy;
    wire                            w_core_rx_done;
    wire [SPI_W-1:0]                w_core_rx_data;

    // ------------------------------------------------------------------------
    // Continuous Assignments
    // ------------------------------------------------------------------------
    // TX launch condition: FIFO has a byte, core idle, and no launch in the
    // last cycle. The ~r_tx_start term is mandatory: the core registers
    // tx_start, so core_busy rises one cycle late; without it two bytes would
    // be popped.
    assign w_launch           = ~w_tx_empty & ~w_core_busy & ~r_tx_start;
    assign w_tx_fifo_rd_en    = w_launch;                 // same-cycle FWFT pop

    // STATUS.busy must stay high from the TX push until the core is done.
    // Between the FIFO pop and core_busy rising, the FIFO is empty, the core
    // is not yet busy, but r_tx_start is high: include it so busy never glitches.
    assign w_core_busy_status = w_core_busy | r_tx_start;

    // Single-driver FIFO flush, gated by ~core_busy.
    // M15 currently has no flush output (see spec gap), so the request
    // source is tied low. Connect a real pulse here if one is agreed.
    assign w_flush_pulse_m15  = 1'b0;
    assign w_tx_fifo_flush    = r_fifo_flush_req;
    assign w_rx_fifo_flush    = r_fifo_flush_req;

    // Interrupt: level, gated by SPI_CTRL[7]; never includes tx_empty
    assign o_spi_irq          = (w_rx_overrun | ~w_rx_empty) & w_spi_irq_en;

    // ------------------------------------------------------------------------
    // Combinational & Sequential always Blocks
    // ------------------------------------------------------------------------
    // Sequential: TX auto-feed sequencer (start pulse + registered FIFO head)
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_tx_start <= 1'b0;
            r_tx_data  <= {SPI_W{1'b0}};
        end else begin
            r_tx_start <= w_launch;
            if (w_launch)
                r_tx_data <= w_tx_fifo_rd_data;           // registered copy of FWFT head
        end
    end

    // Sequential: FIFO flush request register
    always @(posedge i_clk) begin
        if (!i_rst_n) r_fifo_flush_req <= 1'b0;
        else          r_fifo_flush_req <= w_flush_pulse_m15 & ~w_core_busy;
    end

    // ------------------------------------------------------------------------
    // Sub-Module Instantiations & generate Blocks
    // ------------------------------------------------------------------------
    // M10: AXI4-Lite slave bridge (shared, owned by Member 4)
    axi_lite_slave_if #(
        .AXIL_AW (AXIL_AW),
        .AXIL_DW (AXIL_DW)
    ) u_axil (
        .i_clk            (i_clk),
        .i_rst_n          (i_rst_n),
        .i_s_axil_awaddr  (i_s_axil_awaddr),
        .i_s_axil_awvalid (i_s_axil_awvalid),
        .o_s_axil_awready (o_s_axil_awready),
        .i_s_axil_wdata   (i_s_axil_wdata),
        .i_s_axil_wstrb   (i_s_axil_wstrb),
        .i_s_axil_wvalid  (i_s_axil_wvalid),
        .o_s_axil_wready  (o_s_axil_wready),
        .o_s_axil_bresp   (o_s_axil_bresp),
        .o_s_axil_bvalid  (o_s_axil_bvalid),
        .i_s_axil_bready  (i_s_axil_bready),
        .i_s_axil_araddr  (i_s_axil_araddr),
        .i_s_axil_arvalid (i_s_axil_arvalid),
        .o_s_axil_arready (o_s_axil_arready),
        .o_s_axil_rdata   (o_s_axil_rdata),
        .o_s_axil_rresp   (o_s_axil_rresp),
        .o_s_axil_rvalid  (o_s_axil_rvalid),
        .i_s_axil_rready  (i_s_axil_rready),
        .w_reg_wr_en      (w_reg_wr_en),
        .w_reg_wr_addr    (w_reg_wr_addr),
        .w_reg_wr_data    (w_reg_wr_data),
        .w_reg_wr_strb    (w_reg_wr_strb),
        .w_reg_rd_en      (w_reg_rd_en),
        .w_reg_rd_addr    (w_reg_rd_addr),
        .w_reg_rd_data    (w_reg_rd_data),
        .w_reg_wr_err     (w_reg_wr_err),
        .w_reg_rd_err     (w_reg_rd_err)
    );

    // M15: register file
    spi_reg_file #(
        .AXIL_AW (AXIL_AW),
        .AXIL_DW (AXIL_DW),
        .DIV_W   (DIV_W),
        .SPI_W   (SPI_W)
    ) u_regs (
        .i_clk          (i_clk),
        .i_rst_n        (i_rst_n),
        .i_reg_wr_en    (w_reg_wr_en),
        .i_reg_rd_en    (w_reg_rd_en),
        .o_reg_wr_err   (w_reg_wr_err),
        .o_reg_rd_err   (w_reg_rd_err),
        .i_core_rx_done (w_core_rx_done),
        .o_tx_push      (w_tx_push),
        .o_rx_pop       (w_rx_pop),
        .i_reg_wr_addr  (w_reg_wr_addr),
        .i_reg_wr_data  (w_reg_wr_data),
        .i_reg_wr_strb  (w_reg_wr_strb),
        .i_reg_rd_addr  (w_reg_rd_addr),
        .i_rx_fifo_data (w_rx_fifo_rd_data),
        .o_reg_rd_data  (w_reg_rd_data),
        .o_tx_push_data (w_tx_push_data),
        .o_cfg_cpol     (w_cfg_cpol),
        .o_cfg_cpha     (w_cfg_cpha),
        .o_cfg_dly      (w_cfg_dly),
        .o_cfg_div      (w_cfg_div),
        .o_spi_irq_en   (w_spi_irq_en),
        .o_spi_cs_n     (o_spi_cs_n),
        .o_aux_dc       (o_aux_dc),
        .o_aux_rst_n    (o_aux_rst_n),
        .i_tx_full      (w_tx_full),
        .i_tx_empty     (w_tx_empty),
        .i_rx_full      (w_rx_full),
        .i_rx_empty     (w_rx_empty),
        .i_core_busy    (w_core_busy_status),
        .o_rx_overrun   (w_rx_overrun)
    );

    // M14: TX FIFO (CPU writes, auto-feed reads)
    spi_fifo #(
        .DATA_W (SPI_W),
        .DEPTH  (SPI_FIFO_D)
    ) u_tx_fifo (
        .i_clk     (i_clk),
        .i_rst_n   (i_rst_n),
        .i_flush   (w_tx_fifo_flush),
        .i_wr_en   (w_tx_push),
        .i_rd_en   (w_tx_fifo_rd_en),
        .o_full    (w_tx_full),
        .o_empty   (w_tx_empty),
        .i_wr_data (w_tx_push_data),
        .o_rd_data (w_tx_fifo_rd_data),
        .o_count   (/* unconnected */)
    );

    // M14: RX FIFO (core writes, CPU reads through M15)
    spi_fifo #(
        .DATA_W (SPI_W),
        .DEPTH  (SPI_FIFO_D)
    ) u_rx_fifo (
        .i_clk     (i_clk),
        .i_rst_n   (i_rst_n),
        .i_flush   (w_rx_fifo_flush),
        .i_wr_en   (w_core_rx_done),
        .i_rd_en   (w_rx_pop),
        .o_full    (w_rx_full),
        .o_empty   (w_rx_empty),
        .i_wr_data (w_core_rx_data),
        .o_rd_data (w_rx_fifo_rd_data),
        .o_count   (/* unconnected */)
    );

    // M13: SPI engine
    spi_master_core #(
        .DIV_W (DIV_W),
        .SPI_W (SPI_W)
    ) u_core (
        .i_clk          (i_clk),
        .i_rst_n        (i_rst_n),
        .r_tx_start     (r_tx_start),
        .r_tx_data      (r_tx_data),
        .w_clk_div      (w_cfg_div),
        .w_cpol         (w_cfg_cpol),
        .w_cpha         (w_cfg_cpha),
        .w_sample_delay (w_cfg_dly),
        .i_spi_miso     (i_spi_miso),
        .o_spi_sclk     (o_spi_sclk),
        .o_spi_mosi     (o_spi_mosi),
        .w_core_rx_data      (w_core_rx_data),
        .w_core_rx_done      (w_core_rx_done),
        .w_core_busy         (w_core_busy)
    );

endmodule
`default_nettype wire