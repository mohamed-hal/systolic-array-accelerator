// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_top
// Author       : Team Spec2Signoff (Stage 2 & Stage 3 Full SoC Top-Level)
// Created      : 2026-12-18
// Description  : Complete Open-Source RISC-V AI Accelerator SoC integrating:
//                  - Open-Source PicoRV32 RV32I CPU (picorv32_axi, ISC License)
//                  - 32 KB Unified ITCM/DTCM True Dual-Port BSRAM (0x8000_0000)
//                  - Frozen Stage-1 4x4 Systolic AI Accelerator (0x4000_0000)
//                  - 2x Frozen Stage-1 AXI4-Lite SPI Master IPs:
//                      * SPI0 @ 0x4001_0000 (0.96" ST7735S IPS LCD PMOD)
//                      * SPI1 @ 0x4005_0000 (TF Card / Aux SPI Peripheral)
//                  - Stage-2 AXI4-Stream PIO Bridge (0x4002_0000, E3/R13/R14)
//                  - Stage-3 LUT-Only Descriptor Stream DMA (0x4003_0000, 0 DSP)
//                  - Board GPIO + 50 MHz Cycle Timer (0x4004_0000)
//                  - No-Hang Default SLVERR Trap Slave (0x0000_0000, R15)
//                Strictly complies with Spec §6.1-§6.7 & Rules R13-R16.
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Async external reset (i_arst_n) -> 2-FF sync active-low rst_n
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_top #(
    parameter         INIT_FILE_B0  = "",
    parameter         INIT_FILE_B1  = "",
    parameter         INIT_FILE_B2  = "",
    parameter         INIT_FILE_B3  = "",
    parameter integer USE_TURBO_CPU = 1
) (
    input  wire        i_clk,
    input  wire        i_arst_n,

    // SPI0: 0.96" ST7735S IPS LCD PMOD (0x4001_0000)
    output wire        o_spi0_sclk,
    output wire        o_spi0_mosi,
    input  wire        i_spi0_miso,
    output wire        o_spi0_cs_n,
    output wire        o_spi0_aux_dc,
    output wire        o_spi0_aux_rst_n,

    // SPI1: Auxiliary / TF Card SPI Master (0x4005_0000)
    output wire        o_spi1_sclk,
    output wire        o_spi1_mosi,
    input  wire        i_spi1_miso,
    output wire        o_spi1_cs_n,
    output wire        o_spi1_aux_dc,
    output wire        o_spi1_aux_rst_n,

    // Board GPIO & Onboard USB-C UART (0x4004_0000)
    input  wire [8:0]  i_btn_raw,
    input  wire        i_uart_rx,
    output wire        o_uart_tx,
    output wire [7:0]  o_pmod_led,
    output wire        o_led_ready,
    output wire        o_led_done,

    // Diagnostic / Simulation Observability & Hardware DFS Turbo Request
    output wire        o_cpu_trap,
    output wire [31:0] o_gpio_scratch,
    output wire        o_turbo_req
);

    localparam integer NUM_SLAVES = 8;

    // ------------------------------------------------------------------------
    // Synchronous Active-Low Reset (2-FF Sync + 4-Branch Fanout Tree, §6.5)
    // ------------------------------------------------------------------------
    wire w_rst_cpu_n;
    wire w_rst_accel_n;
    wire w_rst_bus_n;
    wire w_rst_periph_n;

    soc_rst_sync u_rst_sync (
        .i_clk          (i_clk),
        .i_arst_n       (i_arst_n),
        .o_rst_cpu_n    (w_rst_cpu_n),
        .o_rst_accel_n  (w_rst_accel_n),
        .o_rst_bus_n    (w_rst_bus_n),
        .o_rst_periph_n (w_rst_periph_n)
    );

    // ------------------------------------------------------------------------
    // PicoRV32 AXI4-Lite Master Wires
    // ------------------------------------------------------------------------
    wire        w_cpu_awvalid;
    wire        w_cpu_awready;
    wire [31:0] w_cpu_awaddr;
    wire [2:0]  w_cpu_awprot_unused;
    wire        w_cpu_wvalid;
    wire        w_cpu_wready;
    wire [31:0] w_cpu_wdata;
    wire [3:0]  w_cpu_wstrb;
    wire        w_cpu_bvalid;
    wire        w_cpu_bready;
    wire [1:0]  w_cpu_bresp_unused;
    wire        w_cpu_arvalid;
    wire        w_cpu_arready;
    wire [31:0] w_cpu_araddr;
    wire [2:0]  w_cpu_arprot_unused;
    wire        w_cpu_rvalid;
    wire        w_cpu_rready;
    wire [31:0] w_cpu_rdata;
    wire [1:0]  w_cpu_rresp_unused;

    wire        w_pcpi_valid_unused;
    wire [31:0] w_pcpi_insn_unused;
    wire [31:0] w_pcpi_rs1_unused;
    wire [31:0] w_pcpi_rs2_unused;
    wire [31:0] w_cpu_eoi_unused;
    wire        w_trace_valid_unused;
    wire [35:0] w_trace_data_unused;

    // Interrupt Lines (Rule R16: level-only, irq[0]=done_irq, irq[1]=spi0_irq)
    wire        w_accel_done_irq;
    wire        w_accel_busy;
    wire        w_spi0_irq;
    wire        w_spi1_irq_unused;
    wire        w_dma_done_unused;
    wire [31:0] w_cpu_irq;

    assign w_cpu_irq = {30'd0, w_spi0_irq, w_accel_done_irq};

    // ------------------------------------------------------------------------
    // Open-Source RV32I CPU: rv32i_turbo_core (241.9 MHz!) or picorv32_axi
    // ------------------------------------------------------------------------
    generate
        if (USE_TURBO_CPU != 0) begin : gen_turbo_cpu
            assign w_cpu_awprot_unused  = 3'd0;
            assign w_cpu_arprot_unused  = 3'd0;
            assign w_pcpi_valid_unused  = 1'b0;
            assign w_pcpi_insn_unused   = 32'd0;
            assign w_pcpi_rs1_unused    = 32'd0;
            assign w_pcpi_rs2_unused    = 32'd0;
            assign w_cpu_eoi_unused     = 32'd0;
            assign w_trace_valid_unused = 1'b0;
            assign w_trace_data_unused  = 36'd0;

            rv32i_turbo_core #(
                .PROGADDR_RESET (32'h8000_0000),
                .PROGADDR_IRQ   (32'h8000_0020),
                .STACKADDR      (32'h8000_7FF0)
            ) u_cpu (
                .i_clk          (i_clk),
                .i_rst_n        (w_rst_cpu_n),
                .o_trap         (o_cpu_trap),

                .o_axil_awvalid (w_cpu_awvalid),
                .i_axil_awready (w_cpu_awready),
                .o_axil_awaddr  (w_cpu_awaddr),

                .o_axil_wvalid  (w_cpu_wvalid),
                .i_axil_wready  (w_cpu_wready),
                .o_axil_wdata   (w_cpu_wdata),
                .o_axil_wstrb   (w_cpu_wstrb),

                .i_axil_bvalid  (w_cpu_bvalid),
                .o_axil_bready  (w_cpu_bready),

                .o_axil_arvalid (w_cpu_arvalid),
                .i_axil_arready (w_cpu_arready),
                .o_axil_araddr  (w_cpu_araddr),

                .i_axil_rvalid  (w_cpu_rvalid),
                .o_axil_rready  (w_cpu_rready),
                .i_axil_rdata   (w_cpu_rdata),

                .i_irq          (w_cpu_irq)
            );
        end else begin : gen_picorv32_cpu
            picorv32_axi #(
                .ENABLE_COUNTERS      (0),
                .ENABLE_COUNTERS64    (0),
                .ENABLE_REGS_16_31    (1),
                .ENABLE_REGS_DUALPORT (1),
                .TWO_STAGE_SHIFT      (1),
                .BARREL_SHIFTER       (1),
                .TWO_CYCLE_COMPARE    (0),
                .TWO_CYCLE_ALU        (0),
                .COMPRESSED_ISA       (0),
                .CATCH_MISALIGN       (1),
                .CATCH_ILLINSN        (1),
                .ENABLE_PCPI          (0),
                .ENABLE_MUL           (0),
                .ENABLE_FAST_MUL      (0),
                .ENABLE_DIV           (0),
                .ENABLE_IRQ           (1),
                .ENABLE_IRQ_QREGS     (1),
                .ENABLE_IRQ_TIMER     (0),
                .ENABLE_TRACE         (0),
                .REGS_INIT_ZERO       (0),
                .MASKED_IRQ           (32'h0000_0000),
                .LATCHED_IRQ          (32'h0000_0000),
                .PROGADDR_RESET       (32'h8000_0000),
                .PROGADDR_IRQ         (32'h8000_0020),
                .STACKADDR            (32'h8000_7FF0)
            ) u_cpu (
                .clk             (i_clk),
                .resetn          (w_rst_cpu_n),
                .trap            (o_cpu_trap),

                .mem_axi_awvalid (w_cpu_awvalid),
                .mem_axi_awready (w_cpu_awready),
                .mem_axi_awaddr  (w_cpu_awaddr),
                .mem_axi_awprot  (w_cpu_awprot_unused),

                .mem_axi_wvalid  (w_cpu_wvalid),
                .mem_axi_wready  (w_cpu_wready),
                .mem_axi_wdata   (w_cpu_wdata),
                .mem_axi_wstrb   (w_cpu_wstrb),

                .mem_axi_bvalid  (w_cpu_bvalid),
                .mem_axi_bready  (w_cpu_bready),

                .mem_axi_arvalid (w_cpu_arvalid),
                .mem_axi_arready (w_cpu_arready),
                .mem_axi_araddr  (w_cpu_araddr),
                .mem_axi_arprot  (w_cpu_arprot_unused),

                .mem_axi_rvalid  (w_cpu_rvalid),
                .mem_axi_rready  (w_cpu_rready),
                .mem_axi_rdata   (w_cpu_rdata),

                .pcpi_valid      (w_pcpi_valid_unused),
                .pcpi_insn       (w_pcpi_insn_unused),
                .pcpi_rs1        (w_pcpi_rs1_unused),
                .pcpi_rs2        (w_pcpi_rs2_unused),
                .pcpi_wr         (1'b0),
                .pcpi_rd         (32'd0),
                .pcpi_wait       (1'b0),
                .pcpi_ready      (1'b0),

                .irq             (w_cpu_irq),
                .eoi             (w_cpu_eoi_unused),
                .trace_valid     (w_trace_valid_unused),
                .trace_data      (w_trace_data_unused)
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // AXI4-Lite 1-to-8 Interconnect Decoder (§6.2)
    // ------------------------------------------------------------------------
    wire [31:0]             w_s_awaddr;
    wire [31:0]             w_s_wdata;
    wire [3:0]              w_s_wstrb;
    wire [31:0]             w_s_araddr;
    wire [NUM_SLAVES-1:0]   w_s_awvalid;
    wire [NUM_SLAVES-1:0]   w_s_awready;
    wire [NUM_SLAVES-1:0]   w_s_wvalid;
    wire [NUM_SLAVES-1:0]   w_s_wready;
    wire [NUM_SLAVES-1:0]   w_s_bvalid;
    wire [NUM_SLAVES*2-1:0] w_s_bresp;
    wire [NUM_SLAVES-1:0]   w_s_bready;
    wire [NUM_SLAVES-1:0]   w_s_arvalid;
    wire [NUM_SLAVES-1:0]   w_s_arready;
    wire [NUM_SLAVES-1:0]   w_s_rvalid;
    wire [NUM_SLAVES*32-1:0] w_s_rdata;
    wire [NUM_SLAVES*2-1:0] w_s_rresp;
    wire [NUM_SLAVES-1:0]   w_s_rready;

    soc_axil_decoder #(
        .NUM_SLAVES (NUM_SLAVES)
    ) u_decoder (
        .i_clk       (i_clk),
        .i_rst_n     (w_rst_bus_n),

        .i_m_awaddr  (w_cpu_awaddr),
        .i_m_awvalid (w_cpu_awvalid),
        .o_m_awready (w_cpu_awready),
        .i_m_wdata   (w_cpu_wdata),
        .i_m_wstrb   (w_cpu_wstrb),
        .i_m_wvalid  (w_cpu_wvalid),
        .o_m_wready  (w_cpu_wready),
        .o_m_bresp   (w_cpu_bresp_unused),
        .o_m_bvalid  (w_cpu_bvalid),
        .i_m_bready  (w_cpu_bready),
        .i_m_araddr  (w_cpu_araddr),
        .i_m_arvalid (w_cpu_arvalid),
        .o_m_arready (w_cpu_arready),
        .o_m_rdata   (w_cpu_rdata),
        .o_m_rresp   (w_cpu_rresp_unused),
        .o_m_rvalid  (w_cpu_rvalid),
        .i_m_rready  (w_cpu_rready),

        .o_s_awaddr  (w_s_awaddr),
        .o_s_wdata   (w_s_wdata),
        .o_s_wstrb   (w_s_wstrb),
        .o_s_araddr  (w_s_araddr),
        .o_s_awvalid (w_s_awvalid),
        .i_s_awready (w_s_awready),
        .o_s_wvalid  (w_s_wvalid),
        .i_s_wready  (w_s_wready),
        .i_s_bvalid  (w_s_bvalid),
        .i_s_bresp   (w_s_bresp),
        .o_s_bready  (w_s_bready),
        .o_s_arvalid (w_s_arvalid),
        .i_s_arready (w_s_arready),
        .i_s_rvalid  (w_s_rvalid),
        .i_s_rdata   (w_s_rdata),
        .i_s_rresp   (w_s_rresp),
        .o_s_rready  (w_s_rready)
    );

    // ------------------------------------------------------------------------
    // AXI4-Stream Wires & Stage-2 PIO / Stage-3 DMA Stream Mux
    // ------------------------------------------------------------------------
    wire [31:0] w_pio_w_tdata;
    wire        w_pio_w_tvalid;
    wire        w_pio_w_tuser;
    wire        w_pio_w_tlast;
    wire [31:0] w_pio_act_tdata;
    wire        w_pio_act_tvalid;
    wire        w_pio_act_tlast;
    wire        w_pio_out_tready;

    wire [31:0] w_dma_w_tdata;
    wire        w_dma_w_tvalid;
    wire        w_dma_w_tuser;
    wire        w_dma_w_tlast;
    wire [31:0] w_dma_act_tdata;
    wire        w_dma_act_tvalid;
    wire        w_dma_act_tlast;
    wire        w_dma_out_tready;
    wire        w_dma_active;

    wire [31:0] w_acc_w_tdata;
    wire        w_acc_w_tvalid;
    wire        w_acc_w_tuser;
    wire        w_acc_w_tlast;
    wire        w_acc_w_tready;
    wire [31:0] w_acc_act_tdata;
    wire        w_acc_act_tvalid;
    wire        w_acc_act_tlast;
    wire        w_acc_act_tready;
    wire [31:0] w_acc_out_tdata;
    wire        w_acc_out_tvalid;
    wire        w_acc_out_tlast;
    wire        w_acc_out_tready;

    assign w_acc_w_tdata    = w_dma_active ? w_dma_w_tdata    : w_pio_w_tdata;
    assign w_acc_w_tvalid   = w_dma_active ? w_dma_w_tvalid   : w_pio_w_tvalid;
    assign w_acc_w_tuser    = w_dma_active ? w_dma_w_tuser    : w_pio_w_tuser;
    assign w_acc_w_tlast    = w_dma_active ? w_dma_w_tlast    : w_pio_w_tlast;

    assign w_acc_act_tdata  = w_dma_active ? w_dma_act_tdata  : w_pio_act_tdata;
    assign w_acc_act_tvalid = w_dma_active ? w_dma_act_tvalid : w_pio_act_tvalid;
    assign w_acc_act_tlast  = w_dma_active ? w_dma_act_tlast  : w_pio_act_tlast;

    assign w_acc_out_tready = w_dma_active ? w_dma_out_tready : w_pio_out_tready;

    // ------------------------------------------------------------------------
    // Slave 0 (0x4000_0000): Frozen Stage-1 Systolic AI Accelerator (N=4)
    // ------------------------------------------------------------------------
    systolic_accelerator_top #(
        .N             (4),
        .DATA_W        (8),
        .ACC_W         (32),
        .MAX_TILE_ROWS (16),
        .AXIL_AW       (6),
        .AXIL_DW       (32),
        .USE_DCE_CG    (0)
    ) u_accel (
        .i_clk               (i_clk),
        .i_rst_n             (w_rst_accel_n),
        .i_s_axil_awaddr     (w_s_awaddr[5:0]),
        .i_s_axil_awvalid    (w_s_awvalid[0]),
        .o_s_axil_awready    (w_s_awready[0]),
        .i_s_axil_wdata      (w_s_wdata),
        .i_s_axil_wstrb      (w_s_wstrb),
        .i_s_axil_wvalid     (w_s_wvalid[0]),
        .o_s_axil_wready     (w_s_wready[0]),
        .o_s_axil_bresp      (w_s_bresp[0*2 +: 2]),
        .o_s_axil_bvalid     (w_s_bvalid[0]),
        .i_s_axil_bready     (w_s_bready[0]),
        .i_s_axil_araddr     (w_s_araddr[5:0]),
        .i_s_axil_arvalid    (w_s_arvalid[0]),
        .o_s_axil_arready    (w_s_arready[0]),
        .o_s_axil_rdata      (w_s_rdata[0*32 +: 32]),
        .o_s_axil_rresp      (w_s_rresp[0*2 +: 2]),
        .o_s_axil_rvalid     (w_s_rvalid[0]),
        .i_s_axil_rready     (w_s_rready[0]),
        .i_s_axis_act_tdata  (w_acc_act_tdata),
        .i_s_axis_act_tvalid (w_acc_act_tvalid),
        .i_s_axis_act_tlast  (w_acc_act_tlast),
        .o_s_axis_act_tready (w_acc_act_tready),
        .i_s_axis_w_tdata    (w_acc_w_tdata),
        .i_s_axis_w_tvalid   (w_acc_w_tvalid),
        .i_s_axis_w_tlast    (w_acc_w_tlast),
        .i_s_axis_w_tuser    (w_acc_w_tuser),
        .o_s_axis_w_tready   (w_acc_w_tready),
        .o_m_axis_out_tdata  (w_acc_out_tdata),
        .o_m_axis_out_tvalid (w_acc_out_tvalid),
        .o_m_axis_out_tlast  (w_acc_out_tlast),
        .i_m_axis_out_tready (w_acc_out_tready),
        .o_done_irq          (w_accel_done_irq),
        .o_busy_flag         (w_accel_busy)
    );

    // ------------------------------------------------------------------------
    // Slave 1 (0x4001_0000): Frozen Stage-1 SPI Master #0 (LCD PMOD)
    // ------------------------------------------------------------------------
    axi_lite_spi_master #(
        .AXIL_AW    (6),
        .AXIL_DW    (32),
        .DIV_W      (16),
        .SPI_W      (8),
        .SPI_FIFO_D (8)
    ) u_spi0 (
        .i_clk            (i_clk),
        .i_rst_n          (w_rst_periph_n),
        .i_s_axil_awaddr  (w_s_awaddr[5:0]),
        .i_s_axil_awvalid (w_s_awvalid[1]),
        .o_s_axil_awready (w_s_awready[1]),
        .i_s_axil_wdata   (w_s_wdata),
        .i_s_axil_wstrb   (w_s_wstrb),
        .i_s_axil_wvalid  (w_s_wvalid[1]),
        .o_s_axil_wready  (w_s_wready[1]),
        .o_s_axil_bresp   (w_s_bresp[1*2 +: 2]),
        .o_s_axil_bvalid  (w_s_bvalid[1]),
        .i_s_axil_bready  (w_s_bready[1]),
        .i_s_axil_araddr  (w_s_araddr[5:0]),
        .i_s_axil_arvalid (w_s_arvalid[1]),
        .o_s_axil_arready (w_s_arready[1]),
        .o_s_axil_rdata   (w_s_rdata[1*32 +: 32]),
        .o_s_axil_rresp   (w_s_rresp[1*2 +: 2]),
        .o_s_axil_rvalid  (w_s_rvalid[1]),
        .i_s_axil_rready  (w_s_rready[1]),
        .i_spi_miso       (i_spi0_miso),
        .o_spi_sclk       (o_spi0_sclk),
        .o_spi_mosi       (o_spi0_mosi),
        .o_spi_cs_n       (o_spi0_cs_n),
        .o_aux_dc         (o_spi0_aux_dc),
        .o_aux_rst_n      (o_spi0_aux_rst_n),
        .o_spi_irq        (w_spi0_irq)
    );

    // ------------------------------------------------------------------------
    // Slave 2 (0x4002_0000): Stage-2 CPU-to-Stream PIO Bridge (E3, R13, R14)
    // ------------------------------------------------------------------------
    soc_stream_pio #(
        .AXIL_AW (6),
        .AXIL_DW (32)
    ) u_stream_pio (
        .i_clk               (i_clk),
        .i_rst_n             (w_rst_bus_n),
        .i_s_axil_awaddr     (w_s_awaddr[5:0]),
        .i_s_axil_awvalid    (w_s_awvalid[2]),
        .o_s_axil_awready    (w_s_awready[2]),
        .i_s_axil_wdata      (w_s_wdata),
        .i_s_axil_wstrb      (w_s_wstrb),
        .i_s_axil_wvalid     (w_s_wvalid[2]),
        .o_s_axil_wready     (w_s_wready[2]),
        .o_s_axil_bresp      (w_s_bresp[2*2 +: 2]),
        .o_s_axil_bvalid     (w_s_bvalid[2]),
        .i_s_axil_bready     (w_s_bready[2]),
        .i_s_axil_araddr     (w_s_araddr[5:0]),
        .i_s_axil_arvalid    (w_s_arvalid[2]),
        .o_s_axil_arready    (w_s_arready[2]),
        .o_s_axil_rdata      (w_s_rdata[2*32 +: 32]),
        .o_s_axil_rresp      (w_s_rresp[2*2 +: 2]),
        .o_s_axil_rvalid     (w_s_rvalid[2]),
        .i_s_axil_rready     (w_s_rready[2]),
        .o_m_axis_w_tdata    (w_pio_w_tdata),
        .o_m_axis_w_tvalid   (w_pio_w_tvalid),
        .o_m_axis_w_tuser    (w_pio_w_tuser),
        .o_m_axis_w_tlast    (w_pio_w_tlast),
        .i_m_axis_w_tready   (w_dma_active ? 1'b0 : w_acc_w_tready),
        .o_m_axis_act_tdata  (w_pio_act_tdata),
        .o_m_axis_act_tvalid (w_pio_act_tvalid),
        .o_m_axis_act_tlast  (w_pio_act_tlast),
        .i_m_axis_act_tready (w_dma_active ? 1'b0 : w_acc_act_tready),
        .i_s_axis_out_tdata  (w_acc_out_tdata),
        .i_s_axis_out_tvalid (w_dma_active ? 1'b0 : w_acc_out_tvalid),
        .i_s_axis_out_tlast  (w_acc_out_tlast),
        .o_s_axis_out_tready (w_pio_out_tready)
    );

    // ------------------------------------------------------------------------
    // Slave 3 (0x4003_0000): Stage-3 LUT-Only Descriptor Stream DMA (0 DSP)
    // ------------------------------------------------------------------------
    wire        w_dma_mem_en;
    wire        w_dma_mem_we;
    wire [12:0] w_dma_mem_addr;
    wire [31:0] w_dma_mem_wdata;
    wire [31:0] w_dma_mem_rdata;

    soc_stream_dma #(
        .AXIL_AW (6),
        .AXIL_DW (32),
        .ADDR_W  (13)
    ) u_stream_dma (
        .i_clk               (i_clk),
        .i_rst_n             (w_rst_bus_n),
        .i_s_axil_awaddr     (w_s_awaddr[5:0]),
        .i_s_axil_awvalid    (w_s_awvalid[3]),
        .o_s_axil_awready    (w_s_awready[3]),
        .i_s_axil_wdata      (w_s_wdata),
        .i_s_axil_wstrb      (w_s_wstrb),
        .i_s_axil_wvalid     (w_s_wvalid[3]),
        .o_s_axil_wready     (w_s_wready[3]),
        .o_s_axil_bresp      (w_s_bresp[3*2 +: 2]),
        .o_s_axil_bvalid     (w_s_bvalid[3]),
        .i_s_axil_bready     (w_s_bready[3]),
        .i_s_axil_araddr     (w_s_araddr[5:0]),
        .i_s_axil_arvalid    (w_s_arvalid[3]),
        .o_s_axil_arready    (w_s_arready[3]),
        .o_s_axil_rdata      (w_s_rdata[3*32 +: 32]),
        .o_s_axil_rresp      (w_s_rresp[3*2 +: 2]),
        .o_s_axil_rvalid     (w_s_rvalid[3]),
        .i_s_axil_rready     (w_s_rready[3]),
        .o_mem_en            (w_dma_mem_en),
        .o_mem_we            (w_dma_mem_we),
        .o_mem_word_addr     (w_dma_mem_addr),
        .o_mem_wdata         (w_dma_mem_wdata),
        .i_mem_rdata         (w_dma_mem_rdata),
        .o_m_axis_w_tdata    (w_dma_w_tdata),
        .o_m_axis_w_tvalid   (w_dma_w_tvalid),
        .o_m_axis_w_tuser    (w_dma_w_tuser),
        .o_m_axis_w_tlast    (w_dma_w_tlast),
        .i_m_axis_w_tready   (w_dma_active ? w_acc_w_tready : 1'b0),
        .o_m_axis_act_tdata  (w_dma_act_tdata),
        .o_m_axis_act_tvalid (w_dma_act_tvalid),
        .o_m_axis_act_tlast  (w_dma_act_tlast),
        .i_m_axis_act_tready (w_dma_active ? w_acc_act_tready : 1'b0),
        .i_s_axis_out_tdata  (w_acc_out_tdata),
        .i_s_axis_out_tvalid (w_dma_active ? w_acc_out_tvalid : 1'b0),
        .i_s_axis_out_tlast  (w_acc_out_tlast),
        .o_s_axis_out_tready (w_dma_out_tready),
        .o_dma_active        (w_dma_active),
        .o_dma_done          (w_dma_done_unused)
    );

    // ------------------------------------------------------------------------
    // Slave 4 (0x4004_0000): Board GPIO + 50 MHz Cycle Timer
    // ------------------------------------------------------------------------
    soc_gpio_axil #(
        .AXIL_AW (6),
        .AXIL_DW (32)
    ) u_gpio (
        .i_clk            (i_clk),
        .i_rst_n          (w_rst_periph_n),
        .i_s_axil_awaddr  (w_s_awaddr[5:0]),
        .i_s_axil_awvalid (w_s_awvalid[4]),
        .o_s_axil_awready (w_s_awready[4]),
        .i_s_axil_wdata   (w_s_wdata),
        .i_s_axil_wstrb   (w_s_wstrb),
        .i_s_axil_wvalid  (w_s_wvalid[4]),
        .o_s_axil_wready  (w_s_wready[4]),
        .o_s_axil_bresp   (w_s_bresp[4*2 +: 2]),
        .o_s_axil_bvalid  (w_s_bvalid[4]),
        .i_s_axil_bready  (w_s_bready[4]),
        .i_s_axil_araddr  (w_s_araddr[5:0]),
        .i_s_axil_arvalid (w_s_arvalid[4]),
        .o_s_axil_arready (w_s_arready[4]),
        .o_s_axil_rdata   (w_s_rdata[4*32 +: 32]),
        .o_s_axil_rresp   (w_s_rresp[4*2 +: 2]),
        .o_s_axil_rvalid  (w_s_rvalid[4]),
        .i_s_axil_rready  (w_s_rready[4]),
        .i_btn_raw        (i_btn_raw),
        .i_uart_rx        (i_uart_rx),
        .o_uart_tx        (o_uart_tx),
        .i_accel_busy     (w_accel_busy),
        .i_dma_active     (w_dma_active),
        .i_acc_out_hs     (w_acc_out_tvalid & w_acc_out_tready),
        .i_acc_out_tdata  (w_acc_out_tdata),
        .o_pmod_led       (o_pmod_led),
        .o_led_ready      (o_led_ready),
        .o_led_done       (o_led_done),
        .o_scratch        (o_gpio_scratch),
        .o_turbo_req      (o_turbo_req)
    );

    // ------------------------------------------------------------------------
    // Slave 5 (0x4005_0000): Frozen Stage-1 SPI Master #1 (TF Card / Aux SPI)
    // ------------------------------------------------------------------------
    axi_lite_spi_master #(
        .AXIL_AW    (6),
        .AXIL_DW    (32),
        .DIV_W      (16),
        .SPI_W      (8),
        .SPI_FIFO_D (8)
    ) u_spi1 (
        .i_clk            (i_clk),
        .i_rst_n          (w_rst_periph_n),
        .i_s_axil_awaddr  (w_s_awaddr[5:0]),
        .i_s_axil_awvalid (w_s_awvalid[5]),
        .o_s_axil_awready (w_s_awready[5]),
        .i_s_axil_wdata   (w_s_wdata),
        .i_s_axil_wstrb   (w_s_wstrb),
        .i_s_axil_wvalid  (w_s_wvalid[5]),
        .o_s_axil_wready  (w_s_wready[5]),
        .o_s_axil_bresp   (w_s_bresp[5*2 +: 2]),
        .o_s_axil_bvalid  (w_s_bvalid[5]),
        .i_s_axil_bready  (w_s_bready[5]),
        .i_s_axil_araddr  (w_s_araddr[5:0]),
        .i_s_axil_arvalid (w_s_arvalid[5]),
        .o_s_axil_arready (w_s_arready[5]),
        .o_s_axil_rdata   (w_s_rdata[5*32 +: 32]),
        .o_s_axil_rresp   (w_s_rresp[5*2 +: 2]),
        .o_s_axil_rvalid  (w_s_rvalid[5]),
        .i_s_axil_rready  (w_s_rready[5]),
        .i_spi_miso       (i_spi1_miso),
        .o_spi_sclk       (o_spi1_sclk),
        .o_spi_mosi       (o_spi1_mosi),
        .o_spi_cs_n       (o_spi1_cs_n),
        .o_aux_dc         (o_spi1_aux_dc),
        .o_aux_rst_n      (o_spi1_aux_rst_n),
        .o_spi_irq        (w_spi1_irq_unused)
    );

    // ------------------------------------------------------------------------
    // Slave 6 (0x8000_0000): Unified 32 KB ITCM/DTCM True Dual-Port BSRAM
    // ------------------------------------------------------------------------
    soc_bram_axil #(
        .MEM_WORDS    (8192),
        .ADDR_W       (13),
        .INIT_FILE_B0 (INIT_FILE_B0),
        .INIT_FILE_B1 (INIT_FILE_B1),
        .INIT_FILE_B2 (INIT_FILE_B2),
        .INIT_FILE_B3 (INIT_FILE_B3)
    ) u_bram (
        .i_clk            (i_clk),
        .i_rst_n          (w_rst_bus_n),
        .i_s_axil_awaddr  (w_s_awaddr[15:0]),
        .i_s_axil_awvalid (w_s_awvalid[6]),
        .o_s_axil_awready (w_s_awready[6]),
        .i_s_axil_wdata   (w_s_wdata),
        .i_s_axil_wstrb   (w_s_wstrb),
        .i_s_axil_wvalid  (w_s_wvalid[6]),
        .o_s_axil_wready  (w_s_wready[6]),
        .o_s_axil_bresp   (w_s_bresp[6*2 +: 2]),
        .o_s_axil_bvalid  (w_s_bvalid[6]),
        .i_s_axil_bready  (w_s_bready[6]),
        .i_s_axil_araddr  (w_s_araddr[15:0]),
        .i_s_axil_arvalid (w_s_arvalid[6]),
        .o_s_axil_arready (w_s_arready[6]),
        .o_s_axil_rdata   (w_s_rdata[6*32 +: 32]),
        .o_s_axil_rresp   (w_s_rresp[6*2 +: 2]),
        .o_s_axil_rvalid  (w_s_rvalid[6]),
        .i_s_axil_rready  (w_s_rready[6]),
        .i_b_en           (w_dma_mem_en),
        .i_b_we           (w_dma_mem_we),
        .i_b_word_addr    (w_dma_mem_addr),
        .i_b_wdata        (w_dma_mem_wdata),
        .o_b_rdata        (w_dma_mem_rdata)
    );

    // ------------------------------------------------------------------------
    // Slave 7 (0x0000_0000 & Unmapped): No-Hang Default SLVERR Trap Slave (R15)
    // ------------------------------------------------------------------------
    soc_axil_default_slave #(
        .AXIL_DW (32)
    ) u_default_slave (
        .i_clk            (i_clk),
        .i_rst_n          (w_rst_bus_n),
        .i_s_axil_awvalid (w_s_awvalid[7]),
        .o_s_axil_awready (w_s_awready[7]),
        .i_s_axil_wvalid  (w_s_wvalid[7]),
        .o_s_axil_wready  (w_s_wready[7]),
        .o_s_axil_bresp   (w_s_bresp[7*2 +: 2]),
        .o_s_axil_bvalid  (w_s_bvalid[7]),
        .i_s_axil_bready  (w_s_bready[7]),
        .i_s_axil_arvalid (w_s_arvalid[7]),
        .o_s_axil_arready (w_s_arready[7]),
        .o_s_axil_rdata   (w_s_rdata[7*32 +: 32]),
        .o_s_axil_rresp   (w_s_rresp[7*2 +: 2]),
        .o_s_axil_rvalid  (w_s_rvalid[7]),
        .i_s_axil_rready  (w_s_rready[7])
    );

    // Sink unused debug outputs cleanly
    wire w_unused_sink;
    assign w_unused_sink = (^w_cpu_awprot_unused)
                         ^ (^w_cpu_arprot_unused)
                         ^ (^w_cpu_bresp_unused)
                         ^ (^w_cpu_rresp_unused)
                         ^ w_pcpi_valid_unused
                         ^ (^w_pcpi_insn_unused)
                         ^ (^w_pcpi_rs1_unused)
                         ^ (^w_pcpi_rs2_unused)
                         ^ (^w_cpu_eoi_unused)
                         ^ w_trace_valid_unused
                         ^ (^w_trace_data_unused)
                         ^ w_spi1_irq_unused
                         ^ w_dma_done_unused;

endmodule

`default_nettype wire
