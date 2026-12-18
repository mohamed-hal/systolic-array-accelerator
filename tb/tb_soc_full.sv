// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Testbench    : tb_soc_full
// Author       : Team Spec2Signoff (Stage 2 & Stage 3 Full SoC Verification)
// Created      : 2026-12-18
// Description  : End-to-end simulation of the complete open-source PicoRV32
//                RISC-V SoC executing compiled RV32I C firmware (sim_b0..b3.hex):
//                  1) Rule R15 Default Slave (0x0000_0000) & BRAM OOB trap test
//                  2) Stage 2 Stream PIO (0x4002_0000) + real irq[0] ISR (0x8000_0020)
//                  3) Stage 3 LUT-only Stream DMA (0x4003_0000): 4x8x4 + Multi-Tile
//                  4) Dual SPI Master (SPI0 + irq[1] ISR & SPI1 loopback)
//                  5) Live 32x32 4-Channel 3x3 CNN Conv2D via Stage 3 DMA
//                  6) Verifies 0 CPU traps, hardware IRQ handshakes, DMA speedup,
//                     and GPIO pass signature (0xCAFE_0001).
// ============================================================================

`timescale 1ns / 1ps

module tb_soc_full;

    localparam FW_B0 = "firmware/sim_b0.hex";
    localparam FW_B1 = "firmware/sim_b1.hex";
    localparam FW_B2 = "firmware/sim_b2.hex";
    localparam FW_B3 = "firmware/sim_b3.hex";

    reg         clk;
    reg         arst_n;

    wire        spi0_sclk, spi0_mosi, spi0_cs_n, spi0_dc, spi0_rst_n;
    wire        spi1_sclk, spi1_mosi, spi1_cs_n, spi1_dc, spi1_rst_n;
    reg  [8:0]  btn_raw;
    wire [7:0]  pmod_led;
    wire        led_ready, led_done;
    wire        cpu_trap;
    wire [31:0] gpio_scratch;

    // 50 MHz system clock (20 ns period)
    initial clk = 1'b0;
    always #10 clk = ~clk;

    // Full Open-Source RISC-V SoC DUT
    soc_top #(
        .INIT_FILE_B0 (FW_B0),
        .INIT_FILE_B1 (FW_B1),
        .INIT_FILE_B2 (FW_B2),
        .INIT_FILE_B3 (FW_B3)
    ) dut (
        .i_clk            (clk),
        .i_arst_n         (arst_n),
        .o_spi0_sclk      (spi0_sclk),
        .o_spi0_mosi      (spi0_mosi),
        .i_spi0_miso      (spi0_mosi), // Full-duplex loopback for SPI0 + irq[1]
        .o_spi0_cs_n      (spi0_cs_n),
        .o_spi0_aux_dc    (spi0_dc),
        .o_spi0_aux_rst_n (spi0_rst_n),
        .o_spi1_sclk      (spi1_sclk),
        .o_spi1_mosi      (spi1_mosi),
        .i_spi1_miso      (spi1_mosi), // Full-duplex loopback for SPI1
        .o_spi1_cs_n      (spi1_cs_n),
        .o_spi1_aux_dc    (spi1_dc),
        .o_spi1_aux_rst_n (spi1_rst_n),
        .i_btn_raw        (btn_raw),
        .o_pmod_led       (pmod_led),
        .o_led_ready      (led_ready),
        .o_led_done       (led_done),
        .o_cpu_trap       (cpu_trap),
        .o_gpio_scratch   (gpio_scratch)
    );

    integer cyc;
    integer irq0_seen;
    integer irq1_seen;
    integer dma_seen;
    integer errors;
    reg [1023:0] vcd_file;

    initial begin
        if ($value$plusargs("DUMP_VCD=%s", vcd_file)) begin
            $dumpfile(vcd_file);
            $dumpvars(0, dut);
        end
        arst_n    = 1'b0;
        btn_raw   = 9'd0;
        cyc       = 0;
        irq0_seen = 0;
        irq1_seen = 0;
        dma_seen  = 0;
        errors    = 0;

        repeat (10) @(posedge clk);
        arst_n = 1'b1;

        while ((gpio_scratch == 32'd0) && (cyc < 1500000)) begin
            @(posedge clk);
            cyc = cyc + 1;

            if (cpu_trap) begin
                $display("[FAIL] tb_soc_full: PicoRV32 CPU TRAP asserted at cycle %0d!", cyc);
                errors = errors + 1;
                $finish;
            end
            if (dut.w_accel_done_irq) irq0_seen = irq0_seen + 1;
            if (dut.w_spi0_irq)       irq1_seen = irq1_seen + 1;
            if (dut.w_dma_active)     dma_seen  = dma_seen  + 1;
        end

        repeat (20) @(posedge clk);

        if (gpio_scratch !== 32'hCAFE_0001) begin
            $display("[FAIL] tb_soc_full: Unexpected GPIO_SCRATCH=0x%08h at cycle %0d (expected 0xCAFE0001)", gpio_scratch, cyc);
            errors = errors + 1;
        end
        if (irq0_seen == 0) begin
            $display("[FAIL] tb_soc_full: irq[0] (done_irq) never asserted!");
            errors = errors + 1;
        end
        if (irq1_seen == 0) begin
            $display("[FAIL] tb_soc_full: irq[1] (spi0_irq) never asserted!");
            errors = errors + 1;
        end
        if (dma_seen == 0) begin
            $display("[FAIL] tb_soc_full: Stage-3 DMA never activated!");
            errors = errors + 1;
        end
        if (!led_ready || !led_done || !pmod_led[0]) begin
            $display("[FAIL] tb_soc_full: Board status LEDs mismatch (ready=%b done=%b pmod=0x%02h)", led_ready, led_done, pmod_led);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: tb_soc_full (Open-Source RV32I Turbo SoC + Trap + Stage2 PIO/IRQ0 + Stage3 DMA + Dual SPI/IRQ1 + Conv2D in %0d cycles, 0 errors)", cyc);
        end else begin
            $display("FAIL: tb_soc_full (%0d errors)", errors);
        end
        $finish;
    end

endmodule
