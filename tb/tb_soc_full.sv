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
    wire        turbo_req;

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
        .i_uart_rx        (1'b1),
        .o_uart_tx        (),
        .o_pmod_led       (pmod_led),
        .o_led_ready      (led_ready),
        .o_led_done       (led_done),
        .o_cpu_trap       (cpu_trap),
        .o_gpio_scratch   (gpio_scratch),
        .o_turbo_req      (turbo_req)
    );

    integer cyc;
    integer irq0_seen;
    integer irq1_seen;
    integer dma_seen;
    integer errors;
    integer pwr_prof;
    // Cycle-accurate BSRAM & DSP CE/Read/Write duty-cycle counters
    integer c_bram_cea, c_bram_wrea, c_bram_rda, c_bram_ocea;
    integer c_bram_ceb, c_bram_wreb, c_bram_rdb, c_bram_oceb;
    integer c_rf_we, c_rf_ceb, c_rf_oce;
    integer c_acc_we, c_acc_ceb;
    integer c_grid_ce, c_ppu_ce_gated, c_ppu_ce_old;
    integer c_dce_en, c_dsp_s1_ce, c_dsp_zero_skip;
    integer c_accel_busy;
    // Active Conv2D/DMA burst window counters (while accel busy)
    integer b_bram_cea, b_bram_wrea, b_bram_rda;
    integer b_bram_ceb, b_bram_wreb, b_bram_rdb;
    integer b_rf_we, b_rf_ceb;
    integer b_acc_we, b_acc_ceb;
    integer b_grid_ce, b_ppu_ce_gated;
    reg [1023:0] vcd_file;

    initial begin
        pwr_prof = $test$plusargs("POWER_PROFILE");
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
        c_bram_cea = 0; c_bram_wrea = 0; c_bram_rda = 0; c_bram_ocea = 0;
        c_bram_ceb = 0; c_bram_wreb = 0; c_bram_rdb = 0; c_bram_oceb = 0;
        c_rf_we = 0; c_rf_ceb = 0; c_rf_oce = 0;
        c_acc_we = 0; c_acc_ceb = 0;
        c_grid_ce = 0; c_ppu_ce_gated = 0; c_ppu_ce_old = 0;
        c_dce_en = 0; c_dsp_s1_ce = 0; c_dsp_zero_skip = 0;
        c_accel_busy = 0;
        b_bram_cea = 0; b_bram_wrea = 0; b_bram_rda = 0;
        b_bram_ceb = 0; b_bram_wreb = 0; b_bram_rdb = 0;
        b_rf_we = 0; b_rf_ceb = 0;
        b_acc_we = 0; b_acc_ceb = 0;
        b_grid_ce = 0; b_ppu_ce_gated = 0;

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

            if (pwr_prof) begin
                if (dut.u_bram.w_a_ce)                        c_bram_cea  = c_bram_cea  + 1;
                if (dut.u_bram.w_port_a_we)                   c_bram_wrea = c_bram_wrea + 1;
                if (dut.u_bram.w_ar_hs && dut.u_bram.w_rd_in_range) c_bram_rda = c_bram_rda + 1;
                if (dut.u_bram.r_rd_s1)                       c_bram_ocea = c_bram_ocea + 1;
                if (dut.u_bram.i_b_en)                        c_bram_ceb  = c_bram_ceb  + 1;
                if (dut.u_bram.i_b_en && dut.u_bram.i_b_we)   c_bram_wreb = c_bram_wreb + 1;
                if (dut.u_bram.i_b_en && !dut.u_bram.i_b_we)  c_bram_rdb  = c_bram_rdb  + 1;
                if (dut.u_bram.r_b_rd_d1)                     c_bram_oceb = c_bram_oceb + 1;
                if (dut.gen_turbo_cpu.u_cpu.r_rf_we)          c_rf_we     = c_rf_we     + 1;
                if (dut.gen_turbo_cpu.u_cpu.w_rf_rd_ce)       c_rf_ceb    = c_rf_ceb    + 1;
                if (dut.gen_turbo_cpu.u_cpu.w_rf_rd_oce)      c_rf_oce    = c_rf_oce    + 1;
                if (dut.u_accel.w_acc_dp_en && dut.u_accel.w_core_acc_valid) c_acc_we = c_acc_we + 1;
                if (dut.u_accel.w_acc_dp_en)                  c_acc_ceb   = c_acc_ceb   + 1;
                if (dut.u_accel.w_grid_dp_en)                 c_grid_ce   = c_grid_ce   + 1;
                if (dut.u_accel.w_ppu_dp_en)                  c_ppu_ce_gated = c_ppu_ce_gated + 1;
                if (dut.u_accel.w_pipe_en)                    c_ppu_ce_old   = c_ppu_ce_old   + 1;
                if (dut.u_accel.w_dp_clk_en)                  c_dce_en       = c_dce_en       + 1;
                if (dut.u_accel.u_ppu.gen_ppu_channel[0].u_stage1.gen_deep_3cyc.w_dsp_ce)    c_dsp_s1_ce     = c_dsp_s1_ce     + 1;
                if (dut.u_accel.u_ppu.gen_ppu_channel[0].u_stage1.gen_deep_3cyc.w_zero_skip) c_dsp_zero_skip = c_dsp_zero_skip + 1;

                if (dut.u_accel.o_busy_flag) begin
                    c_accel_busy = c_accel_busy + 1;
                    if (dut.u_bram.w_a_ce)                        b_bram_cea  = b_bram_cea  + 1;
                    if (dut.u_bram.w_port_a_we)                   b_bram_wrea = b_bram_wrea + 1;
                    if (dut.u_bram.w_ar_hs && dut.u_bram.w_rd_in_range) b_bram_rda = b_bram_rda + 1;
                    if (dut.u_bram.i_b_en)                        b_bram_ceb  = b_bram_ceb  + 1;
                    if (dut.u_bram.i_b_en && dut.u_bram.i_b_we)   b_bram_wreb = b_bram_wreb + 1;
                    if (dut.u_bram.i_b_en && !dut.u_bram.i_b_we)  b_bram_rdb  = b_bram_rdb  + 1;
                    if (dut.gen_turbo_cpu.u_cpu.r_rf_we)          b_rf_we     = b_rf_we     + 1;
                    if (dut.gen_turbo_cpu.u_cpu.w_rf_rd_ce)       b_rf_ceb    = b_rf_ceb    + 1;
                    if (dut.u_accel.w_acc_dp_en && dut.u_accel.w_core_acc_valid) b_acc_we = b_acc_we + 1;
                    if (dut.u_accel.w_acc_dp_en)                  b_acc_ceb   = b_acc_ceb   + 1;
                    if (dut.u_accel.w_grid_dp_en)                 b_grid_ce   = b_grid_ce   + 1;
                    if (dut.u_accel.w_ppu_dp_en)                  b_ppu_ce_gated = b_ppu_ce_gated + 1;
                end
            end
        end

        if (pwr_prof) begin
            $display("PWR_PROF_FULL  cyc=%0d accel_busy=%0d dma_active=%0d", cyc, c_accel_busy, dma_seen);
            $display("PWR_PROF_BRAM  cea=%0d wrea=%0d rda=%0d ocea=%0d ceb=%0d wreb=%0d rdb=%0d oceb=%0d",
                     c_bram_cea, c_bram_wrea, c_bram_rda, c_bram_ocea, c_bram_ceb, c_bram_wreb, c_bram_rdb, c_bram_oceb);
            $display("PWR_PROF_RF    we=%0d ceb=%0d oce=%0d", c_rf_we, c_rf_ceb, c_rf_oce);
            $display("PWR_PROF_ACC   we=%0d ceb=%0d", c_acc_we, c_acc_ceb);
            $display("PWR_PROF_DSP   grid_ce=%0d ppu_ce_gated=%0d ppu_ce_old=%0d dce_en=%0d dsp_s1_ce=%0d dsp_zero_skip=%0d",
                     c_grid_ce, c_ppu_ce_gated, c_ppu_ce_old, c_dce_en, c_dsp_s1_ce, c_dsp_zero_skip);
            $display("PWR_PROF_PMU   zero_lanes=%0d tot_lanes=%0d turbo_cyc=%0d",
                     dut.u_gpio.r_zero_lanes, dut.u_gpio.r_tot_lanes, dut.u_gpio.r_turbo_cyc);
            $display("PWR_PROF_BURST busy=%0d bram_cea=%0d bram_wrea=%0d bram_rda=%0d bram_ceb=%0d bram_wreb=%0d bram_rdb=%0d rf_we=%0d rf_ceb=%0d acc_we=%0d acc_ceb=%0d grid_ce=%0d ppu_ce=%0d",
                     c_accel_busy, b_bram_cea, b_bram_wrea, b_bram_rda, b_bram_ceb, b_bram_wreb, b_bram_rdb,
                     b_rf_we, b_rf_ceb, b_acc_we, b_acc_ceb, b_grid_ce, b_ppu_ce_gated);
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
