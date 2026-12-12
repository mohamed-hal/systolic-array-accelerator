// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Testbench    : tb_stage15_rom_demo
// Description  : End-to-end simulation of the Tang Primer 25K Interactive AI
//                Demo (stage15_rom_demo_top with SIM_FAST=1):
//                1) Automatic POR boot -> Workload 1 (Golden 4x8x4 GEMM PASS)
//                2) Workload 2 (Real 4-Ch 3x3 Conv2D on u_accel -> BSRAM)
//                3) Live hardware utilization % computation
//                4) ST7735S 0.96" LCD init & Page 0 render via M16 SPI IP
//                5) Buttons PMOD (active-low) Page 0 -> 1 -> 2 -> 3 switching
//                6) Dock S2 Re-run trigger
// ============================================================================
`timescale 1ns / 1ps

module tb_stage15_rom_demo;

    reg        clk;
    reg        btn_rst;
    reg        btn_rerun;
    reg  [3:0] pmod_btn_n;
    reg  [3:0] pmod_alt_n;

    wire [7:0] pmod_led_n;
    wire       lcd_cs_n;
    wire       lcd_mosi;
    wire       lcd_dc;
    wire       lcd_sclk;
    wire       lcd_rst_n;
    wire       led_ready;
    wire       led_done;

    wire       bfm_miso;
    wire       bfm_rx_valid;
    wire [7:0] bfm_rx_byte;

    integer    spi_cmd_cnt;
    integer    spi_data_cnt;
    reg        seen_ramwr;
    integer    err_cnt;
    integer    wd;

    // 50 MHz Clock (20 ns)
    initial clk = 1'b0;
    always #10 clk = ~clk;

    stage15_rom_demo_top #(
        .SIM_FAST (1)
    ) u_dut (
        .i_clk        (clk),
        .i_btn_rst    (btn_rst),
        .i_btn_rerun  (btn_rerun),
        .i_pmod_btn_n (pmod_btn_n),
        .i_pmod_alt_n (pmod_alt_n),
        .o_pmod_led_n (pmod_led_n),
        .o_lcd_cs_n   (lcd_cs_n),
        .o_lcd_mosi   (lcd_mosi),
        .o_lcd_dc     (lcd_dc),
        .o_lcd_sclk   (lcd_sclk),
        .o_lcd_rst_n  (lcd_rst_n),
        .o_led_ready  (led_ready),
        .o_led_done   (led_done)
    );

    spi_slave_bfm u_lcd_bfm (
        .i_cpol       (1'b0),
        .i_cpha       (1'b0),
        .i_cs_n       (lcd_cs_n),
        .i_sclk       (lcd_sclk),
        .i_mosi       (lcd_mosi),
        .o_miso       (bfm_miso),
        .i_tx_byte    (8'h00),
        .o_rx_byte    (bfm_rx_byte),
        .o_byte_valid (bfm_rx_valid)
    );

    always @(posedge bfm_rx_valid) begin
        if (lcd_dc === 1'b0) begin
            spi_cmd_cnt = spi_cmd_cnt + 1;
            if (bfm_rx_byte === 8'h2C) seen_ramwr = 1'b1;
        end else begin
            spi_data_cnt = spi_data_cnt + 1;
        end
    end

    task automatic press_pmod_btn(input integer idx, input [1:0] exp_page);
        begin
            seen_ramwr   = 1'b0;
            spi_data_cnt = 0;
            @(negedge clk);
            pmod_btn_n[idx] = 1'b0; // Active-low press
            repeat (10) @(posedge clk);
            @(negedge clk);
            pmod_btn_n[idx] = 1'b1;

            wd = 0;
            while (pmod_led_n[3] !== 1'b1) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 200) $fatal(1, "[TIMEOUT] BTN%0d waiting for LCD busy", idx);
            end
            wd = 0;
            while (pmod_led_n[3] !== 1'b0) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 30000) $fatal(1, "[TIMEOUT] BTN%0d waiting for LCD ready", idx);
            end
            if ({ ~pmod_led_n[5], ~pmod_led_n[4] } !== exp_page) begin
                $display("[FAIL] BTN%0d page LED mismatch: got %0d exp %0d",
                         idx, { ~pmod_led_n[5], ~pmod_led_n[4] }, exp_page);
                err_cnt = err_cnt + 1;
            end
            if (!seen_ramwr || spi_data_cnt < 32) begin
                $display("[FAIL] BTN%0d LCD redraw incomplete: ramwr=%b data=%0d",
                         idx, seen_ramwr, spi_data_cnt);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    initial begin
        err_cnt      = 0;
        spi_cmd_cnt  = 0;
        spi_data_cnt = 0;
        seen_ramwr   = 1'b0;
        btn_rst      = 1'b0;
        btn_rerun    = 1'b0;
        pmod_btn_n   = 4'hF;
        pmod_alt_n   = 4'hF;

        // 1) Wait for BOTH Workload 1 (GEMM PASS) & Workload 2 (Conv2D DONE)
        wd = 0;
        while (led_done !== 1'b1) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 5000) $fatal(1, "[TIMEOUT] Boot waiting for GEMM + Conv2D done");
        end
        if (led_ready !== 1'b1 || pmod_led_n[0] !== 1'b0 ||
            pmod_led_n[1] !== 1'b1 || pmod_led_n[2] !== 1'b0) begin
            $display("[FAIL] Boot LEDs: ready=%b done=%b pmod_led_n=%b",
                     led_ready, led_done, pmod_led_n);
            err_cnt = err_cnt + 1;
        end
        $display("[INFO] Dual workload done: GEMM_CYC=%0d CONV_CYC=%0d CONV_ACT=%0d UTIL=%0d%0d%%",
                 u_dut.r_gemm_cyc, u_dut.r_conv_cyc, u_dut.r_conv_act,
                 u_dut.r_util_tens, u_dut.r_util_ones);

        // 2) Wait for initial ST7735S LCD Page 0 draw via M16 SPI IP
        wd = 0;
        while (pmod_led_n[3] !== 1'b0) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 50000) $fatal(1, "[TIMEOUT] Boot waiting for LCD Page 0 ready");
        end

        // 3) Test Buttons PMOD switching across Pages 1, 2 (Input/Edge), 3 (4-Ch Maps), 0
        press_pmod_btn(1, 2'd1);
        press_pmod_btn(2, 2'd2);
        press_pmod_btn(3, 2'd3);
        press_pmod_btn(0, 2'd0);

        // 4) Trigger S2 Re-run and verify Run #2 completes
        @(negedge clk);
        btn_rerun = 1'b1;
        repeat (10) @(posedge clk);
        @(negedge clk);
        btn_rerun = 1'b0;

        wd = 0;
        while (led_done !== 1'b0) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 200) $fatal(1, "[TIMEOUT] S2 Rerun did not start");
        end
        wd = 0;
        while (led_done !== 1'b1) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 5000) $fatal(1, "[TIMEOUT] S2 Rerun waiting for completion");
        end

        if (err_cnt == 0) begin
            $display("PASS: tb_stage15_rom_demo (GEMM + 4-Ch Conv2D + 4-Page Buttons/LCD, 0 errors)");
        end else begin
            $display("FAIL: tb_stage15_rom_demo (%0d errors)", err_cnt);
            $fatal(1, "tb_stage15_rom_demo failed");
        end
        $finish;
    end

endmodule
