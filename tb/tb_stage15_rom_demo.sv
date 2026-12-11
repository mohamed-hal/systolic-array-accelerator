// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Testbench    : tb_stage15_rom_demo
// Description  : Verifies stage15_rom_demo_top (Tang Primer 25K Stage 1.5
//                bring-up wrapper) end-to-end with spi_slave_bfm in Mode 0:
//                1) Automatic power-on reset boot (no button press needed)
//                2) Hardware bit-exact GEMM check -> o_led_done=1, o_led_pass=1,
//                   o_led_fail=0
//                3) SPI Mode 0 5-byte telemetry capture: AA, 26, 00, 41, 00
//                4) S2 rerun button re-trigger verification
// ============================================================================
`timescale 1ns / 1ps

module tb_stage15_rom_demo;

    reg        clk;
    reg        btn_rst;
    reg        btn_rerun;
    wire       spi_sclk;
    wire       spi_mosi;
    wire       spi_miso;
    wire       spi_cs_n;
    wire       spi_aux_dc;
    wire       spi_aux_rst_n;
    wire       led_done;
    wire       led_pass;
    wire       led_fail;

    wire       bfm_rx_valid;
    wire [7:0] bfm_rx_byte;

    reg  [7:0] rx_log [0:15];
    integer    rx_cnt;
    integer    err_cnt;
    integer    wd;
    integer    i;

    reg  [7:0] exp_bytes [0:4];

    // 50 MHz Clock (20 ns)
    initial clk = 1'b0;
    always #10 clk = ~clk;

    // DUT: Stage 1.5 FPGA Bring-Up Top
    stage15_rom_demo_top u_dut (
        .i_clk           (clk),
        .i_btn_rst       (btn_rst),
        .i_btn_rerun     (btn_rerun),
        .i_spi_miso      (spi_miso),
        .o_spi_sclk      (spi_sclk),
        .o_spi_mosi      (spi_mosi),
        .o_spi_cs_n      (spi_cs_n),
        .o_spi_aux_dc    (spi_aux_dc),
        .o_spi_aux_rst_n (spi_aux_rst_n),
        .o_led_done      (led_done),
        .o_led_pass      (led_pass),
        .o_led_fail      (led_fail)
    );

    // SPI Mode 0 Slave BFM
    spi_slave_bfm u_bfm (
        .i_cpol       (1'b0),
        .i_cpha       (1'b0),
        .i_sclk       (spi_sclk),
        .i_cs_n       (spi_cs_n),
        .i_mosi       (spi_mosi),
        .o_miso       (spi_miso),
        .i_tx_byte    (8'h5A),
        .o_rx_byte    (bfm_rx_byte),
        .o_byte_valid (bfm_rx_valid)
    );

    // Capture SPI bytes from BFM
    always @(posedge bfm_rx_valid) begin
        if (rx_cnt < 16) begin
            rx_log[rx_cnt] = bfm_rx_byte;
            rx_cnt = rx_cnt + 1;
        end
    end

    task automatic check_frame(input string tag);
        begin
            if (rx_cnt !== 5) begin
                $display("[FAIL] %s: expected 5 SPI bytes, got %0d", tag, rx_cnt);
                err_cnt = err_cnt + 1;
            end else begin
                for (i = 0; i < 5; i = i + 1) begin
                    if (rx_log[i] !== exp_bytes[i]) begin
                        $display("[FAIL] %s SPI byte[%0d]: got 0x%02h exp 0x%02h",
                                 tag, i, rx_log[i], exp_bytes[i]);
                        err_cnt = err_cnt + 1;
                    end
                end
            end
        end
    endtask

    initial begin
        err_cnt      = 0;
        rx_cnt       = 0;
        btn_rst      = 1'b0;
        btn_rerun    = 1'b0;
        exp_bytes[0] = 8'hAA; // PASS marker
        exp_bytes[1] = 8'h26; // last_out_beat[7:0]
        exp_bytes[2] = 8'h00; // last_out_beat[15:8]
        exp_bytes[3] = 8'h41; // last_out_beat[23:16]
        exp_bytes[4] = 8'h00; // last_out_beat[31:24]

        // 1) Boot automatically via Power-On Reset (no btn_rst needed)
        wd = 0;
        while (led_done !== 1'b1) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 2000) $fatal(1, "[TIMEOUT] Boot waiting for o_led_done");
        end
        if (led_pass !== 1'b1 || led_fail !== 1'b0) begin
            $display("[FAIL] Boot LEDs: done=%b pass=%b fail=%b", led_done, led_pass, led_fail);
            err_cnt = err_cnt + 1;
        end

        // Wait for SPI CS_N to go low then return high after 5-byte frame
        wd = 0;
        while (spi_cs_n !== 1'b0) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 2000) $fatal(1, "[TIMEOUT] Boot waiting for SPI cs_n assertion");
        end
        wd = 0;
        while (spi_cs_n !== 1'b1) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 5000) $fatal(1, "[TIMEOUT] Boot waiting for SPI cs_n deassertion");
        end
        repeat (5) @(posedge clk);
        check_frame("BOOT");

        // 2) Re-trigger via S2 rerun button
        rx_cnt = 0;
        @(negedge clk);
        btn_rerun = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        btn_rerun = 1'b0;

        wd = 0;
        while (led_done !== 1'b1) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 2000) $fatal(1, "[TIMEOUT] Rerun waiting for o_led_done");
        end
        if (led_pass !== 1'b1 || led_fail !== 1'b0) begin
            $display("[FAIL] Rerun LEDs: done=%b pass=%b fail=%b", led_done, led_pass, led_fail);
            err_cnt = err_cnt + 1;
        end

        wd = 0;
        while (spi_cs_n !== 1'b0) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 2000) $fatal(1, "[TIMEOUT] Rerun waiting for SPI cs_n assertion");
        end
        wd = 0;
        while (spi_cs_n !== 1'b1) begin
            @(posedge clk);
            wd = wd + 1;
            if (wd > 5000) $fatal(1, "[TIMEOUT] Rerun waiting for SPI cs_n deassertion");
        end
        repeat (5) @(posedge clk);
        check_frame("RERUN");

        if (err_cnt == 0) begin
            $display("PASS: tb_stage15_rom_demo (BOOT + RERUN + 5-byte SPI Mode 0 frame, 0 errors)");
        end else begin
            $display("FAIL: tb_stage15_rom_demo (%0d errors)", err_cnt);
            $fatal(1, "tb_stage15_rom_demo failed");
        end
        $finish;
    end

endmodule
