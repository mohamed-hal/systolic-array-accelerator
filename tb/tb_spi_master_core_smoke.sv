// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : tb_spi_master_core_smoke
// Author       : Member_8
// Created      : 2026-12-10
// Description  : Standalone deterministic smoke test for spi_master_core (M13).
//                Verifies reset defaults, all 4 SPI modes (0-3), 1-cycle
//                rx_done pulse width, and defensive clk_div == 0 clamp.
// ============================================================================

`timescale 1ns / 1ps

module tb_spi_master_core_smoke;

    localparam integer DIV_W = 16;
    localparam integer SPI_W = 8;
    localparam realtime T_CLK = 20.0; // 50 MHz

    reg                 clk;
    reg                 rst_n;
    reg                 tx_start;
    reg  [SPI_W-1:0]    tx_data;
    reg  [DIV_W-1:0]    clk_div;
    reg                 cpol;
    reg                 cpha;
    reg  [1:0]          sample_delay;
    reg                 cs_n;

    wire                spi_sclk;
    wire                spi_mosi;
    wire                spi_miso;
    wire [SPI_W-1:0]    rx_data;
    wire                rx_done;
    wire                busy;

    integer             err_cnt;
    integer             done_pulses;

    spi_master_core #(
        .DIV_W (DIV_W),
        .SPI_W (SPI_W)
    ) dut (
        .i_clk          (clk),
        .i_rst_n        (rst_n),
        .r_tx_start     (tx_start),
        .w_clk_div      (clk_div),
        .w_cpol         (cpol),
        .w_cpha         (cpha),
        .w_sample_delay (sample_delay),
        .w_core_rx_done (rx_done),
        .w_core_busy    (busy),
        .r_tx_data      (tx_data),
        .i_spi_miso     (spi_miso),
        .o_spi_sclk     (spi_sclk),
        .o_spi_mosi     (spi_mosi),
        .w_core_rx_data (rx_data)
    );

    spi_slave_bfm #(
        .T_CO_NS   (0),
        .FILL_BYTE (8'hFF)
    ) u_bfm (
        .i_sclk (spi_sclk),
        .i_cs_n (cs_n),
        .i_mosi (spi_mosi),
        .o_miso (spi_miso)
    );

    initial clk = 1'b0;
    always #(T_CLK / 2.0) clk = ~clk;

    task automatic run_single_byte(
        input logic        m_cpol,
        input logic        m_cpha,
        input logic [15:0] m_div,
        input logic [1:0]  m_dly,
        input logic [7:0]  tx_b,
        input logic [7:0]  rx_b
    );
        logic [7:0] captured_rx;
        realtime    exp_hp;
        integer     timeout;
        begin
            cpol         = m_cpol;
            cpha         = m_cpha;
            clk_div      = m_div;
            sample_delay = m_dly;
            u_bfm.clear();
            u_bfm.set_mode(m_cpol, m_cpha);
            u_bfm.push_miso(rx_b);

            // Allow SCLK to settle to CPOL while CS_n is high
            repeat (2) @(posedge clk);
            @(negedge clk);
            cs_n     = 1'b0;
            tx_data  = tx_b;
            tx_start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            tx_start = 1'b0;

            // Count rx_done pulses and wait for completion
            done_pulses = 0;
            captured_rx = 8'h00;
            timeout     = 0;
            while (busy || (done_pulses == 0)) begin
                @(posedge clk);
                #1;
                if (rx_done) begin
                    done_pulses = done_pulses + 1;
                    captured_rx = rx_data;
                end
                timeout = timeout + 1;
                if (timeout > 2000) begin
                    $display("FAIL [smoke]: timeout in mode %0d div=%0d",
                             {m_cpol, m_cpha}, m_div);
                    err_cnt = err_cnt + 1;
                    disable run_single_byte;
                end
            end

            // Verify 1 extra idle cycle has rx_done == 0
            @(posedge clk);
            #1;
            if (rx_done !== 1'b0) begin
                $display("FAIL [smoke]: rx_done stayed high >1 cycle");
                err_cnt = err_cnt + 1;
            end
            cs_n = 1'b1;
            repeat (2) @(posedge clk);

            if (done_pulses != 1) begin
                $display("FAIL [smoke]: expected 1 rx_done pulse, got %0d",
                         done_pulses);
                err_cnt = err_cnt + 1;
            end
            if (captured_rx !== rx_b) begin
                $display("FAIL [smoke]: mode %0d RX got 0x%02h exp 0x%02h",
                         {m_cpol, m_cpha}, captured_rx, rx_b);
                err_cnt = err_cnt + 1;
            end
            u_bfm.expect_mosi(tx_b);

            exp_hp = ((m_div == 16'd0) ? 16'd1 : m_div) + 1;
            exp_hp = exp_hp * T_CLK;
            if (u_bfm.half_period != exp_hp) begin
                $display("FAIL [smoke]: div=%0d half_period got %0t exp %0t",
                         m_div, u_bfm.half_period, exp_hp);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    initial begin
        err_cnt      = 0;
        rst_n        = 1'b0;
        tx_start     = 1'b0;
        tx_data      = 8'h00;
        clk_div      = 16'd4;
        cpol         = 1'b0;
        cpha         = 1'b0;
        sample_delay = 2'd0;
        cs_n         = 1'b1;

        repeat (4) @(posedge clk);
        #1;
        if (busy !== 1'b0 || rx_done !== 1'b0 || spi_sclk !== 1'b0) begin
            $display("FAIL [smoke]: reset defaults mismatch");
            err_cnt = err_cnt + 1;
        end
        rst_n = 1'b1;

        // Test all 4 modes + clk_div=0 defensive clamp
        run_single_byte(1'b0, 1'b0, 16'd2, 2'd0, 8'hA5, 8'h3C);
        run_single_byte(1'b0, 1'b1, 16'd2, 2'd0, 8'h81, 8'h5A);
        run_single_byte(1'b1, 1'b0, 16'd2, 2'd0, 8'h7E, 8'hC3);
        run_single_byte(1'b1, 1'b1, 16'd2, 2'd0, 8'h55, 8'hAA);
        run_single_byte(1'b0, 1'b0, 16'd0, 2'd0, 8'hF0, 8'h0F); // clamp -> 1

        if (u_bfm.error_count != 0)
            err_cnt = err_cnt + u_bfm.error_count;

        if (err_cnt == 0)
            $display("=== PASS: tb_spi_master_core_smoke (0 errors) ===");
        else
            $display("=== FAIL: tb_spi_master_core_smoke (%0d errors) ===",
                     err_cnt);
        $finish;
    end

endmodule
