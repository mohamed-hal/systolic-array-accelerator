// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : tb_spi_master
// Author       : Member_8
// Created      : 2026-12-10
// Description  : Self-checking SystemVerilog testbench closing SPI Master IP
//                verification suites S1-S4 against Member 7's spi_slave_bfm.sv:
//                  S1: Modes 0-3 (Rule R11), first_edge_no_shift, sample_delay
//                      (0..3) with both ideal (0 ns) and delayed (45 ns) MISO
//                  S2: SPI_CLK_DIV reset/rates, clk_div=0 SLVERR, manual cs_n,
//                      aux_dc/aux_rst_n, and 80-clock SD card wake-up sequence
//                  S3: Depth-8 TX/RX FIFO bursts & R12 auto-feed, tx_full
//                      SLVERR, rx_empty SLVERR, sticky rx_overrun (clear-on-rd),
//                      and rx_valid persistence across back-to-back TX
//                  S4: AXI4-Lite decoupled AW/W, WSTRB byte-merge, unaligned/
//                      RO/WO/undefined SLVERR, R16 o_spi_irq gating, and reset
// ============================================================================

`timescale 1ns / 1ps

module tb_spi_master;

    // ------------------------------------------------------------------------
    // Parameters & Register Map Constants
    // ------------------------------------------------------------------------
    localparam integer  AXIL_AW     = 6;
    localparam integer  AXIL_DW     = 32;
    localparam integer  DIV_W       = 16;
    localparam integer  SPI_W       = 8;
    localparam integer  SPI_FIFO_D  = 8;
    localparam realtime T_CLK       = 20.0; // 50 MHz system clock

    localparam [5:0]    ADDR_CTRL   = 6'h00;
    localparam [5:0]    ADDR_STATUS = 6'h04;
    localparam [5:0]    ADDR_DIV    = 6'h08;
    localparam [5:0]    ADDR_TX     = 6'h0C;
    localparam [5:0]    ADDR_RX     = 6'h10;

    localparam [1:0]    RESP_OKAY   = 2'b00;
    localparam [1:0]    RESP_SLVERR = 2'b10;

    // ------------------------------------------------------------------------
    // DUT & BFM Interconnect Signals
    // ------------------------------------------------------------------------
    reg                  clk;
    reg                  rst_n;

    reg                  s_axil_awvalid;
    wire                 s_axil_awready;
    reg  [AXIL_AW-1:0]   s_axil_awaddr;

    reg                  s_axil_wvalid;
    wire                 s_axil_wready;
    reg  [AXIL_DW-1:0]   s_axil_wdata;
    reg  [AXIL_DW/8-1:0] s_axil_wstrb;

    wire                 s_axil_bvalid;
    reg                  s_axil_bready;
    wire [1:0]           s_axil_bresp;

    reg                  s_axil_arvalid;
    wire                 s_axil_arready;
    reg  [AXIL_AW-1:0]   s_axil_araddr;

    wire                 s_axil_rvalid;
    reg                  s_axil_rready;
    wire [AXIL_DW-1:0]   s_axil_rdata;
    wire [1:0]           s_axil_rresp;

    wire                 spi_sclk;
    wire                 spi_mosi;
    wire                 spi_cs_n;
    wire                 aux_dc;
    wire                 aux_rst_n;
    wire                 spi_irq;

    // Dual BFM mux: fast (T_CO_NS=0) vs slow board-delay (T_CO_NS=45)
    reg                  use_slow_bfm;
    wire                 bfm_cs_n_fast;
    wire                 bfm_cs_n_slow;
    wire                 miso_fast;
    wire                 miso_slow;
    wire                 spi_miso;

    integer              err_cnt;
    integer              pass_checks;

    assign bfm_cs_n_fast = use_slow_bfm ? 1'b1     : spi_cs_n;
    assign bfm_cs_n_slow = use_slow_bfm ? spi_cs_n : 1'b1;
    assign spi_miso      = use_slow_bfm ? miso_slow : miso_fast;

    // ------------------------------------------------------------------------
    // DUT & Slave BFM Instantiations
    // ------------------------------------------------------------------------
    axi_lite_spi_master #(
        .AXIL_AW    (AXIL_AW),
        .AXIL_DW    (AXIL_DW),
        .DIV_W      (DIV_W),
        .SPI_W      (SPI_W),
        .SPI_FIFO_D (SPI_FIFO_D)
    ) dut (
        .i_clk            (clk),
        .i_rst_n          (rst_n),
        .i_s_axil_awvalid (s_axil_awvalid),
        .o_s_axil_awready (s_axil_awready),
        .i_s_axil_wvalid  (s_axil_wvalid),
        .o_s_axil_wready  (s_axil_wready),
        .o_s_axil_bvalid  (s_axil_bvalid),
        .i_s_axil_bready  (s_axil_bready),
        .i_s_axil_arvalid (s_axil_arvalid),
        .o_s_axil_arready (s_axil_arready),
        .o_s_axil_rvalid  (s_axil_rvalid),
        .i_s_axil_rready  (s_axil_rready),
        .i_s_axil_awaddr  (s_axil_awaddr),
        .i_s_axil_wdata   (s_axil_wdata),
        .i_s_axil_wstrb   (s_axil_wstrb),
        .i_s_axil_araddr  (s_axil_araddr),
        .i_spi_miso       (spi_miso),
        .o_s_axil_bresp   (s_axil_bresp),
        .o_s_axil_rdata   (s_axil_rdata),
        .o_s_axil_rresp   (s_axil_rresp),
        .o_spi_sclk       (spi_sclk),
        .o_spi_mosi       (spi_mosi),
        .o_spi_cs_n       (spi_cs_n),
        .o_aux_dc         (aux_dc),
        .o_aux_rst_n      (aux_rst_n),
        .o_spi_irq        (spi_irq)
    );

    spi_slave_bfm #(
        .T_CO_NS   (0),
        .FILL_BYTE (8'hFF)
    ) u_bfm_fast (
        .i_sclk (spi_sclk),
        .i_cs_n (bfm_cs_n_fast),
        .i_mosi (spi_mosi),
        .o_miso (miso_fast)
    );

    spi_slave_bfm #(
        .T_CO_NS   (45),
        .FILL_BYTE (8'hFF)
    ) u_bfm_slow (
        .i_sclk (spi_sclk),
        .i_cs_n (bfm_cs_n_slow),
        .i_mosi (spi_mosi),
        .o_miso (miso_slow)
    );

    // ------------------------------------------------------------------------
    // Clock Generator
    // ------------------------------------------------------------------------
    initial clk = 1'b0;
    always #(T_CLK / 2.0) clk = ~clk;

    // ------------------------------------------------------------------------
    // Helper Verification Tasks
    // ------------------------------------------------------------------------
    task automatic check_eq32(
        input string       tag,
        input logic [31:0] got,
        input logic [31:0] exp
    );
        begin
            if (got !== exp) begin
                $display("FAIL @%0t [%s]: got=0x%08h exp=0x%08h",
                         $time, tag, got, exp);
                err_cnt = err_cnt + 1;
            end else begin
                pass_checks = pass_checks + 1;
            end
        end
    endtask

    task automatic check_bit(
        input string tag,
        input logic  got,
        input logic  exp
    );
        begin
            if (got !== exp) begin
                $display("FAIL @%0t [%s]: got=%b exp=%b",
                         $time, tag, got, exp);
                err_cnt = err_cnt + 1;
            end else begin
                pass_checks = pass_checks + 1;
            end
        end
    endtask

    // Pack SPI_CTRL word helper
    function automatic logic [31:0] pack_ctrl(
        input logic       cs_n_i,
        input logic       dc_i,
        input logic       aux_rst_i,
        input logic       cpol_i,
        input logic       cpha_i,
        input logic [1:0] dly_i,
        input logic       irq_en_i
    );
        pack_ctrl = {24'd0, irq_en_i, dly_i, cpha_i, cpol_i,
                     aux_rst_i, dc_i, cs_n_i};
    endfunction

    // AXI4-Lite Write with decoupled AW/W skew control:
    //   skew == 0 : AW and W asserted together
    //   skew >  0 : AW leads W by `skew` cycles
    //   skew <  0 : W leads AW by `-skew` cycles
    task automatic axil_write(
        input  logic [5:0]  addr,
        input  logic [31:0] data,
        input  logic [3:0]  strb,
        input  integer      skew,
        input  logic [1:0]  exp_resp
    );
        bit aw_done;
        bit w_done;
        integer cyc;
        begin
            aw_done = 1'b0;
            w_done  = 1'b0;
            cyc     = 0;

            @(negedge clk);
            s_axil_awaddr  = addr;
            s_axil_wdata   = data;
            s_axil_wstrb   = strb;
            s_axil_bready  = 1'b1;

            if (skew == 0) begin
                s_axil_awvalid = 1'b1;
                s_axil_wvalid  = 1'b1;
            end else if (skew > 0) begin
                s_axil_awvalid = 1'b1;
                s_axil_wvalid  = 1'b0;
            end else begin
                s_axil_awvalid = 1'b0;
                s_axil_wvalid  = 1'b1;
            end

            while (!(aw_done && w_done)) begin
                @(posedge clk);
                if (s_axil_awvalid && s_axil_awready) aw_done = 1'b1;
                if (s_axil_wvalid  && s_axil_wready)  w_done  = 1'b1;
                cyc = cyc + 1;

                @(negedge clk);
                if (aw_done) s_axil_awvalid = 1'b0;
                if (w_done)  s_axil_wvalid  = 1'b0;

                if (skew > 0 && !w_done && cyc >= skew)
                    s_axil_wvalid = 1'b1;
                if (skew < 0 && !aw_done && cyc >= -skew)
                    s_axil_awvalid = 1'b1;
            end

            // Wait for exact B-channel handshake cycle
            @(posedge clk);
            while (!(s_axil_bvalid && s_axil_bready)) @(posedge clk);
            if (s_axil_bresp !== exp_resp) begin
                $display("FAIL @%0t [axil_wr 0x%02h]: bresp got=%b exp=%b",
                         $time, addr, s_axil_bresp, exp_resp);
                err_cnt = err_cnt + 1;
            end else begin
                pass_checks = pass_checks + 1;
            end
            @(negedge clk);
            s_axil_bready = 1'b0;
        end
    endtask

    // AXI4-Lite Read task
    task automatic axil_read(
        input  logic [5:0]  addr,
        output logic [31:0] rdata,
        input  logic [1:0]  exp_resp
    );
        begin
            @(negedge clk);
            s_axil_araddr  = addr;
            s_axil_arvalid = 1'b1;
            s_axil_rready  = 1'b1;

            @(posedge clk);
            while (!s_axil_arready) @(posedge clk);
            @(negedge clk);
            s_axil_arvalid = 1'b0;

            // Wait for exact R-channel handshake cycle
            @(posedge clk);
            while (!(s_axil_rvalid && s_axil_rready)) @(posedge clk);
            rdata = s_axil_rdata;
            if (s_axil_rresp !== exp_resp) begin
                $display("FAIL @%0t [axil_rd 0x%02h]: rresp got=%b exp=%b",
                         $time, addr, s_axil_rresp, exp_resp);
                err_cnt = err_cnt + 1;
            end else begin
                pass_checks = pass_checks + 1;
            end
            @(negedge clk);
            s_axil_rready = 1'b0;
        end
    endtask

    // Poll SPI_STATUS[6] (busy) until 0
    task automatic wait_spi_idle(input integer max_polls);
        logic [31:0] st;
        integer p;
        begin
            p = 0;
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            while (st[6] !== 1'b0 && p < max_polls) begin
                repeat (4) @(posedge clk);
                axil_read(ADDR_STATUS, st, RESP_OKAY);
                p = p + 1;
            end
            if (st[6] !== 1'b0) begin
                $display("FAIL @%0t [wait_spi_idle]: busy timeout", $time);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    // Apply synchronous reset
    task automatic apply_reset();
        begin
            @(negedge clk);
            rst_n          = 1'b0;
            s_axil_awvalid = 1'b0;
            s_axil_awaddr  = 6'd0;
            s_axil_wvalid  = 1'b0;
            s_axil_wdata   = 32'd0;
            s_axil_wstrb   = 4'hF;
            s_axil_bready  = 1'b0;
            s_axil_arvalid = 1'b0;
            s_axil_araddr  = 6'd0;
            s_axil_rready  = 1'b0;
            use_slow_bfm   = 1'b0;
            repeat (5) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
            repeat (2) @(posedge clk);
        end
    endtask

    // ========================================================================
    // SUITE S1: Modes 0-3, first_edge_no_shift, and sample_delay (0..3)
    // ========================================================================
    task automatic run_suite_s1();
        logic [7:0]  tx_pat [0:4];
        logic [7:0]  rx_pat [0:4];
        logic [31:0] rd;
        integer      m;
        integer      dly;
        integer      i;
        logic        cpol_m;
        logic        cpha_m;
        begin
            $display("\n--- Running Suite S1: Modes 0-3 & sample_delay ---");
            tx_pat[0] = 8'h00; tx_pat[1] = 8'hFF; tx_pat[2] = 8'hA5;
            tx_pat[3] = 8'h81; tx_pat[4] = 8'h5A;

            rx_pat[0] = 8'h3C; rx_pat[1] = 8'h80; rx_pat[2] = 8'h01;
            rx_pat[3] = 8'hFE; rx_pat[4] = 8'h55;

            // Part A: All 4 modes at T_CO_NS = 0, clk_div = 2, sample_delay = 0
            use_slow_bfm = 1'b0;
            axil_write(ADDR_DIV, 32'd2, 4'hF, 0, RESP_OKAY);

            for (m = 0; m < 4; m = m + 1) begin
                cpol_m = m[1];
                cpha_m = m[0];

                // Set mode while CS_n = 1 (required before CS_n falls)
                axil_write(ADDR_CTRL,
                           pack_ctrl(1'b1, 1'b0, 1'b1, cpol_m, cpha_m,
                                     2'd0, 1'b0),
                           4'hF, 0, RESP_OKAY);
                repeat (2) @(posedge clk);
                u_bfm_fast.clear();
                u_bfm_fast.set_mode(cpol_m, cpha_m);
                for (i = 0; i < 5; i = i + 1)
                    u_bfm_fast.push_miso(rx_pat[i]);

                // Assert CS_n = 0
                axil_write(ADDR_CTRL,
                           pack_ctrl(1'b0, 1'b0, 1'b1, cpol_m, cpha_m,
                                     2'd0, 1'b0),
                           4'hF, 0, RESP_OKAY);

                // Push 5 bytes back-to-back into TX FIFO
                for (i = 0; i < 5; i = i + 1)
                    axil_write(ADDR_TX, {24'd0, tx_pat[i]}, 4'hF, 0, RESP_OKAY);

                wait_spi_idle(500);
                u_bfm_fast.wait_bytes(5, 500_000);

                // Deassert CS_n = 1
                axil_write(ADDR_CTRL,
                           pack_ctrl(1'b1, 1'b0, 1'b1, cpol_m, cpha_m,
                                     2'd0, 1'b0),
                           4'hF, 0, RESP_OKAY);

                for (i = 0; i < 5; i = i + 1) begin
                    u_bfm_fast.expect_mosi(tx_pat[i]);
                    axil_read(ADDR_RX, rd, RESP_OKAY);
                    check_eq32($sformatf("S1_M%0d_RX%0d", m, i),
                               rd, {24'd0, rx_pat[i]});
                end
            end

            // Part B: Realistic board delay (T_CO_NS=45 ns @ 50 MHz, clk_div=1
            //         -> half-period=40 ns) verifying sample_delay = 1, 2, 3
            //         across all 4 modes (including CPHA=1 final-bit safety)
            use_slow_bfm = 1'b1;
            axil_write(ADDR_DIV, 32'd1, 4'hF, 0, RESP_OKAY);

            for (m = 0; m < 4; m = m + 1) begin
                cpol_m = m[1];
                cpha_m = m[0];
                for (dly = 1; dly <= 3; dly = dly + 1) begin
                    axil_write(ADDR_CTRL,
                               pack_ctrl(1'b1, 1'b0, 1'b1, cpol_m, cpha_m,
                                         dly[1:0], 1'b0),
                               4'hF, 0, RESP_OKAY);
                    repeat (2) @(posedge clk);
                    u_bfm_slow.clear();
                    u_bfm_slow.set_mode(cpol_m, cpha_m);
                    u_bfm_slow.push_miso(8'hC3);
                    u_bfm_slow.push_miso(8'h7E);

                    axil_write(ADDR_CTRL,
                               pack_ctrl(1'b0, 1'b0, 1'b1, cpol_m, cpha_m,
                                         dly[1:0], 1'b0),
                               4'hF, 0, RESP_OKAY);
                    axil_write(ADDR_TX, 32'h0000_00A5, 4'hF, 0, RESP_OKAY);
                    axil_write(ADDR_TX, 32'h0000_003C, 4'hF, 0, RESP_OKAY);

                    wait_spi_idle(500);
                    u_bfm_slow.wait_bytes(2, 500_000);

                    axil_write(ADDR_CTRL,
                               pack_ctrl(1'b1, 1'b0, 1'b1, cpol_m, cpha_m,
                                         dly[1:0], 1'b0),
                               4'hF, 0, RESP_OKAY);

                    u_bfm_slow.expect_mosi(8'hA5);
                    u_bfm_slow.expect_mosi(8'h3C);
                    axil_read(ADDR_RX, rd, RESP_OKAY);
                    check_eq32($sformatf("S1_DLY%0d_M%0d_B0", dly, m),
                               rd, 32'h0000_00C3);
                    axil_read(ADDR_RX, rd, RESP_OKAY);
                    check_eq32($sformatf("S1_DLY%0d_M%0d_B1", dly, m),
                               rd, 32'h0000_007E);
                end
            end

            use_slow_bfm = 1'b0;
        end
    endtask

    // ========================================================================
    // SUITE S2: SPI_CLK_DIV rates, clk_div=0 SLVERR, manual pins & SD wake-up
    // ========================================================================
    task automatic run_suite_s2();
        logic [31:0] rd;
        integer      i;
        begin
            $display("\n--- Running Suite S2: Prescaler, Manual Pins & SD ---");
            apply_reset();

            // Verify reset defaults
            axil_read(ADDR_CTRL, rd, RESP_OKAY);
            check_eq32("S2_CTRL_RST", rd, 32'h0000_0005);
            check_bit("S2_CSN_RST", spi_cs_n, 1'b1);
            check_bit("S2_DC_RST", aux_dc, 1'b0);
            check_bit("S2_AUXRST_RST", aux_rst_n, 1'b1);

            axil_read(ADDR_DIV, rd, RESP_OKAY);
            check_eq32("S2_DIV_RST", rd, 32'd124);

            // Attempt writing clk_div = 0 -> must return SLVERR and hold 124
            axil_write(ADDR_DIV, 32'd0, 4'hF, 0, RESP_SLVERR);
            axil_read(ADDR_DIV, rd, RESP_OKAY);
            check_eq32("S2_DIV_HOLD_124", rd, 32'd124);

            // Verify default 200 kHz half-period = (124+1)*20ns = 2500ns
            u_bfm_fast.clear();
            u_bfm_fast.set_mode(1'b0, 1'b0);
            u_bfm_fast.push_miso(8'h99);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b0, 1'b1, 1'b0, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);
            check_bit("S2_AUX_DC_HI", aux_dc, 1'b1);
            check_bit("S2_AUX_RST_LO", aux_rst_n, 1'b0);

            axil_write(ADDR_TX, 32'h0000_0055, 4'hF, 0, RESP_OKAY);
            wait_spi_idle(1000);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b1, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);
            if (u_bfm_fast.half_period != 2500.0) begin
                $display("FAIL [S2_DIV124_HP]: got %0t exp 2500",
                         u_bfm_fast.half_period);
                err_cnt = err_cnt + 1;
            end else begin
                pass_checks = pass_checks + 1;
            end
            u_bfm_fast.expect_mosi(8'h55);
            axil_read(ADDR_RX, rd, RESP_OKAY);
            check_eq32("S2_DIV124_RX", rd, 32'h0000_0099);

            // Verify clk_div = 4 (5 MHz -> half_period = 100 ns)
            axil_write(ADDR_DIV, 32'd4, 4'hF, 0, RESP_OKAY);
            u_bfm_fast.clear();
            u_bfm_fast.set_mode(1'b0, 1'b0);
            u_bfm_fast.push_miso(8'h42);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b0, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);
            axil_write(ADDR_TX, 32'h0000_00AA, 4'hF, 0, RESP_OKAY);
            wait_spi_idle(500);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b1, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);
            if (u_bfm_fast.half_period != 100.0) begin
                $display("FAIL [S2_DIV4_HP]: got %0t exp 100",
                         u_bfm_fast.half_period);
                err_cnt = err_cnt + 1;
            end else begin
                pass_checks = pass_checks + 1;
            end
            u_bfm_fast.expect_mosi(8'hAA);
            axil_read(ADDR_RX, rd, RESP_OKAY);
            check_eq32("S2_DIV4_RX", rd, 32'h0000_0042);

            // SD Card wake-up: >=74 clocks (10 bytes = 80 clocks) with CS_n = 1
            u_bfm_fast.clear();
            u_bfm_fast.set_mode(1'b0, 1'b0);
            axil_write(ADDR_DIV, 32'd1, 4'hF, 0, RESP_OKAY);
            for (i = 0; i < 10; i = i + 1) begin
                axil_write(ADDR_TX, 32'h0000_00FF, 4'hF, 0, RESP_OKAY);
                wait_spi_idle(200);
                axil_read(ADDR_RX, rd, RESP_OKAY);
            end
            check_eq32("S2_SD_WAKEUP_80CLK", u_bfm_fast.idle_clocks, 32'd80);
        end
    endtask

    // ========================================================================
    // SUITE S3: Depth-8 FIFOs, R12 Auto-Feed, SLVERR, Overrun & rx_valid
    // ========================================================================
    task automatic run_suite_s3();
        logic [31:0] rd;
        logic [31:0] st;
        integer      i;
        begin
            $display("\n--- Running Suite S3: FIFOs, Overrun & rx_valid ---");
            apply_reset();

            // Read RX when empty -> returns 0 + SLVERR
            axil_read(ADDR_RX, rd, RESP_SLVERR);
            check_eq32("S3_RX_EMPTY_DATA", rd, 32'h0000_0000);

            // Use slow clk_div=20 so first byte stays shifting while we fill
            // all 8 slots of TX FIFO (1 in core + 8 in FIFO = 9 writes OK,
            // 10th write hits tx_full -> SLVERR!)
            axil_write(ADDR_DIV, 32'd20, 4'hF, 0, RESP_OKAY);
            u_bfm_fast.clear();
            u_bfm_fast.set_mode(1'b0, 1'b0);
            for (i = 0; i < 9; i = i + 1)
                u_bfm_fast.push_miso(8'hB0 + i[7:0]);

            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b0, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);

            // Push 1st byte (auto-feed immediately pops it into core)
            axil_write(ADDR_TX, 32'h0000_0010, 4'hF, 0, RESP_OKAY);
            // Push 8 more bytes to fill TX FIFO completely (depth 8)
            for (i = 1; i <= 8; i = i + 1)
                axil_write(ADDR_TX, 32'h0000_0010 + i, 4'hF, 0, RESP_OKAY);

            // Confirm tx_full == 1 and busy == 1
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_TX_FULL_SET", st[5], 1'b1);
            check_bit("S3_BUSY_SET", st[6], 1'b1);

            // Extra write while tx_full == 1 must return SLVERR (not dropped)
            axil_write(ADDR_TX, 32'h0000_00EE, 4'hF, 0, RESP_SLVERR);

            // Wait via BFM (not STATUS polling!) so rx_overrun is not cleared early
            u_bfm_fast.wait_bytes(9, 1_000_000);
            repeat (40) @(posedge clk);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b1, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);

            // Verify all 9 MOSI bytes arrived intact (no double-pop, no loss)
            u_bfm_fast.wait_bytes(9, 1_000_000);
            for (i = 0; i < 9; i = i + 1)
                u_bfm_fast.expect_mosi(8'h10 + i[7:0]);

            // First STATUS read must show rx_overrun=1, rx_valid=1, tx_empty=1
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_OVERRUN_SET", st[4], 1'b1);
            check_bit("S3_RX_VALID_HI", st[0], 1'b1);
            check_bit("S3_TX_EMPTY_HI", st[1], 1'b1);

            // Second STATUS read confirms rx_overrun cleared on read
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_OVERRUN_CLR_ON_RD", st[4], 1'b0);

            // Drain all 8 stored RX bytes (oldest 8 retained: 0xB0..0xB7)
            for (i = 0; i < 8; i = i + 1) begin
                axil_read(ADDR_RX, rd, RESP_OKAY);
                check_eq32($sformatf("S3_RX_DRAIN_%0d", i),
                           rd, 32'h0000_00B0 + i);
            end

            // RX FIFO is now empty -> rx_valid must be 0, next read SLVERR
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_RX_VALID_LO", st[0], 1'b0);
            axil_read(ADDR_RX, rd, RESP_SLVERR);

            // Verify rx_valid persistence across back-to-back TX:
            // Send 1 byte -> rx_valid=1 -> start 2nd TX WITHOUT reading RX ->
            // rx_valid must remain 1 throughout!
            axil_write(ADDR_DIV, 32'd2, 4'hF, 0, RESP_OKAY);
            u_bfm_fast.clear();
            u_bfm_fast.set_mode(1'b0, 1'b0);
            u_bfm_fast.push_miso(8'hD1);
            u_bfm_fast.push_miso(8'hD2);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b0, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);
            axil_write(ADDR_TX, 32'h0000_0031, 4'hF, 0, RESP_OKAY);
            wait_spi_idle(300);
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_RXVAL_BEFORE_TX2", st[0], 1'b1);

            // Launch 2nd TX without popping 1st RX
            axil_write(ADDR_TX, 32'h0000_0032, 4'hF, 0, RESP_OKAY);
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_RXVAL_DURING_TX2", st[0], 1'b1);
            wait_spi_idle(300);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b1, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);

            // Pop first -> still 1 byte left -> rx_valid remains 1
            axil_read(ADDR_RX, rd, RESP_OKAY);
            check_eq32("S3_PERSIST_B0", rd, 32'h0000_00D1);
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_RXVAL_AFTER_POP1", st[0], 1'b1);

            // Pop second -> RX empty -> rx_valid clears to 0
            axil_read(ADDR_RX, rd, RESP_OKAY);
            check_eq32("S3_PERSIST_B1", rd, 32'h0000_00D2);
            axil_read(ADDR_STATUS, st, RESP_OKAY);
            check_bit("S3_RXVAL_AFTER_POP2", st[0], 1'b0);
        end
    endtask

    // ========================================================================
    // SUITE S4: AXI4-Lite Decoupled AW/W, WSTRB, Errors, IRQ (R16) & Reset
    // ========================================================================
    task automatic run_suite_s4();
        logic [31:0] rd;
        begin
            $display("\n--- Running Suite S4: AXI4-Lite, WSTRB & IRQ (R16) ---");
            apply_reset();

            // Decoupled AW before W (+2 cycles) and W before AW (-2 cycles)
            axil_write(ADDR_DIV, 32'h0000_1234, 4'hF,  2, RESP_OKAY);
            axil_read(ADDR_DIV, rd, RESP_OKAY);
            check_eq32("S4_DECOUPLED_AW_FIRST", rd, 32'h0000_1234);

            axil_write(ADDR_DIV, 32'h0000_5678, 4'hF, -2, RESP_OKAY);
            axil_read(ADDR_DIV, rd, RESP_OKAY);
            check_eq32("S4_DECOUPLED_W_FIRST", rd, 32'h0000_5678);

            // WSTRB byte-merge: modify high byte only (strb = 4'b0010)
            axil_write(ADDR_DIV, 32'h0000_ABFF, 4'b0010, 0, RESP_OKAY);
            axil_read(ADDR_DIV, rd, RESP_OKAY);
            check_eq32("S4_WSTRB_BYTE1", rd, 32'h0000_AB78);

            // WSTRB zero on lane 0 for SPI_TX_DATA -> ignored (no TX, OKAY)
            axil_write(ADDR_TX, 32'h0000_00AA, 4'b1110, 0, RESP_OKAY);
            axil_read(ADDR_STATUS, rd, RESP_OKAY);
            check_bit("S4_TX_STRB0_IGNORED", rd[1], 1'b1); // tx_empty stays 1

            // Unaligned write & read -> SLVERR
            axil_write(6'h01, 32'h0000_0005, 4'hF, 0, RESP_SLVERR);
            axil_read(6'h02, rd, RESP_SLVERR);
            check_eq32("S4_UNALIGNED_RD_ZERO", rd, 32'h0000_0000);

            // Undefined address write & read -> SLVERR
            axil_write(6'h14, 32'h1234_5678, 4'hF, 0, RESP_SLVERR);
            axil_read(6'h3C, rd, RESP_SLVERR);
            check_eq32("S4_UNDEF_RD_ZERO", rd, 32'h0000_0000);

            // Write to RO registers (STATUS, RX) & read from WO (TX) -> SLVERR
            axil_write(ADDR_STATUS, 32'hFFFF_FFFF, 4'hF, 0, RESP_SLVERR);
            axil_write(ADDR_RX,     32'h0000_00AA, 4'hF, 0, RESP_SLVERR);
            axil_read(ADDR_TX, rd, RESP_SLVERR);

            // Rule R16 Interrupt check:
            // With tx_empty == 1, rx_empty == 1, rx_overrun == 0, enabling
            // spi_irq_en (SPI_CTRL[7] = 1) MUST keep o_spi_irq == 0!
            axil_write(ADDR_DIV, 32'd2, 4'hF, 0, RESP_OKAY);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b1, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b1),
                       4'hF, 0, RESP_OKAY);
            #1;
            check_bit("S4_IRQ_NO_TXEMPTY", spi_irq, 1'b0);

            // Complete 1 byte -> rx_valid == 1 & spi_irq_en == 1 -> irq == 1
            u_bfm_fast.clear();
            u_bfm_fast.set_mode(1'b0, 1'b0);
            u_bfm_fast.push_miso(8'h77);
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b0, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b1),
                       4'hF, 0, RESP_OKAY);
            axil_write(ADDR_TX, 32'h0000_0022, 4'hF, 0, RESP_OKAY);
            wait_spi_idle(300);
            #1;
            check_bit("S4_IRQ_ASSERT_RXVAL", spi_irq, 1'b1);

            // Mask IRQ off (SPI_CTRL[7] = 0) -> irq drops immediately
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b1, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b0),
                       4'hF, 0, RESP_OKAY);
            #1;
            check_bit("S4_IRQ_MASKED_OFF", spi_irq, 1'b0);

            // Re-enable IRQ -> still high until RX FIFO is drained
            axil_write(ADDR_CTRL,
                       pack_ctrl(1'b1, 1'b0, 1'b1, 1'b0, 1'b0, 2'd0, 1'b1),
                       4'hF, 0, RESP_OKAY);
            #1;
            check_bit("S4_IRQ_REASSERT", spi_irq, 1'b1);

            // Drain RX FIFO -> irq deasserts cleanly
            axil_read(ADDR_RX, rd, RESP_OKAY);
            check_eq32("S4_IRQ_RX_DATA", rd, 32'h0000_0077);
            #1;
            check_bit("S4_IRQ_CLEARED", spi_irq, 1'b0);

            // Mid-transfer synchronous reset recovery check (boosts coverage)
            axil_write(ADDR_DIV, 32'hFFFF_FFFF, 4'hF, 0, RESP_OKAY);
            axil_write(ADDR_TX, 32'h0000_00A5, 4'hF, 0, RESP_OKAY);
            repeat (32775) @(posedge clk);
            apply_reset();
            axil_read(ADDR_STATUS, rd, RESP_OKAY);
            check_bit("S4_MID_RST_IDLE", rd[6], 1'b0);
        end
    endtask

    // ------------------------------------------------------------------------
    // Main Test Sequencer
    // ------------------------------------------------------------------------
    initial begin
        err_cnt     = 0;
        pass_checks = 0;

        apply_reset();
        run_suite_s1();
        run_suite_s2();
        run_suite_s3();
        run_suite_s4();

        if (u_bfm_fast.error_count != 0) begin
            $display("FAIL: u_bfm_fast reported %0d protocol errors",
                     u_bfm_fast.error_count);
            err_cnt = err_cnt + u_bfm_fast.error_count;
        end
        if (u_bfm_slow.error_count != 0) begin
            $display("FAIL: u_bfm_slow reported %0d protocol errors",
                     u_bfm_slow.error_count);
            err_cnt = err_cnt + u_bfm_slow.error_count;
        end

        $display("\n=======================================================");
        if (err_cnt == 0) begin
            $display("PASS: tb_spi_master S1-S4 (%0d checks passed, 0 errors)",
                     pass_checks);
        end else begin
            $display("FAIL: tb_spi_master S1-S4 (%0d errors, %0d checks passed)",
                     err_cnt, pass_checks);
        end
        $display("=======================================================\n");
        $finish;
    end

endmodule
