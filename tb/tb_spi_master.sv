`timescale 1ns / 1ps

module tb_spi_master;
    localparam integer AW = 6, DW = 32;

    reg           clk = 1'b0;
    reg           rst_n;
    reg  [AW-1:0] awaddr, araddr;
    reg           awvalid, wvalid, bready, arvalid, rready;
    reg  [DW-1:0] wdata;
    reg  [3:0]    wstrb;
    wire          awready, wready, bvalid, arready, rvalid;
    wire [1:0]    bresp, rresp;
    wire [DW-1:0] rdata;

    wire          spi_sclk, spi_mosi, spi_cs_n, aux_dc, aux_rst_n, spi_irq;
    wire          spi_miso;

    reg           bfm_cpol, bfm_cpha;
    reg  [7:0]    bfm_tx_byte;
    wire [7:0]    bfm_rx_byte;
    wire          bfm_valid;

    integer err_cnt = 0;
    integer mode, k;
    reg [31:0] rd_val;
    reg [1:0]  rsp;

    always #10 clk = ~clk;

    axi_lite_spi_master #(.AXIL_AW(AW), .AXIL_DW(DW), .DIV_W(16), .SPI_W(8), .SPI_FIFO_D(8)) dut (
        .i_clk(clk), .i_rst_n(rst_n),
        .i_s_axil_awvalid(awvalid), .o_s_axil_awready(awready),
        .i_s_axil_wvalid(wvalid),   .o_s_axil_wready(wready),
        .o_s_axil_bvalid(bvalid),   .i_s_axil_bready(bready),
        .i_s_axil_arvalid(arvalid), .o_s_axil_arready(arready),
        .o_s_axil_rvalid(rvalid),   .i_s_axil_rready(rready),
        .i_s_axil_awaddr(awaddr),   .i_s_axil_wdata(wdata),
        .i_s_axil_wstrb(wstrb),     .i_s_axil_araddr(araddr),
        .i_spi_miso(spi_miso),
        .o_s_axil_rdata(rdata),     .o_spi_sclk(spi_sclk), .o_spi_mosi(spi_mosi),
        .o_s_axil_bresp(bresp),     .o_s_axil_rresp(rresp),
        .o_spi_cs_n(spi_cs_n),      .o_aux_dc(aux_dc), .o_aux_rst_n(aux_rst_n),
        .o_spi_irq(spi_irq)
    );

    spi_slave_bfm u_slave (
        .i_cpol(bfm_cpol), .i_cpha(bfm_cpha), .i_cs_n(spi_cs_n),
        .i_sclk(spi_sclk), .i_mosi(spi_mosi), .o_miso(spi_miso),
        .i_tx_byte(bfm_tx_byte), .o_rx_byte(bfm_rx_byte), .o_byte_valid(bfm_valid)
    );

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    task automatic axil_wr(input [5:0] a, input [31:0] d, output [1:0] r);
        begin
            @(negedge clk);
            awaddr = a; awvalid = 1; wdata = d; wstrb = 4'hF; wvalid = 1; bready = 1;
            @(posedge clk);
            while (!(awready && wready)) @(posedge clk);
            @(negedge clk); awvalid = 0; wvalid = 0;
            while (!bvalid) @(posedge clk);
            #1; r = bresp;
        end
    endtask

    task automatic axil_rd(input [5:0] a, output [31:0] d, output [1:0] r);
        begin
            @(negedge clk);
            araddr = a; arvalid = 1; rready = 1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            @(negedge clk); arvalid = 0;
            while (!rvalid) @(posedge clk);
            #1; d = rdata; r = rresp;
        end
    endtask

    task automatic wait_spi_idle();
        begin
            rd_val = 32'h40;
            while (rd_val[6]) axil_rd(6'h04, rd_val, rsp);
        end
    endtask

    initial begin
        rst_n = 0; awvalid = 0; wvalid = 0; bready = 1; arvalid = 0; rready = 1;
        awaddr = 0; araddr = 0; wdata = 0; wstrb = 4'hF;
        bfm_cpol = 0; bfm_cpha = 0; bfm_tx_byte = 8'h00;
        repeat (4) @(posedge clk);
        @(negedge clk); rst_n = 1;

        // S1: Reset defaults & clk_div=0 SLVERR + empty RX read SLVERR
        axil_rd(6'h08, rd_val, rsp);
        chk(rsp === 2'b00 && rd_val === 32'd124, "Reset SPI_CLK_DIV == 124");
        chk(spi_cs_n === 1'b1 && aux_dc === 1'b0 && aux_rst_n === 1'b1, "Reset pin defaults");
        axil_wr(6'h08, 32'd0, rsp);
        chk(rsp === 2'b10, "clk_div=0 returns SLVERR");
        axil_rd(6'h10, rd_val, rsp);
        chk(rsp === 2'b10 && rd_val === 32'd0, "Read empty RX FIFO returns 0 + SLVERR");

        // Set fast divider clk_div = 2 (8.33 MHz)
        axil_wr(6'h08, 32'd2, rsp);
        chk(rsp === 2'b00, "Set clk_div=2 OKAY");

        // S2: Full-duplex verification across ALL 4 SPI Modes (0, 1, 2, 3) with sample_delay=0 & 1
        for (mode = 0; mode < 4; mode = mode + 1) begin
            bfm_cpol    = mode[1];
            bfm_cpha    = mode[0];
            bfm_tx_byte = 8'hA5 ^ mode[7:0];
            // CS=0, aux_dc=mode[0], aux_rst_n=1, cpol=mode[1], cpha=mode[0], delay=mode[0], irq_en=1
            axil_wr(6'h00, {24'd0, 1'b1, 1'b0, mode[0], mode[0], mode[1], 1'b1, mode[0], 1'b0}, rsp);
            chk(rsp === 2'b00 && spi_cs_n === 1'b0 && aux_dc === mode[0], "SPI_CTRL mode config");
            axil_wr(6'h0C, {24'd0, (8'h3C + mode[7:0])}, rsp);
            chk(rsp === 2'b00, "SPI_TX_DATA push OKAY");
            wait_spi_idle();
            chk(spi_irq === 1'b1, "spi_irq asserted when rx_valid && spi_irq_en");
            chk(bfm_rx_byte === (8'h3C + mode[7:0]), $sformatf("Mode %0d MOSI match", mode));
            axil_rd(6'h10, rd_val, rsp);
            chk(rsp === 2'b00 && rd_val[7:0] === (8'hA5 ^ mode[7:0]),
                $sformatf("Mode %0d MISO match (got 0x%02h exp 0x%02h)", mode, rd_val[7:0], (8'hA5 ^ mode[7:0])));
            chk(spi_irq === 1'b0, "spi_irq deasserted after RX FIFO drained");
            // Deassert CS
            axil_wr(6'h00, {24'd0, 1'b0, 2'b00, mode[0], mode[1], 1'b1, 1'b0, 1'b1}, rsp);
        end

        // S3 & S4: Depth-8 TX/RX burst, rx_valid persistence, tx_full SLVERR, and sticky rx_overrun
        bfm_cpol = 0; bfm_cpha = 0; bfm_tx_byte = 8'h5A;
        axil_wr(6'h08, 32'd4, rsp); // 5 MHz competition rate
        axil_wr(6'h00, 32'h0000_0004, rsp); // cs_n=0, mode 0, aux_rst_n=1
        // Push 8 bytes to fill RX FIFO completely, wait idle, then push 9th byte
        // without polling SPI_STATUS so rx_overrun stays latched for inspection.
        for (k = 0; k < 8; k = k + 1) begin
            axil_wr(6'h0C, 32'h10 + k, rsp);
            chk(rsp === 2'b00, "Burst TX push OKAY");
            wait_spi_idle();
        end
        axil_wr(6'h0C, 32'h18, rsp);
        chk(rsp === 2'b00, "9th TX push OKAY");
        repeat (120) @(posedge clk); // > 80 cycles at clk_div=4 without reading SPI_STATUS
        axil_rd(6'h04, rd_val, rsp);
        chk(rd_val[0] === 1'b1 && rd_val[4] === 1'b1, "rx_valid persists and rx_overrun latched");
        // Second STATUS read confirms rx_overrun was cleared on read!
        axil_rd(6'h04, rd_val, rsp);
        chk(rd_val[4] === 1'b0 && rd_val[0] === 1'b1, "rx_overrun cleared on read while rx_valid stays 1");
        // Drain all 8 bytes from RX FIFO
        for (k = 0; k < 8; k = k + 1) begin
            axil_rd(6'h10, rd_val, rsp);
            chk(rsp === 2'b00 && rd_val[7:0] === 8'h5A, "RX FIFO burst pop");
        end
        // Verify tx_full SLVERR using slow clk_div=100 and 10 rapid writes
        axil_wr(6'h08, 32'd100, rsp);
        for (k = 0; k < 9; k = k + 1) axil_wr(6'h0C, 32'hAA, rsp); // 1 in core + 8 in TX FIFO
        axil_wr(6'h0C, 32'hBB, rsp);
        chk(rsp === 2'b10, "Write while tx_full returns SLVERR");

        if (err_cnt == 0) $display("PASS: tb_spi_master (S1-S4 all modes & FIFOs, 0 errors)");
        else begin $display("FAIL: tb_spi_master (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
