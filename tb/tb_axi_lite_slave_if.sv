`timescale 1ns / 1ps

module tb_axi_lite_slave_if;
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

    wire          reg_wr_en, reg_rd_en;
    wire [AW-1:0] reg_wr_addr, reg_rd_addr;
    wire [DW-1:0] reg_wr_data;
    wire [3:0]    reg_wr_strb;
    reg  [DW-1:0] reg_rd_data;
    reg           reg_wr_err, reg_rd_err;

    reg  [31:0]   mock_reg;
    integer       err_cnt = 0;

    always #10 clk = ~clk;

    axi_lite_slave_if #(.AXIL_AW(AW), .AXIL_DW(DW)) dut (
        .i_clk(clk), .i_rst_n(rst_n),
        .i_s_axil_awvalid(awvalid), .o_s_axil_awready(awready),
        .i_s_axil_wvalid(wvalid),   .o_s_axil_wready(wready),
        .o_s_axil_bvalid(bvalid),   .i_s_axil_bready(bready),
        .i_s_axil_arvalid(arvalid), .o_s_axil_arready(arready),
        .o_s_axil_rvalid(rvalid),   .i_s_axil_rready(rready),
        .o_reg_wr_en(reg_wr_en),    .i_reg_wr_err(reg_wr_err),
        .o_reg_rd_en(reg_rd_en),    .i_reg_rd_err(reg_rd_err),
        .i_s_axil_awaddr(awaddr),   .i_s_axil_wdata(wdata),
        .i_s_axil_wstrb(wstrb),     .i_s_axil_araddr(araddr),
        .i_reg_rd_data(reg_rd_data),.o_s_axil_rdata(rdata),
        .o_reg_wr_addr(reg_wr_addr),.o_reg_wr_data(reg_wr_data),
        .o_reg_wr_strb(reg_wr_strb),.o_reg_rd_addr(reg_rd_addr),
        .o_s_axil_bresp(bresp),     .o_s_axil_rresp(rresp)
    );

    // Simple mock register at 0x08
    always @(*) begin
        reg_wr_err  = (reg_wr_addr != 6'h08);
        reg_rd_err  = (reg_rd_addr != 6'h08);
        reg_rd_data = (reg_rd_addr == 6'h08) ? mock_reg : 32'd0;
    end
    always @(posedge clk) begin
        if (!rst_n) mock_reg <= 32'd0;
        else if (reg_wr_en && !reg_wr_err) begin
            if (reg_wr_strb[0]) mock_reg[7:0]   <= reg_wr_data[7:0];
            if (reg_wr_strb[1]) mock_reg[15:8]  <= reg_wr_data[15:8];
            if (reg_wr_strb[2]) mock_reg[23:16] <= reg_wr_data[23:16];
            if (reg_wr_strb[3]) mock_reg[31:24] <= reg_wr_data[31:24];
        end
    end

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    initial begin
        rst_n = 0; awvalid = 0; wvalid = 0; bready = 1; arvalid = 0; rready = 1;
        awaddr = 0; araddr = 0; wdata = 0; wstrb = 4'hF;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1;

        // 1. Decoupled AW-before-W write to 0x08
        @(negedge clk); awaddr = 6'h08; awvalid = 1;
        @(posedge clk);
        @(negedge clk); awvalid = 0; wdata = 32'h1234_5678; wstrb = 4'hF; wvalid = 1;
        @(posedge clk);
        @(negedge clk); wvalid = 0;
        while (!bvalid) @(posedge clk);
        #1; chk(bresp === 2'b00 && mock_reg === 32'h1234_5678, "AW-before-W write OKAY");

        // 2. Decoupled W-before-AW byte-masked write
        @(negedge clk); wdata = 32'hAABB_CCDD; wstrb = 4'b0101; wvalid = 1;
        @(posedge clk);
        @(negedge clk); wvalid = 0; awaddr = 6'h08; awvalid = 1;
        @(posedge clk);
        @(negedge clk); awvalid = 0;
        while (!bvalid) @(posedge clk);
        #1; chk(bresp === 2'b00 && mock_reg === 32'h12BB_56DD, "W-before-AW WSTRB write OKAY");

        // 3. Unaligned write -> SLVERR & suppressed reg_wr_en
        @(negedge clk); awaddr = 6'h09; awvalid = 1; wdata = 32'hFFFF_FFFF; wstrb = 4'hF; wvalid = 1;
        @(posedge clk);
        @(negedge clk); awvalid = 0; wvalid = 0;
        while (!bvalid) @(posedge clk);
        #1; chk(bresp === 2'b10 && mock_reg === 32'h12BB_56DD, "Unaligned write SLVERR");

        // 4. Valid read back
        @(negedge clk); araddr = 6'h08; arvalid = 1;
        @(posedge clk);
        @(negedge clk); arvalid = 0;
        while (!rvalid) @(posedge clk);
        #1; chk(rresp === 2'b00 && rdata === 32'h12BB_56DD, "Valid read OKAY");

        // 5. Unaligned read -> SLVERR & 0 data & suppressed reg_rd_en
        @(negedge clk); araddr = 6'h0A; arvalid = 1;
        @(posedge clk); #1;
        chk(reg_rd_en === 1'b0, "Unaligned read suppresses reg_rd_en");
        @(negedge clk); arvalid = 0;
        while (!rvalid) @(posedge clk);
        #1; chk(rresp === 2'b10 && rdata === 32'd0, "Unaligned read SLVERR");

        if (err_cnt == 0) $display("PASS: tb_axi_lite_slave_if (0 errors)");
        else begin $display("FAIL: tb_axi_lite_slave_if (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
