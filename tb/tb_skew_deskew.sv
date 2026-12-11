`timescale 1ns / 1ps

module tb_skew_deskew;
    localparam integer N      = 4;
    localparam integer LANE_W = 8;
    localparam integer ACC_W  = 32;

    reg                clk = 1'b0;
    reg                rst_n;
    reg                datapath_en;
    reg  [N*LANE_W-1:0] skew_din;
    wire [N*LANE_W-1:0] skew_dout;
    reg  [N*ACC_W-1:0]  deskew_din;
    wire [N*ACC_W-1:0]  deskew_dout;
    integer err_cnt = 0;
    integer cyc;

    always #10 clk = ~clk;

    skew_unit #(.N(N), .LANE_W(LANE_W)) u_skew (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_din_vec(skew_din), .o_dout_vec(skew_dout)
    );

    deskew_unit #(.N(N), .ACC_W(ACC_W)) u_deskew (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_din_vec(deskew_din), .o_dout_vec(deskew_dout)
    );

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    initial begin
        chk(u_deskew.LATENCY == (2 * N - 1), "deskew LATENCY == 2*N - 1");
        rst_n = 1'b0; datapath_en = 1'b0; skew_din = '0; deskew_din = '0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1; datapath_en = 1'b1;

        // Drive impulse on cycle 0: lanes [0..3] = 0x10, 0x20, 0x30, 0x40
        skew_din = {8'h40, 8'h30, 8'h20, 8'h10};
        #1;
        chk(skew_dout[7:0] === 8'h10, "skew lane 0 has 0-cycle delay");
        @(posedge clk); #1;
        chk(skew_dout[15:8] === 8'h20, "skew lane 1 has 1-cycle delay");
        @(negedge clk); skew_din = '0;
        // Test stall hold
        datapath_en = 1'b0;
        repeat (2) @(posedge clk); #1;
        chk(skew_dout[15:8] === 8'h20, "skew holds during datapath_en=0");
        @(negedge clk); datapath_en = 1'b1;
        @(posedge clk); #1;
        chk(skew_dout[23:16] === 8'h30, "skew lane 2 has 2-cycle delay");
        @(posedge clk); #1;
        chk(skew_dout[31:24] === 8'h40, "skew lane 3 has 3-cycle delay");

        // Feed staggered columns into deskew: col c gets 0xA0+c at cycle c
        for (cyc = 0; cyc < 4; cyc = cyc + 1) begin
            @(negedge clk);
            deskew_din = '0;
            deskew_din[cyc*32 +: 32] = 32'h0000_00A0 + cyc;
            if (cyc == 3) begin
                #1;
                chk(deskew_dout === {32'hA3, 32'hA2, 32'hA1, 32'hA0},
                    "deskew realigns all 4 staggered columns on exact same cycle");
            end
            @(posedge clk);
        end

        if (err_cnt == 0) $display("PASS: tb_skew_deskew (0 errors)");
        else begin $display("FAIL: tb_skew_deskew (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
