`timescale 1ns / 1ps

module tb_mac_pe;
    localparam integer DATA_W = 8;
    localparam integer ACC_W  = 32;

    reg               clk = 1'b0;
    reg               rst_n;
    reg               datapath_en;
    reg               swap_w;
    reg               load_w;
    reg  [DATA_W-1:0] act;
    reg  [DATA_W-1:0] w_col;
    reg  [ACC_W-1:0]  psum;

    wire              o_swap_0, o_load_0, o_swap_1, o_load_1;
    wire [DATA_W-1:0] o_act_0, o_act_1;
    wire [ACC_W-1:0]  o_psum_0, o_psum_1;

    integer err_cnt = 0;

    always #10 clk = ~clk;

    mac_pe #(.DATA_W(DATA_W), .ACC_W(ACC_W), .USE_OP_ISOL(0)) u_pe0 (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_swap_w(swap_w), .i_load_w(load_w), .o_swap_w(o_swap_0), .o_load_w(o_load_0),
        .i_act(act), .i_w_col(w_col), .i_psum(psum), .o_act(o_act_0), .o_psum(o_psum_0)
    );

    mac_pe #(.DATA_W(DATA_W), .ACC_W(ACC_W), .USE_OP_ISOL(1)) u_pe1 (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_swap_w(swap_w), .i_load_w(load_w), .o_swap_w(o_swap_1), .o_load_w(o_load_1),
        .i_act(act), .i_w_col(w_col), .i_psum(psum), .o_act(o_act_1), .o_psum(o_psum_1)
    );

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    initial begin
        rst_n = 1'b0; datapath_en = 1'b0; swap_w = 1'b0; load_w = 1'b0;
        act = 8'd0; w_col = 8'd0; psum = 32'd0;
        repeat (3) @(posedge clk);
        #1;
        chk(o_psum_0 === 32'd0 && o_psum_1 === 32'd0, "Reset psum == 0");

        // Load shadow weight = -7
        @(negedge clk); rst_n = 1'b1; datapath_en = 1'b1; load_w = 1'b1; w_col = -8'sd7;
        @(posedge clk); #1;
        chk(o_load_0 === 1'b1 && o_load_1 === 1'b1, "load_w forwarded east");

        // Zero-bubble swap_w promotes -7 -> active while simultaneously loading +5 into shadow
        @(negedge clk);
        swap_w = 1'b1; load_w = 1'b1; w_col = 8'sd5; act = 8'sd6; psum = 32'sd100;
        @(posedge clk); #1;
        chk($signed(o_psum_0) === 32'sd58 && $signed(o_psum_1) === 32'sd58,
            "Zero-bubble swap MAC: 100 + 6*(-7) = 58");
        chk(o_act_0 === 8'sd6 && o_swap_0 === 1'b1, "act and swap_w forwarded");

        // Next cycle uses active = -7 with zero activation (tests USE_OP_ISOL=1)
        @(negedge clk);
        swap_w = 1'b0; load_w = 1'b0; act = 8'sd0; psum = -32'sd20;
        @(posedge clk); #1;
        chk($signed(o_psum_0) === -32'sd20 && $signed(o_psum_1) === -32'sd20, "Zero act skip");

        // Stall datapath_en = 0 -> hold state
        @(negedge clk);
        datapath_en = 1'b0; act = 8'sd127; psum = 32'sd999; swap_w = 1'b1;
        repeat (2) @(posedge clk); #1;
        chk($signed(o_psum_0) === -32'sd20 && $signed(o_psum_1) === -32'sd20, "Lossless stall hold");

        // Promote +5 from shadow (loaded during race-free swap+load cycle!)
        @(negedge clk);
        datapath_en = 1'b1; swap_w = 1'b1; load_w = 1'b0; act = -8'sd128; psum = 32'sd0;
        @(posedge clk); #1;
        chk($signed(o_psum_0) === -32'sd640 && $signed(o_psum_1) === -32'sd640,
            "Race-free shadow +5 promoted: -128 * 5 = -640");

        if (err_cnt == 0) $display("PASS: tb_mac_pe (0 errors)");
        else begin $display("FAIL: tb_mac_pe (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
