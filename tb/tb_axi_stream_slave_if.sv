`timescale 1ns / 1ps

module tb_axi_stream_slave_if;
    localparam integer N4 = 4, N8 = 8, DATA_W = 8, ACC_W = 32;

    reg clk = 1'b0;
    always #10 clk = ~clk;

    reg                  rst_n, soft_rst, bias_en;
    reg  [N4*DATA_W-1:0] s_act_tdata, s_w_tdata;
    reg                  s_act_tvalid, s_act_tlast, s_w_tvalid, s_w_tlast, s_w_tuser;
    wire                 s_act_tready, s_w_tready;
    reg                  fsm_act_pop, fsm_w_pop, load_bias_en;
    wire [N4*DATA_W-1:0] act_vec, w_vec;
    wire                 act_valid, act_last, w_valid, w_last, bias_done;
    wire [N4*ACC_W-1:0]  bias_vec;

    reg  [N8*DATA_W-1:0] s8_act_tdata, s8_w_tdata;
    reg                  s8_act_tvalid, s8_act_tlast, s8_w_tvalid, s8_w_tlast, s8_w_tuser;
    wire                 s8_act_tready, s8_w_tready;
    reg                  fsm8_act_pop, fsm8_w_pop, load8_bias_en;
    wire [N8*DATA_W-1:0] act8_vec, w8_vec;
    wire                 act8_valid, act8_last, w8_valid, w8_last, bias8_done;
    wire [N8*ACC_W-1:0]  bias8_vec;

    integer err_cnt = 0;
    integer i;
    integer seed = 32'h1357_2468;
    integer act_sent, act_rcvd, w_sent, w_rcvd;
    reg [31:0] act_exp_q [0:99], w_exp_q [0:99];
    reg        act_last_q [0:99], w_last_q [0:99];

    axi_stream_slave_if #(.N(N4), .DATA_W(DATA_W), .ACC_W(ACC_W)) u_dut_n4 (
        .i_clk(clk), .i_rst_n(rst_n), .i_soft_rst(soft_rst), .i_bias_en(bias_en),
        .i_s_axis_act_tdata(s_act_tdata), .i_s_axis_act_tvalid(s_act_tvalid),
        .i_s_axis_act_tlast(s_act_tlast), .o_s_axis_act_tready(s_act_tready),
        .i_s_axis_w_tdata(s_w_tdata), .i_s_axis_w_tvalid(s_w_tvalid),
        .i_s_axis_w_tlast(s_w_tlast), .i_s_axis_w_tuser(s_w_tuser),
        .o_s_axis_w_tready(s_w_tready), .i_fsm_act_pop(fsm_act_pop),
        .i_fsm_w_pop(fsm_w_pop), .i_load_bias_en(load_bias_en),
        .o_act_vec(act_vec), .o_act_valid(act_valid), .o_act_last(act_last),
        .o_w_vec(w_vec), .o_w_valid(w_valid), .o_w_last(w_last),
        .o_bias_vec(bias_vec), .o_bias_done(bias_done)
    );

    axi_stream_slave_if #(.N(N8), .DATA_W(DATA_W), .ACC_W(ACC_W)) u_dut_n8 (
        .i_clk(clk), .i_rst_n(rst_n), .i_soft_rst(soft_rst), .i_bias_en(bias_en),
        .i_s_axis_act_tdata(s8_act_tdata), .i_s_axis_act_tvalid(s8_act_tvalid),
        .i_s_axis_act_tlast(s8_act_tlast), .o_s_axis_act_tready(s8_act_tready),
        .i_s_axis_w_tdata(s8_w_tdata), .i_s_axis_w_tvalid(s8_w_tvalid),
        .i_s_axis_w_tlast(s8_w_tlast), .i_s_axis_w_tuser(s8_w_tuser),
        .o_s_axis_w_tready(s8_w_tready), .i_fsm_act_pop(fsm8_act_pop),
        .i_fsm_w_pop(fsm8_w_pop), .i_load_bias_en(load8_bias_en),
        .o_act_vec(act8_vec), .o_act_valid(act8_valid), .o_act_last(act8_last),
        .o_w_vec(w8_vec), .o_w_valid(w8_valid), .o_w_last(w8_last),
        .o_bias_vec(bias8_vec), .o_bias_done(bias8_done)
    );

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    initial begin
        rst_n = 0; soft_rst = 0; bias_en = 0;
        s_act_tdata = 0; s_act_tvalid = 0; s_act_tlast = 0;
        s_w_tdata = 0; s_w_tvalid = 0; s_w_tlast = 0; s_w_tuser = 0;
        fsm_act_pop = 0; fsm_w_pop = 0; load_bias_en = 0;
        s8_act_tdata = 0; s8_act_tvalid = 0; s8_act_tlast = 0;
        s8_w_tdata = 0; s8_w_tvalid = 0; s8_w_tlast = 0; s8_w_tuser = 0;
        fsm8_act_pop = 0; fsm8_w_pop = 0; load8_bias_en = 0;
        repeat (3) @(posedge clk);
        #1; rst_n = 1; #1;

        chk(s_act_tready === 1 && s_w_tready === 1 && act_valid === 0 && w_valid === 0, "Reset defaults");

        // 4-beat bias collector + immediate W0[0] availability (zero bubble)
        @(negedge clk);
        bias_en = 1; load_bias_en = 1; s_w_tvalid = 1; s_w_tuser = 1; s_w_tdata = 32'hDEAD_0000;
        @(posedge clk); #1;
        for (i = 1; i < 4; i = i + 1) begin
            @(negedge clk); fsm_w_pop = 1; s_w_tdata = 32'hDEAD_0000 + i;
            @(posedge clk); #1;
        end
        chk(bias_done === 1, "bias_done asserted on 4th beat");
        @(negedge clk); s_w_tuser = 0; s_w_tdata = 32'hCAFE_0000;
        @(posedge clk); #1;
        chk(bias_vec === {32'hDEAD_0003, 32'hDEAD_0002, 32'hDEAD_0001, 32'hDEAD_0000}, "bias_vec packed");
        chk(w_valid === 1 && w_vec === 32'hCAFE_0000, "W0[0] available immediately after bias");
        @(negedge clk); load_bias_en = 0; s_w_tvalid = 0;
        @(posedge clk); #1;
        @(negedge clk); fsm_w_pop = 0;

        // N=8 256-bit bias collector check
        @(negedge clk);
        load8_bias_en = 1; s8_w_tvalid = 1; s8_w_tuser = 1; s8_w_tdata = 64'h0000_0001_0000_0000;
        @(posedge clk); #1;
        @(negedge clk); fsm8_w_pop = 1; s8_w_tdata = 64'h0000_0003_0000_0002; @(posedge clk); #1;
        @(negedge clk); s8_w_tdata = 64'h0000_0005_0000_0004; @(posedge clk); #1;
        @(negedge clk); s8_w_tdata = 64'h0000_0007_0000_0006; @(posedge clk); #1;
        chk(bias8_done === 1, "N=8 bias8_done");
        @(negedge clk); s8_w_tvalid = 0; @(posedge clk); #1;
        chk(bias8_vec === {32'd7, 32'd6, 32'd5, 32'd4, 32'd3, 32'd2, 32'd1, 32'd0}, "N=8 256b bias");
        @(negedge clk); load8_bias_en = 0; fsm8_w_pop = 0;

        // 100-beat randomized backpressure stress
        for (i = 0; i < 100; i = i + 1) begin
            act_exp_q[i] = $random(seed); act_last_q[i] = ((i % 16) == 15);
            w_exp_q[i]   = $random(seed); w_last_q[i]   = (i == 99);
        end
        act_sent = 0; act_rcvd = 0; w_sent = 0; w_rcvd = 0;
        while ((act_rcvd < 100) || (w_rcvd < 100)) begin
            @(negedge clk);
            if (!s_act_tvalid || s_act_tready) begin
                if (act_sent < 100 && (({$random(seed)} % 3) != 0)) begin
                    s_act_tvalid = 1; s_act_tdata = act_exp_q[act_sent]; s_act_tlast = act_last_q[act_sent];
                end else begin s_act_tvalid = 0; s_act_tlast = 0; end
            end
            if (!s_w_tvalid || s_w_tready) begin
                if (w_sent < 100 && (({$random(seed)} % 3) != 0)) begin
                    s_w_tvalid = 1; s_w_tdata = w_exp_q[w_sent]; s_w_tlast = w_last_q[w_sent]; s_w_tuser = 0;
                end else begin s_w_tvalid = 0; s_w_tlast = 0; s_w_tuser = 0; end
            end
            fsm_act_pop = ({$random(seed)} % 2);
            fsm_w_pop   = ({$random(seed)} % 2);
            @(posedge clk);
            if (s_act_tvalid && s_act_tready) act_sent = act_sent + 1;
            if (s_w_tvalid && s_w_tready)     w_sent   = w_sent   + 1;
            if (fsm_act_pop && act_valid) begin
                chk(act_vec === act_exp_q[act_rcvd] && act_last === act_last_q[act_rcvd], "Rand act mismatch");
                act_rcvd = act_rcvd + 1;
            end
            if (fsm_w_pop && w_valid) begin
                chk(w_vec === w_exp_q[w_rcvd] && w_last === w_last_q[w_rcvd], "Rand w mismatch");
                w_rcvd = w_rcvd + 1;
            end
        end

        if (err_cnt == 0) $display("PASS: tb_axi_stream_slave_if (N=4 & N=8, 0 errors)");
        else begin $display("FAIL: tb_axi_stream_slave_if (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
