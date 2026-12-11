`timescale 1ns / 1ps

module tb_control_fsm;
    localparam integer N = 4, TK_W = 8, TM_W = 8, TP_W = 8, MAX_TILE_ROWS = 16;
    localparam integer ROW_ADDR_W = 4, ROW_CNT_W = 5;

    reg                  clk = 1'b0;
    reg                  rst_n, soft_rst, start_pulse, bias_en;
    reg                  act_valid, act_last, w_valid, bias_done, pipe_en, egress_pending;
    reg  [TK_W-1:0]      cfg_tk;
    reg  [ROW_CNT_W-1:0] cfg_m_rows;
    reg  [TM_W-1:0]      cfg_tm;
    reg  [TP_W-1:0]      cfg_tp;

    wire                 datapath_en, fsm_act_pop, fsm_w_pop, load_bias_en;
    wire [N-1:0]         load_w_ctrl, swap_w_ctrl;
    wire                 acc_valid, acc_first_k, acc_last_k, acc_tlast, egress_ack;
    wire [ROW_ADDR_W-1:0] acc_row_idx;
    wire                 busy, done, tile_done_pulse, stall_flag;
    wire [31:0]          cycle_cnt, active_cyc_cnt;

    integer err_cnt = 0;
    integer cyc, tile_done_cnt, swap_cnt, load_cnt;

    always #10 clk = ~clk;

    control_fsm #(
        .N(N), .TK_W(TK_W), .TM_W(TM_W), .TP_W(TP_W),
        .MAX_TILE_ROWS(MAX_TILE_ROWS), .ROW_ADDR_W(ROW_ADDR_W), .ROW_CNT_W(ROW_CNT_W)
    ) dut (
        .i_clk(clk), .i_rst_n(rst_n), .i_soft_rst(soft_rst),
        .i_start_pulse(start_pulse), .i_bias_en(bias_en),
        .i_act_valid(act_valid), .i_act_last(act_last),
        .i_w_valid(w_valid), .i_bias_done(bias_done),
        .i_pipe_en(pipe_en), .i_egress_pending(egress_pending),
        .o_datapath_en(datapath_en), .o_fsm_act_pop(fsm_act_pop),
        .o_fsm_w_pop(fsm_w_pop), .o_load_bias_en(load_bias_en),
        .o_load_w_ctrl(load_w_ctrl), .o_swap_w_ctrl(swap_w_ctrl),
        .o_acc_valid(acc_valid), .o_acc_first_k(acc_first_k),
        .o_acc_last_k(acc_last_k), .o_acc_tlast(acc_tlast),
        .o_egress_ack(egress_ack),
        .i_cfg_tk(cfg_tk), .i_cfg_m_rows(cfg_m_rows), .i_cfg_tm(cfg_tm), .i_cfg_tp(cfg_tp),
        .o_acc_row_idx(acc_row_idx),
        .o_busy(busy), .o_done(done), .o_tile_done_pulse(tile_done_pulse),
        .o_stall_flag(stall_flag), .o_cycle_cnt(cycle_cnt), .o_active_cyc_cnt(active_cyc_cnt)
    );

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    initial begin
        chk(dut.META_DEPTH == (2 * N - 1), "META_DEPTH == 2*N - 1");
        rst_n = 0; soft_rst = 0; start_pulse = 0; bias_en = 1;
        act_valid = 1; act_last = 0; w_valid = 1; bias_done = 0; pipe_en = 1; egress_pending = 0;
        cfg_tk = 8'd2; cfg_m_rows = 5'd4; cfg_tm = 8'd2; cfg_tp = 8'd1;
        tile_done_cnt = 0; swap_cnt = 0; load_cnt = 0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1;

        // Start 2-tile run (TM=2, TP=1, TK=2, M=4, bias_en=1)
        @(negedge clk); start_pulse = 1;
        @(posedge clk);
        @(negedge clk); start_pulse = 0;

        begin : run_loop
            integer bcnt;
            bcnt = 0;
            for (cyc = 0; cyc < 120 && busy; cyc = cyc + 1) begin
                bias_done = load_bias_en && (bcnt == 3);
                @(posedge clk);
                if (load_bias_en) begin
                    chk(datapath_en === 1'b0 && fsm_w_pop === 1'b1, "ST_LOAD_BIAS drains without datapath_en");
                    bcnt = (bcnt == 3) ? 0 : (bcnt + 1);
                end else begin
                    bcnt = 0;
                end
                if (tile_done_pulse) tile_done_cnt = tile_done_cnt + 1;
                if (swap_w_ctrl == {N{1'b1}}) swap_cnt = swap_cnt + 1;
                if (load_w_ctrl == {N{1'b1}}) load_cnt = load_cnt + 1;
                if (acc_tlast) egress_pending <= 1'b1;
                else if (egress_ack) egress_pending <= 1'b0;
                if (done) begin
                    @(negedge clk);
                    break;
                end
                @(negedge clk);
            end
        end
        #1;
        chk(busy === 1'b0, "Returned to ST_IDLE after TM*TP=2 tiles");
        chk(tile_done_cnt == 2, "Exactly 2 tile_done pulses");
        chk(active_cyc_cnt == 32'd16, "Active compute cycles == 2 tiles * 2 K * 4 rows = 16");
        chk(swap_cnt == 4 && load_cnt == 4, "4 swap waves and 4 load waves across 2 tiles x TK=2");

        if (err_cnt == 0) $display("PASS: tb_control_fsm (0 errors)");
        else begin $display("FAIL: tb_control_fsm (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
