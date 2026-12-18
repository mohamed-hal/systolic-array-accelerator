`timescale 1ns / 1ps

module tb_accum_bank;
    localparam integer N = 4, ACC_W = 32, MAX_TILE_ROWS = 16, ROW_ADDR_W = 4;

    reg                   clk = 1'b0;
    reg                   rst_n, soft_rst, datapath_en;
    reg                   valid_in, tlast_in, is_first_k, is_last_k, bias_en;
    reg  [ROW_ADDR_W-1:0] row_idx;
    reg  [N*ACC_W-1:0]    deskew_in, bias_in;
    wire                  ppu_valid_out, ppu_tlast_out;
    wire [N*ACC_W-1:0]    ppu_data_out;
    integer err_cnt = 0;

    always #10 clk = ~clk;

    accum_bank #(.N(N), .ACC_W(ACC_W), .MAX_TILE_ROWS(MAX_TILE_ROWS), .ROW_ADDR_W(ROW_ADDR_W)) dut (
        .i_clk(clk), .i_rst_n(rst_n), .i_soft_rst(soft_rst),
        .i_datapath_en(datapath_en), .i_pipe_en(1'b1), .i_valid_in(valid_in), .i_tlast_in(tlast_in),
        .i_is_first_k(is_first_k), .i_is_first_k_pre1(is_first_k), .i_is_last_k(is_last_k), .i_bias_en(bias_en),
        .o_ppu_valid_out(ppu_valid_out), .o_ppu_tlast_out(ppu_tlast_out),
        .i_row_idx(row_idx), .i_row_idx_pre2(row_idx), .i_deskew_in(deskew_in), .i_bias_in(bias_in),
        .o_ppu_data_out(ppu_data_out)
    );

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    initial begin
        rst_n = 0; soft_rst = 0; datapath_en = 0; valid_in = 0; tlast_in = 0;
        is_first_k = 0; is_last_k = 0; bias_en = 0; row_idx = 0;
        deskew_in = '0; bias_in = {32'sd40, -32'sd30, 32'sd20, -32'sd10};
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1; datapath_en = 1;

        // Mode 4: Single-tile TK=1, bias_en=0
        valid_in = 1; is_first_k = 1; is_last_k = 1; bias_en = 0; tlast_in = 1; row_idx = 0;
        deskew_in = {32'sd4, 32'sd3, 32'sd2, 32'sd1};
        @(posedge clk); #1;
        chk(ppu_valid_out === 1 && ppu_tlast_out === 1, "Mode 4 valid/tlast");
        chk(ppu_data_out === {32'sd4, 32'sd3, 32'sd2, 32'sd1}, "Mode 4 bias_en=0");

        // Mode 1 -> Mode 2 -> Mode 3 across 3 K-tiles with bias_en=1 on row 5
        @(negedge clk);
        is_first_k = 1; is_last_k = 0; bias_en = 1; tlast_in = 0; row_idx = 4'd5;
        deskew_in = {32'sd10, 32'sd10, 32'sd10, 32'sd10};
        @(posedge clk); #1;
        chk(ppu_valid_out === 0, "Mode 1 suppresses PPU valid");

        @(negedge clk);
        is_first_k = 0; is_last_k = 0;
        deskew_in = {32'sd5, 32'sd5, 32'sd5, 32'sd5};
        @(posedge clk); #1;
        chk(ppu_valid_out === 0, "Mode 2 suppresses PPU valid");

        @(negedge clk);
        is_first_k = 0; is_last_k = 1; tlast_in = 1;
        deskew_in = {32'sd1, 32'sd2, 32'sd3, 32'sd4};
        @(posedge clk); #1;
        chk(ppu_valid_out === 1 && ppu_tlast_out === 1, "Mode 3 fires PPU valid+tlast");
        chk(ppu_data_out === {32'sd56, -32'sd13, 32'sd38, 32'sd9}, "Mode 3 sum = bias + 3 K-tiles");

        // soft_rst clears frozen valid_out even when datapath_en == 0 (R17.1)
        @(negedge clk); datapath_en = 0; soft_rst = 1;
        @(posedge clk); #1;
        chk(ppu_valid_out === 0 && ppu_tlast_out === 0, "soft_rst clears valid/tlast while stalled");

        if (err_cnt == 0) $display("PASS: tb_accum_bank (0 errors)");
        else begin $display("FAIL: tb_accum_bank (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
