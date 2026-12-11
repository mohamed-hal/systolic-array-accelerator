`timescale 1ns / 1ps

module tb_ppu_vector;
    localparam integer N = 4, DATA_W = 8, ACC_W = 32, M0_W = 16, SHIFT_W = 5;

    reg                 clk = 1'b0;
    reg                 rst_n, soft_rst, datapath_en, valid_in, tlast_in;
    reg  [N*ACC_W-1:0]  din_vec;
    reg  [1:0]          act_mode;
    reg  [DATA_W-1:0]   out_zp;
    reg  [M0_W-1:0]     quant_m0;
    reg  [SHIFT_W-1:0]  quant_shift;
    wire                valid_out, tlast_out;
    wire [N*DATA_W-1:0] dout_vec;
    integer err_cnt = 0;

    always #10 clk = ~clk;

    ppu_vector #(.N(N), .DATA_W(DATA_W), .ACC_W(ACC_W), .M0_W(M0_W), .SHIFT_W(SHIFT_W)) dut (
        .i_clk(clk), .i_rst_n(rst_n), .i_soft_rst(soft_rst),
        .i_datapath_en(datapath_en), .i_valid_in(valid_in), .i_tlast_in(tlast_in),
        .o_valid_out(valid_out), .o_tlast_out(tlast_out),
        .i_din_vec(din_vec), .i_act_mode(act_mode), .i_out_zp(out_zp),
        .i_quant_m0(quant_m0), .i_quant_shift(quant_shift), .o_dout_vec(dout_vec)
    );

    task automatic chk(input bit c, input string m);
        if (!c) begin $display("FAIL @%0t: %s", $time, m); err_cnt = err_cnt + 1; end
    endtask

    initial begin
        rst_n = 0; soft_rst = 0; datapath_en = 0; valid_in = 0; tlast_in = 0;
        din_vec = '0; act_mode = 2'b00; out_zp = 8'd0; quant_m0 = 16'd1; quant_shift = 5'd0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1; datapath_en = 1;

        // Test 1: Bypass + clamp [-128, +127] + zero-extended M0=16'h8000 (MSB=1, shift=15 -> x*1)
        // Lane 0: 50 -> 50, Lane 1: -50 -> -50, Lane 2: 500 -> +127, Lane 3: -500 -> -128
        act_mode = 2'b00; quant_m0 = 16'h8000; quant_shift = 5'd15; out_zp = 8'd0;
        valid_in = 1; tlast_in = 1;
        din_vec = {-32'sd500, 32'sd500, -32'sd50, 32'sd50};
        @(posedge clk); // Stage 1
        @(negedge clk); valid_in = 0; tlast_in = 1; // R10.3: tlast_in=1 with valid_in=0 MUST NOT assert tlast_out!
        @(posedge clk); #1; // Stage 2 outputs Test 1
        chk(valid_out === 1 && tlast_out === 1, "2-stage valid/tlast latency");
        chk($signed(dout_vec[7:0])   === 8'sd50,   "Unsigned M0=0x8000 lane0=50");
        chk($signed(dout_vec[15:8])  === -8'sd50,  "Unsigned M0=0x8000 lane1=-50");
        chk($signed(dout_vec[23:16]) === 8'sd127,  "Clamp +127");
        chk($signed(dout_vec[31:24]) === -8'sd128, "Clamp -128");

        @(posedge clk); #1;
        chk(valid_out === 0 && tlast_out === 0, "R10.3: tlast_out gated by valid_out");

        // Test 2: LeakyReLU (-16 >>> 3 = -2) + Round-Half-Up tie (shift=1, +1/2 -> +1, -1/2 -> 0) + out_zp=-5
        @(negedge clk);
        act_mode = 2'b10; quant_m0 = 16'd1; quant_shift = 5'd1; out_zp = -8'sd5;
        valid_in = 1; tlast_in = 0;
        // Lane0: 3 -> (3+1)>>1 - 5 = -3; Lane1: -8 -> (-1+1)>>1 - 5 = -5;
        // Lane2: -16 -> (-2+1)>>1 - 5 = -6; Lane3: 20 -> (20+1)>>1 - 5 = +5
        din_vec = {32'sd20, -32'sd16, -32'sd8, 32'sd3};
        @(posedge clk);
        @(negedge clk); valid_in = 0;
        @(posedge clk); #1;
        chk($signed(dout_vec[7:0])   === -8'sd3, "Tie +3/2 -> 2 - 5 = -3");
        chk($signed(dout_vec[15:8])  === -8'sd5, "Leaky -8->-1, tie -1/2->0 - 5 = -5");
        chk($signed(dout_vec[23:16]) === -8'sd6, "Leaky -16->-2, -2/2->-1 - 5 = -6");
        chk($signed(dout_vec[31:24]) === 8'sd5,  "Positive 20->10 - 5 = +5");

        // Test 3: soft_rst clears valid_out even when datapath_en == 0 (R17.1)
        @(negedge clk); datapath_en = 0; soft_rst = 1;
        @(posedge clk); #1;
        chk(valid_out === 0 && tlast_out === 0, "soft_rst clears valid_out while stalled");

        if (err_cnt == 0) $display("PASS: tb_ppu_vector (0 errors)");
        else begin $display("FAIL: tb_ppu_vector (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
