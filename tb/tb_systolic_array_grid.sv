`timescale 1ns / 1ps

module tb_systolic_array_grid;
    localparam integer N      = 4;
    localparam integer DATA_W = 8;
    localparam integer ACC_W  = 32;

    reg                 clk = 1'b0;
    reg                 rst_n;
    reg                 datapath_en;
    reg  [N*(DATA_W+2)-1:0] act_skew_in;
    wire [N*(DATA_W+2)-1:0] act_skew_out;
    reg  [N*DATA_W-1:0]     w_skew_in;
    wire [N*DATA_W-1:0]     w_skew_out;
    wire [N*DATA_W-1:0]     grid_act;
    wire [N-1:0]            grid_swap;
    wire [N-1:0]            grid_load;
    wire [N*ACC_W-1:0]      grid_psum_bot;
    wire [N*ACC_W-1:0]      deskew_out;

    integer err_cnt = 0;
    integer r, c, cyc;
    reg signed [7:0] A [0:3][0:3];
    reg signed [7:0] B [0:3][0:3];
    reg signed [31:0] C_exp [0:3][0:3];

    always #10 clk = ~clk;

    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : gen_unpack
            assign grid_act[g*8 +: 8] = act_skew_out[g*10 +: 8];
            assign grid_swap[g]       = act_skew_out[g*10 + 8];
            assign grid_load[g]       = act_skew_out[g*10 + 9];
        end
    endgenerate

    skew_unit #(.N(N), .LANE_W(DATA_W+2)) u_act_skew (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_din_vec(act_skew_in), .o_dout_vec(act_skew_out)
    );
    skew_unit #(.N(N), .LANE_W(DATA_W)) u_w_skew (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_din_vec(w_skew_in), .o_dout_vec(w_skew_out)
    );
    systolic_array_grid #(.N(N), .DATA_W(DATA_W), .ACC_W(ACC_W), .USE_OP_ISOL(0)) u_grid (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_swap_w_vec(grid_swap), .i_load_w_vec(grid_load),
        .i_act_vec(grid_act), .i_w_col_vec(w_skew_out),
        .i_psum_top_vec({(N*ACC_W){1'b0}}), .o_psum_bot_vec(grid_psum_bot)
    );
    deskew_unit #(.N(N), .ACC_W(ACC_W)) u_deskew (
        .i_clk(clk), .i_rst_n(rst_n), .i_datapath_en(datapath_en),
        .i_din_vec(grid_psum_bot), .o_dout_vec(deskew_out)
    );

    initial begin
        for (r = 0; r < 4; r = r + 1)
            for (c = 0; c < 4; c = c + 1) begin
                A[r][c] = (r + 1) * (c + 1) - 5;
                B[r][c] = (r - c) * 2 + 1;
            end
        for (r = 0; r < 4; r = r + 1)
            for (c = 0; c < 4; c = c + 1) begin
                C_exp[r][c] = 0;
                for (cyc = 0; cyc < 4; cyc = cyc + 1)
                    C_exp[r][c] = C_exp[r][c] + A[r][cyc] * B[cyc][c];
            end

        rst_n = 1'b0; datapath_en = 1'b0; act_skew_in = '0; w_skew_in = '0;
        repeat (3) @(posedge clk);
        @(negedge clk); rst_n = 1'b1; datapath_en = 1'b1;

        // Preload W0 (4 cycles; load_w on cycle 0)
        for (r = 0; r < 4; r = r + 1) begin
            @(negedge clk);
            w_skew_in = {B[r][3], B[r][2], B[r][1], B[r][0]};
            act_skew_in = '0;
            if (r == 0) begin
                for (c = 0; c < 4; c = c + 1) act_skew_in[c*10 + 9] = 1'b1; // load_w
            end
            @(posedge clk);
        end

        // Stream 4 rows of A (swap_w on row 0) + 7 drain cycles
        for (cyc = 0; cyc < 4 + 2*N - 1; cyc = cyc + 1) begin
            @(negedge clk);
            w_skew_in   = '0;
            act_skew_in = '0;
            if (cyc < 4) begin
                for (c = 0; c < 4; c = c + 1) begin
                    act_skew_in[c*10 +: 8] = A[cyc][c];
                    if (cyc == 0) act_skew_in[c*10 + 8] = 1'b1; // swap_w
                end
            end
            if (cyc >= 2*N - 1) begin
                #1;
                r = cyc - (2*N - 1);
                for (c = 0; c < 4; c = c + 1) begin
                    if ($signed(deskew_out[c*32 +: 32]) !== C_exp[r][c]) begin
                        $display("FAIL row=%0d col=%0d: exp=%0d got=%0d",
                                 r, c, C_exp[r][c], $signed(deskew_out[c*32 +: 32]));
                        err_cnt = err_cnt + 1;
                    end
                end
            end
            @(posedge clk);
        end

        if (err_cnt == 0) $display("PASS: tb_systolic_array_grid (4x4 GEMM 0 errors)");
        else begin $display("FAIL: tb_systolic_array_grid (%0d errors)", err_cnt); $fatal(1); end
        $finish;
    end
endmodule
