`timescale 1ns / 1ps

module tb_accel_reg_file;

    localparam integer N             = 4;
    localparam integer AXIL_AW       = 6;
    localparam integer AXIL_DW       = 32;
    localparam integer DATA_W        = 8;
    localparam integer TK_W          = 8;
    localparam integer TM_W          = 8;
    localparam integer TP_W          = 8;
    localparam integer MAX_TILE_ROWS = 16;
    localparam integer ROW_CNT_W     = $clog2(MAX_TILE_ROWS + 1);
    localparam integer M0_W          = 16;
    localparam integer SHIFT_W       = 5;

    reg                   clk;
    reg                   rst_n;
    reg                   reg_wr_en;
    reg  [3:0]            reg_wr_strb;
    reg                   reg_rd_en;
    reg  [AXIL_AW-1:0]    reg_wr_addr;
    reg  [AXIL_DW-1:0]    reg_wr_data;
    reg  [AXIL_AW-1:0]    reg_rd_addr;

    reg                   fsm_busy;
    reg                   fsm_done;
    reg                   fsm_tile_done_pulse;
    reg                   stall_flag;
    reg  [31:0]           fsm_cycle_cnt;
    reg  [31:0]           fsm_active_cyc_cnt;

    wire                  reg_wr_err;
    wire                  reg_rd_err;
    wire                  start_pulse;
    wire                  soft_rst;
    wire [AXIL_DW-1:0]    reg_rd_data;
    wire [TK_W-1:0]       cfg_tk;
    wire [ROW_CNT_W-1:0]  cfg_m_rows;
    wire [TM_W-1:0]       cfg_tm;
    wire [TP_W-1:0]       cfg_tp;
    wire [1:0]            act_mode;
    wire                  bias_en;
    wire [DATA_W-1:0]     out_zp;
    wire [M0_W-1:0]       quant_m0;
    wire [SHIFT_W-1:0]    quant_shift;
    wire                  done_irq;

    integer err_cnt;
    reg [31:0] rd_val;
    reg        rd_e;

    accel_reg_file #(
        .N             (N),
        .AXIL_AW       (AXIL_AW),
        .AXIL_DW       (AXIL_DW),
        .DATA_W        (DATA_W),
        .TK_W          (TK_W),
        .TM_W          (TM_W),
        .TP_W          (TP_W),
        .MAX_TILE_ROWS (MAX_TILE_ROWS),
        .ROW_CNT_W     (ROW_CNT_W),
        .M0_W          (M0_W),
        .SHIFT_W       (SHIFT_W)
    ) dut (
        .i_clk                 (clk),
        .i_rst_n               (rst_n),
        .i_reg_wr_en           (reg_wr_en),
        .i_reg_wr_strb         (reg_wr_strb),
        .i_reg_rd_en           (reg_rd_en),
        .o_reg_wr_err          (reg_wr_err),
        .o_reg_rd_err          (reg_rd_err),
        .i_fsm_busy            (fsm_busy),
        .i_fsm_done            (fsm_done),
        .i_fsm_tile_done_pulse (fsm_tile_done_pulse),
        .i_stall_flag          (stall_flag),
        .o_start_pulse         (start_pulse),
        .o_soft_rst            (soft_rst),
        .i_reg_wr_addr         (reg_wr_addr),
        .i_reg_wr_data         (reg_wr_data),
        .i_reg_rd_addr         (reg_rd_addr),
        .i_fsm_cycle_cnt       (fsm_cycle_cnt),
        .i_fsm_active_cyc_cnt  (fsm_active_cyc_cnt),
        .o_reg_rd_data         (reg_rd_data),
        .o_cfg_tk              (cfg_tk),
        .o_cfg_m_rows          (cfg_m_rows),
        .o_cfg_tm              (cfg_tm),
        .o_cfg_tp              (cfg_tp),
        .o_act_mode            (act_mode),
        .o_bias_en             (bias_en),
        .o_out_zp              (out_zp),
        .o_quant_m0            (quant_m0),
        .o_quant_shift         (quant_shift),
        .o_done_irq            (done_irq)
    );

    initial clk = 1'b0;
    always #10 clk = ~clk;

    task automatic write_reg(
        input [5:0]  addr,
        input [31:0] data,
        input [3:0]  strb,
        input        exp_err
    );
        begin
            @(negedge clk);
            reg_wr_en   = 1'b1;
            reg_wr_addr = addr;
            reg_wr_data = data;
            reg_wr_strb = strb;
            #1;
            if (reg_wr_err !== exp_err) begin
                $display("FAIL @%0t: write addr=0x%02h data=0x%08h strb=%b wr_err exp=%b got=%b",
                         $time, addr, data, strb, exp_err, reg_wr_err);
                err_cnt = err_cnt + 1;
            end
            @(posedge clk);
            @(negedge clk);
            reg_wr_en = 1'b0;
        end
    endtask

    task automatic read_reg(
        input  [5:0]  addr,
        input  [31:0] exp_data,
        input         exp_err
    );
        begin
            @(negedge clk);
            reg_rd_en   = 1'b1;
            reg_rd_addr = addr;
            #1;
            rd_val = reg_rd_data;
            rd_e   = reg_rd_err;
            if (rd_e !== exp_err || rd_val !== exp_data) begin
                $display("FAIL @%0t: read addr=0x%02h exp=(err=%b, 0x%08h) got=(err=%b, 0x%08h)",
                         $time, addr, exp_err, exp_data, rd_e, rd_val);
                err_cnt = err_cnt + 1;
            end
            @(posedge clk);
            @(negedge clk);
            reg_rd_en = 1'b0;
        end
    endtask

    initial begin
        err_cnt             = 0;
        rst_n               = 1'b0;
        reg_wr_en           = 1'b0;
        reg_wr_strb         = 4'hF;
        reg_rd_en           = 1'b0;
        reg_wr_addr         = 6'd0;
        reg_wr_data         = 32'd0;
        reg_rd_addr         = 6'd0;
        fsm_busy            = 1'b0;
        fsm_done            = 1'b0;
        fsm_tile_done_pulse = 1'b0;
        stall_flag          = 1'b0;
        fsm_cycle_cnt       = 32'd0;
        fsm_active_cyc_cnt  = 32'd0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;

        // 1. Check reset defaults
        read_reg(6'h04, 32'h0000_0000, 1'b0); // STATUS
        read_reg(6'h08, 32'h0000_0401, 1'b0); // TILE_CFG: m_rows=4, tk=1
        read_reg(6'h0C, 32'h0000_0000, 1'b0); // PPU_CFG
        read_reg(6'h10, 32'h0000_0001, 1'b0); // QUANT_CFG: m0=1, shift=0
        read_reg(6'h1C, 32'h0000_0101, 1'b0); // TILE_CNT: tm=1, tp=1

        // 2. Valid writes + byte-masked WSTRB
        write_reg(6'h08, 32'h0000_0C04, 4'b0011, 1'b0); // m_rows=12, tk=4
        write_reg(6'h08, 32'h0000_10FF, 4'b0010, 1'b0); // byte 1 only -> m_rows=16, tk stays 4
        read_reg (6'h08, 32'h0000_1004, 1'b0);
        write_reg(6'h0C, 32'h0000_F606, 4'b0011, 1'b0); // out_zp=-10(0xF6), bias_en=1, act=2
        read_reg (6'h0C, 32'h0000_F606, 1'b0);
        write_reg(6'h10, 32'h000A_1234, 4'b0111, 1'b0); // shift=10, m0=0x1234
        read_reg (6'h10, 32'h000A_1234, 1'b0);
        write_reg(6'h1C, 32'h0000_0302, 4'b0011, 1'b0); // tm=3, tp=2
        read_reg (6'h1C, 32'h0000_0302, 1'b0);

        // 3. Invalid range -> SLVERR & register preserved
        write_reg(6'h08, 32'h0000_0C00, 4'b0011, 1'b1); // tk=0
        write_reg(6'h08, 32'h0000_0304, 4'b0011, 1'b1); // m_rows=3 < N(4)
        write_reg(6'h08, 32'h0000_1104, 4'b0011, 1'b1); // m_rows=17 > MAX(16)
        write_reg(6'h1C, 32'h0000_0200, 4'b0011, 1'b1); // tp=0
        write_reg(6'h1C, 32'h0000_0002, 4'b0011, 1'b1); // tm=0
        read_reg (6'h08, 32'h0000_1004, 1'b0);
        read_reg (6'h1C, 32'h0000_0302, 1'b0);

        // 4. Unaligned, RO, undefined -> SLVERR
        write_reg(6'h04, 32'h0000_0001, 4'b1111, 1'b1); // RO STATUS
        write_reg(6'h14, 32'h0000_0001, 4'b1111, 1'b1); // RO CYCLE_CNT
        write_reg(6'h20, 32'h0000_0001, 4'b1111, 1'b1); // Undefined
        write_reg(6'h09, 32'h0000_0001, 4'b1111, 1'b1); // Unaligned
        read_reg (6'h20, 32'h0000_0000, 1'b1);          // Undefined read -> 0 + SLVERR
        read_reg (6'h09, 32'h0000_0000, 1'b1);          // Unaligned read -> 0 + SLVERR

        // 5. Sticky STATUS[1] (done) & STATUS[3] (tile_done) + done_clear (CTRL[2])
        @(negedge clk);
        fsm_cycle_cnt      = 32'd148;
        fsm_active_cyc_cnt = 32'd128;
        fsm_tile_done_pulse = 1'b1;
        @(posedge clk);
        @(negedge clk);
        fsm_tile_done_pulse = 1'b0;
        fsm_done            = 1'b1;
        @(posedge clk);
        @(negedge clk);
        fsm_done            = 1'b0;
        #1;
        if (done_irq !== 1'b1) begin
            $display("FAIL: done_irq should be 1");
            err_cnt = err_cnt + 1;
        end
        // Read STATUS -> tile_done=1, done=1; read clears tile_done ONLY
        read_reg(6'h04, 32'h0000_000A, 1'b0);
        read_reg(6'h04, 32'h0000_0002, 1'b0);
        if (done_irq !== 1'b1) begin
            $display("FAIL: STATUS read must not clear done_irq");
            err_cnt = err_cnt + 1;
        end
        // CTRL[2] done_clear clears STATUS[1] and done_irq
        write_reg(6'h00, 32'h0000_0004, 4'b0001, 1'b0);
        read_reg (6'h04, 32'h0000_0000, 1'b0);
        read_reg (6'h14, 32'd148, 1'b0);
        read_reg (6'h18, 32'd128, 1'b0);
        if (done_irq !== 1'b0) begin
            $display("FAIL: done_clear should clear done_irq");
            err_cnt = err_cnt + 1;
        end

        // 6. Busy lock + CTRL[1] soft_rst allowed while busy + config retention
        fsm_busy = 1'b1;
        write_reg(6'h08, 32'h0000_0802, 4'b0011, 1'b1); // Locked while busy
        write_reg(6'h00, 32'h0000_0001, 4'b0001, 1'b1); // Start locked while busy
        write_reg(6'h00, 32'h0000_0002, 4'b0001, 1'b0); // soft_rst allowed while busy!
        fsm_busy = 1'b0;
        // Config must be retained across soft_rst
        read_reg(6'h08, 32'h0000_1004, 1'b0);
        read_reg(6'h1C, 32'h0000_0302, 1'b0);

        if (err_cnt == 0) begin
            $display("PASS: tb_accel_reg_file (all checks passed, 0 errors)");
        end else begin
            $display("FAIL: tb_accel_reg_file (%0d errors)", err_cnt);
        end
        $finish;
    end

endmodule
