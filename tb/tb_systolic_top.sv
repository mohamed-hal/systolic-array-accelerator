// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Testbench    : tb_systolic_top
// Description  : Full-system self-checking top-level testbench for
//                systolic_accelerator_top (Modules 1-12). Runs golden-model
//                suites T1-T7 (including bias/no-bias, deep K-tiling, multi-
//                tile, unaligned padding, random backpressure + mid-stream
//                soft_rst recovery, saturation/LeakyReLU/ties, and back-to-
//                back layers without hardware reset). Parameterized by N so
//                the exact same RTL and TB verify both N=4 and N=8 (Gate 3).
// ============================================================================
`timescale 1ns / 1ps

`include "chk_common.svh"

module tb_systolic_top #(
    parameter integer N = 4
);

    localparam integer DATA_W        = 8;
    localparam integer ACC_W         = 32;
    localparam integer MAX_TILE_ROWS = 16;
    localparam integer AXIL_AW       = 6;
    localparam integer AXIL_DW       = 32;
    localparam integer STREAM_W      = N * DATA_W;
    localparam integer MAX_BEATS     = 4096;

    // AXI4-Lite Register Offsets
    localparam [5:0] ADDR_CTRL           = 6'h00;
    localparam [5:0] ADDR_STATUS         = 6'h04;
    localparam [5:0] ADDR_TILE_CFG       = 6'h08;
    localparam [5:0] ADDR_PPU_CFG        = 6'h0C;
    localparam [5:0] ADDR_QUANT_CFG      = 6'h10;
    localparam [5:0] ADDR_CYCLE_CNT      = 6'h14;
    localparam [5:0] ADDR_ACTIVE_CYC_CNT = 6'h18;
    localparam [5:0] ADDR_TILE_CNT       = 6'h1C;

    // ------------------------------------------------------------------------
    // Signals
    // ------------------------------------------------------------------------
    reg                    clk;
    reg                    rst_n;

    reg                    s_axil_awvalid;
    wire                   s_axil_awready;
    reg  [AXIL_AW-1:0]     s_axil_awaddr;
    reg                    s_axil_wvalid;
    wire                   s_axil_wready;
    reg  [AXIL_DW-1:0]     s_axil_wdata;
    reg  [3:0]             s_axil_wstrb;
    wire                   s_axil_bvalid;
    reg                    s_axil_bready;
    wire [1:0]             s_axil_bresp;
    reg                    s_axil_arvalid;
    wire                   s_axil_arready;
    reg  [AXIL_AW-1:0]     s_axil_araddr;
    wire                   s_axil_rvalid;
    reg                    s_axil_rready;
    wire [AXIL_DW-1:0]     s_axil_rdata;
    wire [1:0]             s_axil_rresp;

    reg                    s_axis_act_tvalid;
    reg                    s_axis_act_tlast;
    wire                   s_axis_act_tready;
    reg  [STREAM_W-1:0]    s_axis_act_tdata;

    reg                    s_axis_w_tvalid;
    reg                    s_axis_w_tlast;
    reg                    s_axis_w_tuser;
    wire                   s_axis_w_tready;
    reg  [STREAM_W-1:0]    s_axis_w_tdata;

    wire                   m_axis_out_tvalid;
    wire                   m_axis_out_tlast;
    reg                    m_axis_out_tready;
    wire [STREAM_W-1:0]    m_axis_out_tdata;

    wire                   done_irq;
    wire                   busy_flag;

    integer                err_cnt;
    integer                seed;
    string                 vec_base_dir;
    string                 vec_n_dir;

    // Vector storage buffers
    reg [31:0]             cfg_mem [0:6];
    reg [STREAM_W+3:0]     act_mem [0:MAX_BEATS-1];
    reg [STREAM_W+3:0]     w_mem   [0:MAX_BEATS-1];
    reg [STREAM_W+3:0]     exp_mem [0:MAX_BEATS-1];

    // ------------------------------------------------------------------------
    // Clock Generation (50 MHz = 20 ns)
    // ------------------------------------------------------------------------
    initial clk = 1'b0;
    always #10 clk = ~clk;

    // ------------------------------------------------------------------------
    // DUT Instantiation
    // ------------------------------------------------------------------------
    systolic_accelerator_top #(
        .N             (N),
        .DATA_W        (DATA_W),
        .ACC_W         (ACC_W),
        .MAX_TILE_ROWS (MAX_TILE_ROWS),
        .AXIL_AW       (AXIL_AW),
        .AXIL_DW       (AXIL_DW)
    ) u_dut (
        .i_clk               (clk),
        .i_rst_n             (rst_n),
        .i_s_axil_awvalid    (s_axil_awvalid),
        .o_s_axil_awready    (s_axil_awready),
        .i_s_axil_wvalid     (s_axil_wvalid),
        .o_s_axil_wready     (s_axil_wready),
        .o_s_axil_bvalid     (s_axil_bvalid),
        .i_s_axil_bready     (s_axil_bready),
        .i_s_axil_arvalid    (s_axil_arvalid),
        .o_s_axil_arready    (s_axil_arready),
        .o_s_axil_rvalid     (s_axil_rvalid),
        .i_s_axil_rready     (s_axil_rready),
        .i_s_axis_act_tvalid (s_axis_act_tvalid),
        .i_s_axis_act_tlast  (s_axis_act_tlast),
        .o_s_axis_act_tready (s_axis_act_tready),
        .i_s_axis_w_tvalid   (s_axis_w_tvalid),
        .i_s_axis_w_tlast    (s_axis_w_tlast),
        .i_s_axis_w_tuser    (s_axis_w_tuser),
        .o_s_axis_w_tready   (s_axis_w_tready),
        .o_m_axis_out_tvalid (m_axis_out_tvalid),
        .o_m_axis_out_tlast  (m_axis_out_tlast),
        .i_m_axis_out_tready (m_axis_out_tready),
        .i_s_axil_awaddr     (s_axil_awaddr),
        .i_s_axil_wdata      (s_axil_wdata),
        .i_s_axil_wstrb      (s_axil_wstrb),
        .i_s_axil_araddr     (s_axil_araddr),
        .i_s_axis_act_tdata  (s_axis_act_tdata),
        .i_s_axis_w_tdata    (s_axis_w_tdata),
        .o_s_axil_rdata      (s_axil_rdata),
        .o_m_axis_out_tdata  (m_axis_out_tdata),
        .o_s_axil_bresp      (s_axil_bresp),
        .o_s_axil_rresp      (s_axil_rresp),
        .o_done_irq          (done_irq),
        .o_busy_flag         (busy_flag)
    );

    // ------------------------------------------------------------------------
    // Gate 2 Protocol Checkers (ARM IHI0051 AXI-Stream + AXI4-Lite B/R)
    // ------------------------------------------------------------------------
    `CHK_AXIS_STABILITY(act_ch, clk, rst_n,
                        s_axis_act_tvalid, s_axis_act_tready,
                        s_axis_act_tdata, s_axis_act_tlast, err_cnt)

    `CHK_AXIS_STABILITY(w_ch, clk, rst_n,
                        s_axis_w_tvalid, s_axis_w_tready,
                        {s_axis_w_tuser, s_axis_w_tdata}, s_axis_w_tlast, err_cnt)

    `CHK_AXIS_STABILITY(out_ch, clk, rst_n,
                        m_axis_out_tvalid, m_axis_out_tready,
                        m_axis_out_tdata, m_axis_out_tlast, err_cnt)

    `CHK_AXIL_RESP(axil_ch, clk, rst_n,
                   s_axil_bvalid, s_axil_bready, s_axil_bresp,
                   s_axil_rvalid, s_axil_rready, s_axil_rdata, s_axil_rresp, err_cnt)

    // ------------------------------------------------------------------------
    // Helper Tasks: Reset & AXI4-Lite Master
    // ------------------------------------------------------------------------
    task automatic apply_hw_reset();
        begin
            rst_n             = 1'b0;
            s_axil_awvalid    = 1'b0;
            s_axil_awaddr     = 6'h00;
            s_axil_wvalid     = 1'b0;
            s_axil_wdata      = 32'h0;
            s_axil_wstrb      = 4'hF;
            s_axil_bready     = 1'b0;
            s_axil_arvalid    = 1'b0;
            s_axil_araddr     = 6'h00;
            s_axil_rready     = 1'b0;
            s_axis_act_tvalid = 1'b0;
            s_axis_act_tlast  = 1'b0;
            s_axis_act_tdata  = {STREAM_W{1'b0}};
            s_axis_w_tvalid   = 1'b0;
            s_axis_w_tlast    = 1'b0;
            s_axis_w_tuser    = 1'b0;
            s_axis_w_tdata    = {STREAM_W{1'b0}};
            m_axis_out_tready = 1'b1;
            repeat (5) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
            @(posedge clk);
        end
    endtask

    task automatic axil_write(
        input [5:0]  addr,
        input [31:0] data,
        input [3:0]  strb,
        input [1:0]  exp_bresp
    );
        reg aw_done;
        reg w_done;
        integer wd;
        begin
            @(negedge clk);
            s_axil_awvalid = 1'b1;
            s_axil_awaddr  = addr;
            s_axil_wvalid  = 1'b1;
            s_axil_wdata   = data;
            s_axil_wstrb   = strb;
            s_axil_bready  = 1'b1;
            aw_done        = 1'b0;
            w_done         = 1'b0;
            wd             = 0;
            while (!aw_done || !w_done) begin
                @(posedge clk);
                if (s_axil_awvalid && s_axil_awready) aw_done = 1'b1;
                if (s_axil_wvalid  && s_axil_wready)  w_done  = 1'b1;
                @(negedge clk);
                if (aw_done) s_axil_awvalid = 1'b0;
                if (w_done)  s_axil_wvalid  = 1'b0;
                wd = wd + 1;
                if (wd > 50) $fatal(1, "Timeout on AXIL write addr=0x%02h", addr);
            end
            wd = 0;
            while (!s_axil_bvalid) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 50) $fatal(1, "Timeout on AXIL BVALID addr=0x%02h", addr);
            end
            if (s_axil_bresp !== exp_bresp) begin
                $display("[FAIL] AXIL WR 0x%02h: BRESP=%b expected %b",
                         addr, s_axil_bresp, exp_bresp);
                err_cnt = err_cnt + 1;
            end
            @(negedge clk);
            s_axil_bready = 1'b0;
        end
    endtask

    task automatic axil_read(
        input  [5:0]  addr,
        output [31:0] data,
        input  [1:0]  exp_rresp
    );
        integer wd;
        begin
            @(negedge clk);
            s_axil_arvalid = 1'b1;
            s_axil_araddr  = addr;
            s_axil_rready  = 1'b1;
            wd             = 0;
            @(posedge clk);
            while (!(s_axil_arvalid && s_axil_arready)) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 50) $fatal(1, "Timeout on AXIL ARREADY addr=0x%02h", addr);
            end
            @(negedge clk);
            s_axil_arvalid = 1'b0;
            wd             = 0;
            while (!s_axil_rvalid) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 50) $fatal(1, "Timeout on AXIL RVALID addr=0x%02h", addr);
            end
            data = s_axil_rdata;
            if (s_axil_rresp !== exp_rresp) begin
                $display("[FAIL] AXIL RD 0x%02h: RRESP=%b expected %b",
                         addr, s_axil_rresp, exp_rresp);
                err_cnt = err_cnt + 1;
            end
            @(negedge clk);
            s_axil_rready = 1'b0;
        end
    endtask

    // ------------------------------------------------------------------------
    // Load & Run a Golden-Model Test Suite
    // ------------------------------------------------------------------------
    task automatic run_suite(
        input string suite_name,
        input bit    bp_mode,
        input bit    do_hw_rst
    );
        string suite_dir;
        integer act_beats;
        integer w_beats;
        integer out_beats;
        integer ai;
        integer wi;
        integer oi;
        integer wd;
        reg [31:0] st_val;
        reg [31:0] cyc_cnt;
        reg [31:0] act_cnt;
        reg [STREAM_W-1:0] exp_data;
        reg                exp_last;
        integer local_errs;
        begin
            local_errs = err_cnt;
            suite_dir  = {vec_n_dir, "/", suite_name};

            $readmemh({suite_dir, "/axil_cfg.hex"},     cfg_mem);
            $readmemh({suite_dir, "/act_stream.hex"},   act_mem);
            $readmemh({suite_dir, "/w_stream.hex"},     w_mem);
            $readmemh({suite_dir, "/expected_out.hex"}, exp_mem);

            act_beats = cfg_mem[4];
            w_beats   = cfg_mem[5];
            out_beats = cfg_mem[6];

            if (do_hw_rst) begin
                apply_hw_reset();
            end

            // Configure MMIO Registers
            axil_write(ADDR_TILE_CFG,  cfg_mem[0], 4'hF, 2'b00);
            axil_write(ADDR_PPU_CFG,   cfg_mem[1], 4'hF, 2'b00);
            axil_write(ADDR_QUANT_CFG, cfg_mem[2], 4'hF, 2'b00);
            axil_write(ADDR_TILE_CNT,  cfg_mem[3], 4'hF, 2'b00);

            // Launch Accelerator
            axil_write(ADDR_CTRL, 32'h0000_0001, 4'hF, 2'b00);

            // Concurrent AXI-Stream Drivers & Scoreboard
            fork
                // Weight / Bias Channel Driver
                begin : drv_w
                    wi = 0;
                    while (wi < w_beats) begin
                        @(negedge clk);
                        if (!bp_mode || (({$random(seed)} % 100) < 70)) begin
                            s_axis_w_tvalid = 1'b1;
                            s_axis_w_tdata  = w_mem[wi][STREAM_W-1:0];
                            s_axis_w_tlast  = w_mem[wi][STREAM_W];
                            s_axis_w_tuser  = w_mem[wi][STREAM_W+1];
                            @(posedge clk);
                            while (!s_axis_w_tready) begin
                                @(posedge clk);
                            end
                            wi = wi + 1;
                        end else begin
                            s_axis_w_tvalid = 1'b0;
                            @(posedge clk);
                        end
                    end
                    @(negedge clk);
                    s_axis_w_tvalid = 1'b0;
                    s_axis_w_tlast  = 1'b0;
                    s_axis_w_tuser  = 1'b0;
                end

                // Activation Channel Driver
                begin : drv_act
                    ai = 0;
                    while (ai < act_beats) begin
                        @(negedge clk);
                        if (!bp_mode || (({$random(seed)} % 100) < 70)) begin
                            s_axis_act_tvalid = 1'b1;
                            s_axis_act_tdata  = act_mem[ai][STREAM_W-1:0];
                            s_axis_act_tlast  = act_mem[ai][STREAM_W];
                            @(posedge clk);
                            while (!s_axis_act_tready) begin
                                @(posedge clk);
                            end
                            ai = ai + 1;
                        end else begin
                            s_axis_act_tvalid = 1'b0;
                            @(posedge clk);
                        end
                    end
                    @(negedge clk);
                    s_axis_act_tvalid = 1'b0;
                    s_axis_act_tlast  = 1'b0;
                end

                // Output Egress Scoreboard
                begin : mon_out
                    oi = 0;
                    wd = 0;
                    while (oi < out_beats) begin
                        @(negedge clk);
                        if (!bp_mode) begin
                            m_axis_out_tready = 1'b1;
                        end else begin
                            m_axis_out_tready = (({$random(seed)} % 100) < 60) ? 1'b1 : 1'b0;
                        end
                        @(posedge clk);
                        if (m_axis_out_tvalid && m_axis_out_tready) begin
                            exp_data = exp_mem[oi][STREAM_W-1:0];
                            exp_last = exp_mem[oi][STREAM_W];
                            if ((m_axis_out_tdata !== exp_data) ||
                                (m_axis_out_tlast !== exp_last)) begin
                                $display("[FAIL] %s beat %0d: got data=%0h last=%b, exp data=%0h last=%b",
                                         suite_name, oi,
                                         m_axis_out_tdata, m_axis_out_tlast,
                                         exp_data, exp_last);
                                err_cnt = err_cnt + 1;
                            end
                            oi = oi + 1;
                            wd = 0;
                        end else begin
                            wd = wd + 1;
                            if (wd > 20000) begin
                                $fatal(1, "[TIMEOUT] %s stalled at output beat %0d/%0d",
                                       suite_name, oi, out_beats);
                            end
                        end
                    end
                    @(negedge clk);
                    m_axis_out_tready = 1'b1;
                end
            join

            // Wait for done_irq
            wd = 0;
            while (!done_irq) begin
                @(posedge clk);
                if (m_axis_out_tvalid) begin
                    $display("[FAIL] %s: unexpected extra output beat after %0d beats",
                             suite_name, out_beats);
                    err_cnt = err_cnt + 1;
                end
                wd = wd + 1;
                if (wd > 500) begin
                    $fatal(1, "[TIMEOUT] %s waiting for o_done_irq", suite_name);
                end
            end

            // Check STATUS & Performance Counters
            axil_read(ADDR_STATUS, st_val, 2'b00);
            if (st_val[0] !== 1'b0 || st_val[1] !== 1'b1 || st_val[3] !== 1'b1) begin
                $display("[FAIL] %s STATUS=0x%08h (exp busy=0 done=1 tile_done=1)",
                         suite_name, st_val);
                err_cnt = err_cnt + 1;
            end
            // Second STATUS read must show tile_done read-cleared
            axil_read(ADDR_STATUS, st_val, 2'b00);
            if (st_val[3] !== 1'b0) begin
                $display("[FAIL] %s STATUS[3] tile_done did not read-clear", suite_name);
                err_cnt = err_cnt + 1;
            end

            axil_read(ADDR_CYCLE_CNT,      cyc_cnt, 2'b00);
            axil_read(ADDR_ACTIVE_CYC_CNT, act_cnt, 2'b00);

            // Clear done via CTRL[2] and verify done_irq deasserts
            axil_write(ADDR_CTRL, 32'h0000_0004, 4'hF, 2'b00);
            @(posedge clk);
            if (done_irq !== 1'b0) begin
                $display("[FAIL] %s: o_done_irq did not clear on CTRL[2]", suite_name);
                err_cnt = err_cnt + 1;
            end

            if (err_cnt == local_errs) begin
                $display("[PASS] N=%0d %-10s | bp=%0d | out=%0d beats | cyc=%0d active=%0d",
                         N, suite_name, bp_mode, out_beats, cyc_cnt, act_cnt);
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // T5 Mid-Stream Soft-Reset Recovery Test (R17.1 & R17.2)
    // ------------------------------------------------------------------------
    task automatic run_t5_soft_rst_recovery();
        string suite_dir;
        integer tk_cfg;
        integer m_rows_cfg;
        integer bias_en_cfg;
        integer tile0_w;
        integer tile0_a;
        integer wi;
        integer ai;
        integer wd;
        reg [31:0] st_val;
        begin
            suite_dir = {vec_n_dir, "/T5"};
            $readmemh({suite_dir, "/axil_cfg.hex"},   cfg_mem);
            $readmemh({suite_dir, "/act_stream.hex"}, act_mem);
            $readmemh({suite_dir, "/w_stream.hex"},   w_mem);

            tk_cfg      = cfg_mem[0][7:0];
            m_rows_cfg  = cfg_mem[0][15:8];
            bias_en_cfg = cfg_mem[1][2];
            tile0_w     = (bias_en_cfg ? 4 : 0) + (tk_cfg * N);
            tile0_a     = tk_cfg * m_rows_cfg;

            axil_write(ADDR_TILE_CFG,  cfg_mem[0], 4'hF, 2'b00);
            axil_write(ADDR_PPU_CFG,   cfg_mem[1], 4'hF, 2'b00);
            axil_write(ADDR_QUANT_CFG, cfg_mem[2], 4'hF, 2'b00);
            axil_write(ADDR_TILE_CNT,  cfg_mem[3], 4'hF, 2'b00);
            axil_write(ADDR_CTRL,      32'h0000_0001, 4'hF, 2'b00);

            // Stall egress so Tile 0 beats accumulate and stall in egress skid FIFO
            @(negedge clk);
            m_axis_out_tready = 1'b0;

            // Feed exact Tile 0 stream so ingress completes cleanly before egress stalls
            fork
                begin
                    for (wi = 0; wi < tile0_w; wi = wi + 1) begin
                        @(negedge clk);
                        s_axis_w_tvalid = 1'b1;
                        s_axis_w_tdata  = w_mem[wi][STREAM_W-1:0];
                        s_axis_w_tlast  = w_mem[wi][STREAM_W];
                        s_axis_w_tuser  = w_mem[wi][STREAM_W+1];
                        @(posedge clk);
                        while (!s_axis_w_tready) @(posedge clk);
                    end
                    @(negedge clk);
                    s_axis_w_tvalid = 1'b0;
                    s_axis_w_tlast  = 1'b0;
                    s_axis_w_tuser  = 1'b0;
                end
                begin
                    for (ai = 0; ai < tile0_a; ai = ai + 1) begin
                        @(negedge clk);
                        s_axis_act_tvalid = 1'b1;
                        s_axis_act_tdata  = act_mem[ai][STREAM_W-1:0];
                        s_axis_act_tlast  = act_mem[ai][STREAM_W];
                        @(posedge clk);
                        while (!s_axis_act_tready) @(posedge clk);
                    end
                    @(negedge clk);
                    s_axis_act_tvalid = 1'b0;
                    s_axis_act_tlast  = 1'b0;
                end
            join

            // Wait until stalled output beat appears at m_axis_out
            wd = 0;
            while (!m_axis_out_tvalid) begin
                @(posedge clk);
                wd = wd + 1;
                if (wd > 500) $fatal(1, "[TIMEOUT] T5 soft_rst waiting for m_axis_out_tvalid");
            end

            // Issue mid-stream soft_rst via CTRL[1]=1 while m_axis_out_tready==0
            axil_write(ADDR_CTRL, 32'h0000_0002, 4'hF, 2'b00);
            repeat (3) @(posedge clk);

            // R17.1 check: egress must hold the in-flight valid beat until TREADY=1
            if (m_axis_out_tvalid !== 1'b1) begin
                $display("[FAIL] T5 soft_rst dropped TVALID while !TREADY (R17.1 violation)");
                err_cnt = err_cnt + 1;
            end

            // Release TREADY=1 to accept the single in-flight beat; deferred flush clears rest
            @(negedge clk);
            m_axis_out_tready = 1'b1;
            @(posedge clk);
            @(negedge clk);

            if (busy_flag !== 1'b0 || m_axis_out_tvalid !== 1'b0 || done_irq !== 1'b0) begin
                $display("[FAIL] T5 soft_rst did not clear busy=%b out_v=%b irq=%b",
                         busy_flag, m_axis_out_tvalid, done_irq);
                err_cnt = err_cnt + 1;
            end
            axil_read(ADDR_STATUS, st_val, 2'b00);
            if (st_val[1:0] !== 2'b00) begin
                $display("[FAIL] T5 soft_rst STATUS=0x%08h", st_val);
                err_cnt = err_cnt + 1;
            end

            // Immediately run full T5 with heavy random backpressure & NO hw reset
            run_suite("T5", 1'b1, 1'b0);
        end
    endtask

    // ------------------------------------------------------------------------
    // Main Test Sequence
    // ------------------------------------------------------------------------
    initial begin
        err_cnt = 0;
        seed    = 32'h2026_1211 + N;

        if (!$value$plusargs("VEC_DIR=%s", vec_base_dir)) begin
            vec_base_dir = "model/vectors";
        end
        if (N == 4) begin
            vec_n_dir = {vec_base_dir, "/N4"};
        end else if (N == 8) begin
            vec_n_dir = {vec_base_dir, "/N8"};
        end else begin
            $fatal(1, "Unsupported N=%0d in tb_systolic_top", N);
        end

        $display("====================================================================");
        $display("  tb_systolic_top (N=%0d) | Vectors: %s", N, vec_n_dir);
        $display("====================================================================");

        apply_hw_reset();

        // Quick AXI4-Lite validation check: TK=0 must return SLVERR
        axil_write(ADDR_TILE_CFG, 32'h0000_0400, 4'hF, 2'b10);

        // T1: Single tile (bias disabled & bias enabled)
        run_suite("T1_nobias", 1'b0, 1'b1);
        run_suite("T1_bias",   1'b0, 1'b0);

        // T2: Deep K-tiling (TK=4)
        run_suite("T2",        1'b0, 1'b0);

        // T3: Multi-tile non-square (TM x TP, Mtile > N)
        run_suite("T3",        1'b0, 1'b0);

        // T4: Unaligned padded GEMM (7x11x5)
        run_suite("T4",        1'b0, 1'b0);

        // T5: Random backpressure on all 3 AXI-Stream channels + mid-stream soft_rst recovery
        run_t5_soft_rst_recovery();

        // T6: Corner saturation, LeakyReLU, half-up ties, negative biases
        run_suite("T6",        1'b0, 1'b0);

        // T7: Back-to-back multi-tile layers with NO hardware reset between L1 and L2
        run_suite("T7_L1",     1'b1, 1'b0);
        run_suite("T7_L2",     1'b1, 1'b0);

        if (N == 4) begin
            // Also verify Stage 1.5 ROM vector bit-exactness through full top-level
            run_suite("STAGE15_ROM", 1'b0, 1'b0);
        end

        $display("====================================================================");
        if (err_cnt == 0) begin
            $display("PASS: tb_systolic_top (N=%0d) -- ALL SUITES PASSED (0 errors)", N);
        end else begin
            $display("FAIL: tb_systolic_top (N=%0d) -- %0d errors", N, err_cnt);
            $fatal(1, "tb_systolic_top failed");
        end
        $display("====================================================================");
        $finish;
    end

endmodule
