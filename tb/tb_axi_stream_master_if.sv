`timescale 1ns / 1ps

module tb_axi_stream_master_if;

    localparam integer N             = 4;
    localparam integer DATA_W        = 8;
    localparam integer EGRESS_FIFO_D = 3;
    localparam integer BUS_W         = N * DATA_W;

    reg                clk;
    reg                rst_n;
    reg                soft_rst;
    reg                datapath_en;
    reg                ppu_valid_in;
    reg                ppu_tlast_in;
    reg                m_axis_tready;
    reg                egress_ack;
    reg  [BUS_W-1:0]   ppu_data_in;

    wire               m_axis_tvalid;
    wire               m_axis_tlast;
    wire               pipe_en;
    wire               egress_pending;
    wire [BUS_W-1:0]   m_axis_tdata;

    integer err_cnt;
    integer sent_cnt;
    integer recv_cnt;
    integer idx;
    reg     chk_enable;

    reg [BUS_W:0] exp_queue [0:127];
    integer       q_head;
    integer       q_tail;

    reg             prev_tvalid;
    reg             prev_tlast;
    reg [BUS_W-1:0] prev_tdata;
    reg             prev_tready;

    axi_stream_master_if #(
        .N             (N),
        .DATA_W        (DATA_W),
        .EGRESS_FIFO_D (EGRESS_FIFO_D)
    ) dut (
        .i_clk            (clk),
        .i_rst_n          (rst_n),
        .i_soft_rst       (soft_rst),
        .i_datapath_en    (datapath_en),
        .i_ppu_valid_in   (ppu_valid_in),
        .i_ppu_tlast_in   (ppu_tlast_in),
        .i_m_axis_tready  (m_axis_tready),
        .i_egress_ack     (egress_ack),
        .o_m_axis_tvalid  (m_axis_tvalid),
        .o_m_axis_tlast   (m_axis_tlast),
        .o_pipe_en        (pipe_en),
        .o_egress_pending (egress_pending),
        .i_ppu_data_in    (ppu_data_in),
        .o_m_axis_tdata   (m_axis_tdata)
    );

    initial clk = 1'b0;
    always #10 clk = ~clk; // 50 MHz

    // Timeout watchdog
    initial begin
        #200000;
        $display("FAIL: Simulation timeout!");
        $finish;
    end

    // Synchronous AXI4-Stream scoreboard & ARM IHI0051 stability monitor
    always @(posedge clk) begin
        if (!rst_n) begin
            prev_tvalid <= 1'b0;
            prev_tlast  <= 1'b0;
            prev_tdata  <= {BUS_W{1'b0}};
            prev_tready <= 1'b0;
        end else begin
            // Stability check while stalled
            if (prev_tvalid && !prev_tready) begin
                if (!m_axis_tvalid) begin
                    $display("FAIL @%0t: m_axis_tvalid deasserted while !tready", $time);
                    err_cnt = err_cnt + 1;
                end
                if (m_axis_tdata !== prev_tdata || m_axis_tlast !== prev_tlast) begin
                    $display("FAIL @%0t: m_axis_tdata/tlast mutated while !tready", $time);
                    err_cnt = err_cnt + 1;
                end
            end

            // Sample output handshake on posedge clk
            if (chk_enable && m_axis_tvalid && m_axis_tready) begin
                if (q_head >= q_tail) begin
                    $display("FAIL @%0t: Unexpected output beat %h", $time, m_axis_tdata);
                    err_cnt = err_cnt + 1;
                end else begin
                    if ({m_axis_tlast, m_axis_tdata} !== exp_queue[q_head]) begin
                        $display("FAIL @%0t: Mismatch exp={%b,%h} got={%b,%h}",
                                 $time, exp_queue[q_head][BUS_W], exp_queue[q_head][BUS_W-1:0],
                                 m_axis_tlast, m_axis_tdata);
                        err_cnt = err_cnt + 1;
                    end
                    q_head   = q_head + 1;
                    recv_cnt = recv_cnt + 1;
                end
            end

            // Sample input push on posedge clk
            if (chk_enable && ppu_valid_in && datapath_en) begin
                exp_queue[q_tail] = {ppu_tlast_in, ppu_data_in};
                q_tail   = q_tail + 1;
                sent_cnt = sent_cnt + 1;
            end

            prev_tvalid <= m_axis_tvalid;
            prev_tlast  <= m_axis_tlast;
            prev_tdata  <= m_axis_tdata;
            prev_tready <= m_axis_tready;
        end
    end

    initial begin
        err_cnt       = 0;
        sent_cnt      = 0;
        recv_cnt      = 0;
        q_head        = 0;
        q_tail        = 0;
        chk_enable    = 1'b0;
        rst_n         = 1'b0;
        soft_rst      = 1'b0;
        datapath_en   = 1'b0;
        ppu_valid_in  = 1'b0;
        ppu_tlast_in  = 1'b0;
        ppu_data_in   = {BUS_W{1'b0}};
        m_axis_tready = 1'b0;
        egress_ack    = 1'b0;

        // 1. Reset defaults check
        repeat (3) @(posedge clk);
        #1;
        if (m_axis_tvalid !== 1'b0 || egress_pending !== 1'b0 || pipe_en !== 1'b1) begin
            $display("FAIL: Reset defaults wrong (tvalid=%b, pending=%b, pipe_en=%b)",
                     m_axis_tvalid, egress_pending, pipe_en);
            err_cnt = err_cnt + 1;
        end
        @(negedge clk);
        rst_n      = 1'b1;
        chk_enable = 1'b1;

        // 2. Zero-bubble 1 beat/cycle streaming over 20 beats (modulo-3 wrap)
        m_axis_tready = 1'b1;
        for (idx = 0; idx < 20; idx = idx + 1) begin
            @(negedge clk);
            datapath_en  = pipe_en;
            ppu_valid_in = 1'b1;
            ppu_data_in  = 32'hA000_0000 + idx;
            ppu_tlast_in = (idx == 19);
            @(posedge clk);
            #1;
            if (!pipe_en && idx < 19) begin
                $display("FAIL: pipe_en dropped during full-rate streaming at idx=%0d", idx);
                err_cnt = err_cnt + 1;
            end
        end

        @(negedge clk);
        ppu_valid_in = 1'b0;
        ppu_tlast_in = 1'b0;
        datapath_en  = 1'b0;
        repeat (2) @(posedge clk);
        #1;

        // Check sticky egress_pending after last beat handshake
        if (egress_pending !== 1'b1) begin
            $display("FAIL: egress_pending did not assert after tlast handshake");
            err_cnt = err_cnt + 1;
        end
        repeat (3) @(posedge clk);
        #1;
        if (egress_pending !== 1'b1) begin
            $display("FAIL: egress_pending cleared without egress_ack");
            err_cnt = err_cnt + 1;
        end
        @(negedge clk);
        egress_ack = 1'b1;
        @(posedge clk);
        @(negedge clk);
        egress_ack = 1'b0;
        #1;
        if (egress_pending !== 1'b0) begin
            $display("FAIL: egress_pending did not clear on egress_ack");
            err_cnt = err_cnt + 1;
        end

        // 3. Lossless in-flight beat capture when pipe_en drops 1 -> 0
        @(negedge clk);
        m_axis_tready = 1'b0;
        // Beat 1 -> occ=1, pipe_en stays 1
        datapath_en  = 1'b1;
        ppu_valid_in = 1'b1;
        ppu_data_in  = 32'hCAFE_0001;
        ppu_tlast_in = 1'b0;
        @(posedge clk);

        // Beat 2 -> occ=2, pipe_en drops to 0 on this posedge
        @(negedge clk);
        ppu_data_in  = 32'hCAFE_0002;
        @(posedge clk);
        #1;
        if (pipe_en !== 1'b0) begin
            $display("FAIL: pipe_en should be 0 when occ==2");
            err_cnt = err_cnt + 1;
        end

        // Beat 3 (in-flight beat on exact cycle pipe_en dropped 1->0) -> slot 3!
        @(negedge clk);
        ppu_data_in  = 32'hCAFE_0003;
        ppu_tlast_in = 1'b1;
        @(posedge clk);

        @(negedge clk);
        datapath_en  = 1'b0;
        ppu_valid_in = 1'b0;
        ppu_tlast_in = 1'b0;

        repeat (3) @(posedge clk);
        @(negedge clk);
        m_axis_tready = 1'b1;
        repeat (4) @(posedge clk);

        // Clear egress_pending
        @(negedge clk);
        egress_ack = 1'b1;
        @(posedge clk);
        @(negedge clk);
        egress_ack = 1'b0;

        // 4. Random backpressure torture (25 beats)
        idx = 0;
        while (idx < 25 || q_head < q_tail) begin
            @(negedge clk);
            m_axis_tready = ($urandom % 2);
            datapath_en   = pipe_en;
            if (idx < 25 && pipe_en) begin
                ppu_valid_in = 1'b1;
                ppu_data_in  = 32'hBEEF_0000 + idx;
                ppu_tlast_in = (idx == 24);
                idx = idx + 1;
            end else begin
                ppu_valid_in = 1'b0;
                ppu_tlast_in = 1'b0;
            end
            @(posedge clk);
        end

        @(negedge clk);
        ppu_valid_in = 1'b0;
        datapath_en  = 1'b0;
        egress_ack   = 1'b1;
        @(posedge clk);
        @(negedge clk);
        egress_ack = 1'b0;

        // 5. Protocol-safe mid-stall soft_rst test (disable scoreboard for intentionally flushed beat)
        chk_enable    = 1'b0;
        m_axis_tready = 1'b0;
        datapath_en   = 1'b1;
        ppu_valid_in  = 1'b1;
        ppu_data_in   = 32'hDEAD_1111;
        ppu_tlast_in  = 1'b0;
        @(posedge clk);
        @(negedge clk);
        ppu_data_in   = 32'hDEAD_2222;
        @(posedge clk);
        @(negedge clk);
        ppu_valid_in  = 1'b0;
        datapath_en   = 1'b0;
        soft_rst      = 1'b1; // Assert soft_rst while stalled!
        @(posedge clk);
        @(negedge clk);
        soft_rst      = 1'b0;
        #1;
        if (m_axis_tvalid !== 1'b1 || m_axis_tdata !== 32'hDEAD_1111) begin
            $display("FAIL: soft_rst truncated stalled beat!");
            err_cnt = err_cnt + 1;
        end
        repeat (2) @(posedge clk);
        @(negedge clk);
        m_axis_tready = 1'b1;
        @(posedge clk);
        @(negedge clk);
        #1;
        if (m_axis_tvalid !== 1'b0 || pipe_en !== 1'b1 || egress_pending !== 1'b0) begin
            $display("FAIL: soft_rst did not clear FIFO after stalled handshake completed");
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0 && sent_cnt == recv_cnt) begin
            $display("PASS: tb_axi_stream_master_if (%0d beats verified, 0 errors)", recv_cnt);
        end else begin
            $display("FAIL: tb_axi_stream_master_if (errors=%0d, sent=%0d, recv=%0d)",
                     err_cnt, sent_cnt, recv_cnt);
        end
        $finish;
    end

endmodule
