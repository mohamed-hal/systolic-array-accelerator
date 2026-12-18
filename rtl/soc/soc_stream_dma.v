// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_stream_dma
// Author       : Team Spec2Signoff (Stage 3 LUT-Only Descriptor DMA)
// Created      : 2026-12-18
// Description  : Stage-3 LUT-only Stream DMA engine mapped at 0x4003_0000.
//                Streams Weight+Bias (with automatic per-tile tuser=1 framing)
//                and Activations (with automatic per-tile tlast=1 framing) from
//                32 KB DTCM Port B to systolic_accelerator_top while draining
//                m_axis_out results back into DTCM simultaneously.
//                Uses strictly LUT incrementers (0 DSP18 blocks consumed).
//                Output drain has top Port-B priority so the egress FIFO can
//                never stall or deadlock.
//
// Register Map (AXIL_AW = 6):
//   0x00 DMA_CTRL   (W)   : [0] start (W1P), [1] soft_rst (W1P), [2] done_clear (W1P)
//   0x04 DMA_STATUS (R)   : [0] busy, [1] done (sticky), [2] w_done, [3] a_done, [4] o_done
//   0x08 DMA_W_BASE (R/W) : DTCM byte address of Weight+Bias stream (word-aligned)
//   0x0C DMA_W_CFG  (R/W) : [15:0] total_w_beats, [23:16] bias_beats_per_tile, [31:24] w_beats_per_tile
//   0x10 DMA_A_BASE (R/W) : DTCM byte address of Activation stream (word-aligned)
//   0x14 DMA_A_CFG  (R/W) : [15:0] total_a_beats, [31:16] a_beats_per_tile
//   0x18 DMA_O_BASE (R/W) : DTCM byte address of Output destination buffer (word-aligned)
//   0x1C DMA_O_LEN  (R/W) : [15:0] total_o_beats to drain
//   0x20 DMA_CYCLES (R)   : 32-bit hardware cycle counter for last/current DMA run
//
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_stream_dma #(
    parameter integer AXIL_AW = 6,
    parameter integer AXIL_DW = 32,
    parameter integer ADDR_W  = 13
) (
    input  wire                i_clk,
    input  wire                i_rst_n,

    // AXI4-Lite Slave Interface (0x4003_0000)
    input  wire [AXIL_AW-1:0]  i_s_axil_awaddr,
    input  wire                i_s_axil_awvalid,
    output wire                o_s_axil_awready,
    input  wire [AXIL_DW-1:0]  i_s_axil_wdata,
    input  wire [3:0]          i_s_axil_wstrb,
    input  wire                i_s_axil_wvalid,
    output wire                o_s_axil_wready,
    output wire [1:0]          o_s_axil_bresp,
    output wire                o_s_axil_bvalid,
    input  wire                i_s_axil_bready,
    input  wire [AXIL_AW-1:0]  i_s_axil_araddr,
    input  wire                i_s_axil_arvalid,
    output wire                o_s_axil_arready,
    output wire [AXIL_DW-1:0]  o_s_axil_rdata,
    output wire [1:0]          o_s_axil_rresp,
    output wire                o_s_axil_rvalid,
    input  wire                i_s_axil_rready,

    // DTCM Port B Native Memory Interface (32 KB = 8192 x 32-bit, 1-cycle read)
    output wire                o_mem_en,
    output wire                o_mem_we,
    output wire [ADDR_W-1:0]   o_mem_word_addr,
    output wire [31:0]         o_mem_wdata,
    input  wire [31:0]         i_mem_rdata,

    // AXI4-Stream Master -> Accelerator Weight/Bias Channel
    output wire [31:0]         o_m_axis_w_tdata,
    output wire                o_m_axis_w_tvalid,
    output wire                o_m_axis_w_tuser,
    output wire                o_m_axis_w_tlast,
    input  wire                i_m_axis_w_tready,

    // AXI4-Stream Master -> Accelerator Activation Channel
    output wire [31:0]         o_m_axis_act_tdata,
    output wire                o_m_axis_act_tvalid,
    output wire                o_m_axis_act_tlast,
    input  wire                i_m_axis_act_tready,

    // AXI4-Stream Slave <- Accelerator Egress Channel
    input  wire [31:0]         i_s_axis_out_tdata,
    input  wire                i_s_axis_out_tvalid,
    input  wire                i_s_axis_out_tlast,
    output wire                o_s_axis_out_tready,

    // Active / Status Outputs (selects DMA over PIO in soc_top)
    output wire                o_dma_active,
    output wire                o_dma_done
);

    localparam [1:0] RESP_OKAY = 2'b00;

    localparam [5:0] ADDR_CTRL   = 6'h00;
    localparam [5:0] ADDR_STATUS = 6'h04;
    localparam [5:0] ADDR_W_BASE = 6'h08;
    localparam [5:0] ADDR_W_CFG  = 6'h0C;
    localparam [5:0] ADDR_A_BASE = 6'h10;
    localparam [5:0] ADDR_A_CFG  = 6'h14;
    localparam [5:0] ADDR_O_BASE = 6'h18;
    localparam [5:0] ADDR_O_LEN  = 6'h1C;
    localparam [5:0] ADDR_CYCLES = 6'h20;

    // ------------------------------------------------------------------------
    // AXI4-Lite Register Slave (Decoupled AW/W)
    // ------------------------------------------------------------------------
    reg                r_aw_seen;
    reg  [AXIL_AW-1:0] r_awaddr;
    reg                r_w_seen;
    reg  [AXIL_DW-1:0] r_wdata;
    reg                r_bvalid;
    reg                r_rvalid;
    reg  [AXIL_DW-1:0] r_rdata;

    wire               w_aw_hs;
    wire               w_w_hs;
    wire               w_wr_commit;
    wire [AXIL_AW-1:0] w_wr_addr_eff;
    wire [AXIL_DW-1:0] w_wr_data_eff;
    wire               w_ar_hs;

    // Configuration Registers
    reg  [ADDR_W-1:0]  r_cfg_w_base;
    reg  [15:0]        r_cfg_w_total;
    reg  [7:0]         r_cfg_w_bias_pt;
    reg  [7:0]         r_cfg_w_wt_pt;
    reg  [ADDR_W-1:0]  r_cfg_a_base;
    reg  [15:0]        r_cfg_a_total;
    reg  [15:0]        r_cfg_a_pt;
    reg  [ADDR_W-1:0]  r_cfg_o_base;
    reg  [15:0]        r_cfg_o_total;

    // Runtime DMA State
    reg                r_busy;
    reg                r_done;
    reg  [31:0]        r_cycles;

    // Weight channel runtime counters + 1-beat prefetch buffer
    reg  [ADDR_W-1:0]  r_w_ptr;
    reg  [15:0]        r_w_rem;
    reg  [8:0]         r_w_tile_idx;
    reg                r_w_rd_pend;
    reg                r_w_rd_tuser;
    reg                r_w_buf_valid;
    reg  [31:0]        r_w_buf_data;
    reg                r_w_buf_tuser;

    // Activation channel runtime counters + 2-slot prefetch queue (full 1-beat/cyc rate!)
    reg  [ADDR_W-1:0]  r_a_ptr;
    reg  [15:0]        r_a_rem;
    reg  [15:0]        r_a_tile_idx;
    reg                r_a_rd_pend;
    reg                r_a_rd_tlast;
    reg                r_a_buf_valid;
    reg  [31:0]        r_a_buf_data;
    reg                r_a_buf_tlast;
    reg                r_a_skid_valid;
    reg  [31:0]        r_a_skid_data;
    reg                r_a_skid_tlast;

    // Output drain runtime counters
    reg  [ADDR_W-1:0]  r_o_ptr;
    reg  [15:0]        r_o_rem;

    // Unused sink
    wire w_unused_sink;
    assign w_unused_sink = (&i_s_axil_wstrb) ^ i_s_axis_out_tlast;

    // AXI4-Lite Handshakes
    assign o_s_axil_awready = ~r_aw_seen & ~r_bvalid;
    assign o_s_axil_wready  = ~r_w_seen  & ~r_bvalid;
    assign w_aw_hs          = i_s_axil_awvalid & o_s_axil_awready;
    assign w_w_hs           = i_s_axil_wvalid  & o_s_axil_wready;
    assign w_wr_commit      = (r_aw_seen | w_aw_hs) & (r_w_seen | w_w_hs);
    assign w_wr_addr_eff    = r_aw_seen ? r_awaddr : i_s_axil_awaddr;
    assign w_wr_data_eff    = r_w_seen  ? r_wdata  : i_s_axil_wdata;
    assign o_s_axil_arready = ~r_rvalid;
    assign w_ar_hs          = i_s_axil_arvalid & o_s_axil_arready;

    // Stream Handshakes
    wire w_w_hs_axis;
    wire w_a_hs_axis;
    assign w_w_hs_axis = r_w_buf_valid & i_m_axis_w_tready;
    assign w_a_hs_axis = r_a_buf_valid & i_m_axis_act_tready;

    // Completion flags
    wire w_w_done;
    wire w_a_done;
    wire w_o_done;
    assign w_w_done = (r_w_rem == 16'd0) & ~r_w_rd_pend & ~r_w_buf_valid;
    assign w_a_done = (r_a_rem == 16'd0) & ~r_a_rd_pend & ~r_a_buf_valid & ~r_a_skid_valid;
    assign w_o_done = (r_o_rem == 16'd0);

    // ------------------------------------------------------------------------
    // Port B Arbitration (Priority 1: Out Drain, 2: Weight Read, 3: Act Read)
    // ------------------------------------------------------------------------
    wire w_do_o_wr;
    wire w_w_need_rd;
    wire w_a_need_rd;
    wire w_do_w_rd;
    wire w_do_a_rd;
    wire [1:0] w_a_occ_after_pop;
    wire [1:0] w_a_occ_after_fill;
    wire [8:0] w_w_tile_total;

    assign w_w_tile_total = {1'b0, r_cfg_w_bias_pt} + {1'b0, r_cfg_w_wt_pt};

    // Priority 1: Always drain m_axis_out immediately when valid!
    assign w_do_o_wr           = r_busy & (r_o_rem != 16'd0) & i_s_axis_out_tvalid;
    assign o_s_axis_out_tready = w_do_o_wr;

    // Priority 2: Weight prefetch when buffer is free (or being popped) & no read in flight
    assign w_w_need_rd = r_busy & (r_w_rem != 16'd0) & ~r_w_rd_pend
                       & (~r_w_buf_valid | w_w_hs_axis);
    assign w_do_w_rd   = ~w_do_o_wr & w_w_need_rd;

    // Priority 3: Activation prefetch (2-slot queue -> sustains 1 beat/cycle!)
    assign w_a_occ_after_pop  = ({1'b0, r_a_buf_valid} + {1'b0, r_a_skid_valid})
                              - {1'b0, w_a_hs_axis};
    assign w_a_occ_after_fill = w_a_occ_after_pop + {1'b0, r_a_rd_pend};
    assign w_a_need_rd        = r_busy & (r_a_rem != 16'd0) & (w_a_occ_after_fill < 2'd2);
    assign w_do_a_rd          = ~w_do_o_wr & ~w_do_w_rd & w_a_need_rd;

    // Drive DTCM Port B
    assign o_mem_en        = w_do_o_wr | w_do_w_rd | w_do_a_rd;
    assign o_mem_we        = w_do_o_wr;
    assign o_mem_word_addr = w_do_o_wr ? r_o_ptr :
                             w_do_w_rd ? r_w_ptr : r_a_ptr;
    assign o_mem_wdata     = i_s_axis_out_tdata;

    // Drive Accelerator Streams (registered outputs -> 100% ARM IHI0051 compliant!)
    assign o_m_axis_w_tdata    = r_w_buf_data;
    assign o_m_axis_w_tvalid   = r_w_buf_valid;
    assign o_m_axis_w_tuser    = r_w_buf_tuser;
    assign o_m_axis_w_tlast    = 1'b0;

    assign o_m_axis_act_tdata  = r_a_buf_data;
    assign o_m_axis_act_tvalid = r_a_buf_valid;
    assign o_m_axis_act_tlast  = r_a_buf_tlast;

    assign o_dma_active        = r_busy;
    assign o_dma_done          = r_done;

    // Control pulses
    wire w_cmd_ctrl;
    wire w_start_pulse;
    wire w_soft_rst;
    wire w_done_clear;
    assign w_cmd_ctrl    = w_wr_commit & (w_wr_addr_eff[5:2] == ADDR_CTRL[5:2]);
    assign w_start_pulse = w_cmd_ctrl & w_wr_data_eff[0] & ~r_busy;
    assign w_soft_rst    = w_cmd_ctrl & w_wr_data_eff[1];
    assign w_done_clear  = w_cmd_ctrl & w_wr_data_eff[2];

    // ------------------------------------------------------------------------
    // Sequential Logic
    // ------------------------------------------------------------------------
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_aw_seen       <= 1'b0;
            r_awaddr        <= {AXIL_AW{1'b0}};
            r_w_seen        <= 1'b0;
            r_wdata         <= {AXIL_DW{1'b0}};
            r_bvalid        <= 1'b0;
            r_rvalid        <= 1'b0;
            r_rdata         <= {AXIL_DW{1'b0}};
            r_cfg_w_base    <= {ADDR_W{1'b0}};
            r_cfg_w_total   <= 16'd0;
            r_cfg_w_bias_pt <= 8'd0;
            r_cfg_w_wt_pt   <= 8'd0;
            r_cfg_a_base    <= {ADDR_W{1'b0}};
            r_cfg_a_total   <= 16'd0;
            r_cfg_a_pt      <= 16'd0;
            r_cfg_o_base    <= {ADDR_W{1'b0}};
            r_cfg_o_total   <= 16'd0;
            r_busy          <= 1'b0;
            r_done          <= 1'b0;
            r_cycles        <= 32'd0;
            r_w_ptr         <= {ADDR_W{1'b0}};
            r_w_rem         <= 16'd0;
            r_w_tile_idx    <= 9'd0;
            r_w_rd_pend     <= 1'b0;
            r_w_rd_tuser    <= 1'b0;
            r_w_buf_valid   <= 1'b0;
            r_w_buf_data    <= 32'd0;
            r_w_buf_tuser   <= 1'b0;
            r_a_ptr         <= {ADDR_W{1'b0}};
            r_a_rem         <= 16'd0;
            r_a_tile_idx    <= 16'd0;
            r_a_rd_pend     <= 1'b0;
            r_a_rd_tlast    <= 1'b0;
            r_a_buf_valid   <= 1'b0;
            r_a_buf_data    <= 32'd0;
            r_a_buf_tlast   <= 1'b0;
            r_a_skid_valid  <= 1'b0;
            r_a_skid_data   <= 32'd0;
            r_a_skid_tlast  <= 1'b0;
            r_o_ptr         <= {ADDR_W{1'b0}};
            r_o_rem         <= 16'd0;
        end else begin
            // AXI4-Lite Write Channel
            if (r_bvalid && i_s_axil_bready) begin
                r_bvalid <= 1'b0;
            end
            if (w_wr_commit) begin
                r_aw_seen <= 1'b0;
                r_w_seen  <= 1'b0;
                r_bvalid  <= 1'b1;
                if (!r_busy) begin
                    case (w_wr_addr_eff[5:2])
                        ADDR_W_BASE[5:2]: r_cfg_w_base <= w_wr_data_eff[ADDR_W+1:2];
                        ADDR_W_CFG[5:2]: begin
                            r_cfg_w_total   <= w_wr_data_eff[15:0];
                            r_cfg_w_bias_pt <= w_wr_data_eff[23:16];
                            r_cfg_w_wt_pt   <= w_wr_data_eff[31:24];
                        end
                        ADDR_A_BASE[5:2]: r_cfg_a_base <= w_wr_data_eff[ADDR_W+1:2];
                        ADDR_A_CFG[5:2]: begin
                            r_cfg_a_total <= w_wr_data_eff[15:0];
                            r_cfg_a_pt    <= w_wr_data_eff[31:16];
                        end
                        ADDR_O_BASE[5:2]: r_cfg_o_base  <= w_wr_data_eff[ADDR_W+1:2];
                        ADDR_O_LEN[5:2]:  r_cfg_o_total <= w_wr_data_eff[15:0];
                        default: ;
                    endcase
                end
            end else begin
                if (w_aw_hs) begin
                    r_aw_seen <= 1'b1;
                    r_awaddr  <= i_s_axil_awaddr;
                end
                if (w_w_hs) begin
                    r_w_seen <= 1'b1;
                    r_wdata  <= i_s_axil_wdata;
                end
            end

            // AXI4-Lite Read Channel
            if (r_rvalid && i_s_axil_rready) begin
                r_rvalid <= 1'b0;
            end else if (w_ar_hs) begin
                r_rvalid <= 1'b1;
                case (i_s_axil_araddr[5:2])
                    ADDR_STATUS[5:2]: r_rdata <= {27'd0, w_o_done, w_a_done, w_w_done, r_done, r_busy};
                    ADDR_W_BASE[5:2]: r_rdata <= {17'd0, r_cfg_w_base, 2'b00};
                    ADDR_W_CFG[5:2]:  r_rdata <= {r_cfg_w_wt_pt, r_cfg_w_bias_pt, r_cfg_w_total};
                    ADDR_A_BASE[5:2]: r_rdata <= {17'd0, r_cfg_a_base, 2'b00};
                    ADDR_A_CFG[5:2]:  r_rdata <= {r_cfg_a_pt, r_cfg_a_total};
                    ADDR_O_BASE[5:2]: r_rdata <= {17'd0, r_cfg_o_base, 2'b00};
                    ADDR_O_LEN[5:2]:  r_rdata <= {16'd0, r_cfg_o_total};
                    ADDR_CYCLES[5:2]: r_rdata <= r_cycles;
                    default:          r_rdata <= 32'd0;
                endcase
            end

            // DMA Runtime Datapath
            if (w_soft_rst) begin
                r_busy         <= 1'b0;
                r_done         <= 1'b0;
                r_w_rem        <= 16'd0;
                r_w_rd_pend    <= 1'b0;
                r_w_buf_valid  <= 1'b0;
                r_a_rem        <= 16'd0;
                r_a_rd_pend    <= 1'b0;
                r_a_buf_valid  <= 1'b0;
                r_a_skid_valid <= 1'b0;
                r_o_rem        <= 16'd0;
            end else begin
                if (w_done_clear) begin
                    r_done <= 1'b0;
                end

                if (w_start_pulse) begin
                    r_busy         <= 1'b1;
                    r_done         <= 1'b0;
                    r_cycles       <= 32'd0;
                    r_w_ptr        <= r_cfg_w_base;
                    r_w_rem        <= r_cfg_w_total;
                    r_w_tile_idx   <= 9'd0;
                    r_w_rd_pend    <= 1'b0;
                    r_w_buf_valid  <= 1'b0;
                    r_a_ptr        <= r_cfg_a_base;
                    r_a_rem        <= r_cfg_a_total;
                    r_a_tile_idx   <= 16'd0;
                    r_a_rd_pend    <= 1'b0;
                    r_a_buf_valid  <= 1'b0;
                    r_a_skid_valid <= 1'b0;
                    r_o_ptr        <= r_cfg_o_base;
                    r_o_rem        <= r_cfg_o_total;
                end else if (r_busy) begin
                    r_cycles <= r_cycles + 32'd1;

                    // 1) Output drain write
                    if (w_do_o_wr) begin
                        r_o_ptr <= r_o_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        r_o_rem <= r_o_rem - 16'd1;
                    end

                    // 2) Weight channel: capture returning BRAM read into 1-slot buffer
                    if (r_w_rd_pend) begin
                        r_w_buf_valid <= 1'b1;
                        r_w_buf_data  <= i_mem_rdata;
                        r_w_buf_tuser <= r_w_rd_tuser;
                    end else if (w_w_hs_axis) begin
                        r_w_buf_valid <= 1'b0;
                    end

                    // Issue new weight BRAM read
                    r_w_rd_pend <= w_do_w_rd;
                    if (w_do_w_rd) begin
                        r_w_ptr      <= r_w_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        r_w_rem      <= r_w_rem - 16'd1;
                        r_w_rd_tuser <= (r_w_tile_idx < {1'b0, r_cfg_w_bias_pt});
                        if ((w_w_tile_total != 9'd0) && (r_w_tile_idx + 9'd1 >= w_w_tile_total)) begin
                            r_w_tile_idx <= 9'd0;
                        end else begin
                            r_w_tile_idx <= r_w_tile_idx + 9'd1;
                        end
                    end

                    // 3) Activation channel: 2-slot lossless queue update
                    case ({w_a_hs_axis, r_a_rd_pend})
                        2'b00: begin
                            // Hold
                        end
                        2'b10: begin
                            // Pop only
                            if (r_a_skid_valid) begin
                                r_a_buf_valid  <= 1'b1;
                                r_a_buf_data   <= r_a_skid_data;
                                r_a_buf_tlast  <= r_a_skid_tlast;
                                r_a_skid_valid <= 1'b0;
                            end else begin
                                r_a_buf_valid  <= 1'b0;
                            end
                        end
                        2'b01: begin
                            // Fill only (from returning BRAM read)
                            if (!r_a_buf_valid) begin
                                r_a_buf_valid <= 1'b1;
                                r_a_buf_data  <= i_mem_rdata;
                                r_a_buf_tlast <= r_a_rd_tlast;
                            end else begin
                                r_a_skid_valid <= 1'b1;
                                r_a_skid_data  <= i_mem_rdata;
                                r_a_skid_tlast <= r_a_rd_tlast;
                            end
                        end
                        2'b11: begin
                            // Simultaneous pop & fill
                            if (r_a_skid_valid) begin
                                r_a_buf_valid  <= 1'b1;
                                r_a_buf_data   <= r_a_skid_data;
                                r_a_buf_tlast  <= r_a_skid_tlast;
                                r_a_skid_valid <= 1'b1;
                                r_a_skid_data  <= i_mem_rdata;
                                r_a_skid_tlast <= r_a_rd_tlast;
                            end else begin
                                r_a_buf_valid  <= 1'b1;
                                r_a_buf_data   <= i_mem_rdata;
                                r_a_buf_tlast  <= r_a_rd_tlast;
                            end
                        end
                        default: ;
                    endcase

                    // Issue new activation BRAM read
                    r_a_rd_pend <= w_do_a_rd;
                    if (w_do_a_rd) begin
                        r_a_ptr      <= r_a_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        r_a_rem      <= r_a_rem - 16'd1;
                        r_a_rd_tlast <= (r_cfg_a_pt != 16'd0)
                                      && (r_a_tile_idx + 16'd1 >= r_cfg_a_pt);
                        if ((r_cfg_a_pt != 16'd0) && (r_a_tile_idx + 16'd1 >= r_cfg_a_pt)) begin
                            r_a_tile_idx <= 16'd0;
                        end else begin
                            r_a_tile_idx <= r_a_tile_idx + 16'd1;
                        end
                    end

                    // Finish when all 3 channels have completely drained
                    if (w_w_done && w_a_done && w_o_done) begin
                        r_busy <= 1'b0;
                        r_done <= 1'b1;
                    end
                end
            end
        end
    end

    assign o_s_axil_bvalid = r_bvalid;
    assign o_s_axil_bresp  = RESP_OKAY;
    assign o_s_axil_rvalid = r_rvalid;
    assign o_s_axil_rdata  = r_rdata;
    assign o_s_axil_rresp  = RESP_OKAY;

endmodule

`default_nettype wire
