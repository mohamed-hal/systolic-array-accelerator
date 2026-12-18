// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_stream_dma
// Author       : Team Spec2Signoff (Stage 3 LUT-Only Descriptor DMA)
// Created      : 2026-12-18
// Description  : Area- and timing-optimized Stage-3 LUT-only Stream DMA engine
//                mapped at 0x4003_0000. Uses narrow ADDR_W-bit (13-bit) DTCM
//                counters and countdown-to-zero tile framing (eliminating all
//                wide adders/comparators) with 0 DSP18 blocks consumed.
//
// Register Map (AXIL_AW = 6):
//   0x00 DMA_CTRL   (W)   : [0] start (W1P), [1] soft_rst (W1P), [2] done_clear (W1P)
//   0x04 DMA_STATUS (R)   : [0] busy, [1] done (sticky), [2] w_done, [3] a_done, [4] o_done
//   0x08 DMA_W_BASE (R/W) : DTCM byte address of Weight+Bias stream (word-aligned)
//   0x0C DMA_W_CFG  (R/W) : [12:0] total_w_beats, [23:16] bias_beats_per_tile, [31:24] w_beats_per_tile
//   0x10 DMA_A_BASE (R/W) : DTCM byte address of Activation stream (word-aligned)
//   0x14 DMA_A_CFG  (R/W) : [12:0] total_a_beats, [28:16] a_beats_per_tile
//   0x18 DMA_O_BASE (R/W) : DTCM byte address of Output destination buffer (word-aligned)
//   0x1C DMA_O_LEN  (R/W) : [12:0] total_o_beats to drain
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

    // Active / Status Outputs
    output wire                o_dma_active,
    output wire                o_dma_done
);

    localparam [1:0]        RESP_OKAY = 2'b00;
    localparam [ADDR_W-1:0] CNT_ZERO  = {ADDR_W{1'b0}};
    localparam [ADDR_W-1:0] CNT_ONE   = {{(ADDR_W-1){1'b0}}, 1'b1};

    localparam [3:0] REG_CTRL   = 4'h0;
    localparam [3:0] REG_STATUS = 4'h1;
    localparam [3:0] REG_W_BASE = 4'h2;
    localparam [3:0] REG_W_CFG  = 4'h3;
    localparam [3:0] REG_A_BASE = 4'h4;
    localparam [3:0] REG_A_CFG  = 4'h5;
    localparam [3:0] REG_O_BASE = 4'h6;
    localparam [3:0] REG_O_LEN  = 4'h7;
    localparam [3:0] REG_CYCLES = 4'h8;

    // ------------------------------------------------------------------------
    // AXI4-Lite Register Slave (Decoupled AW/W)
    // ------------------------------------------------------------------------
    reg                r_aw_seen;
    reg  [3:0]         r_awidx;
    reg                r_aw_is_ctrl;
    reg                r_w_seen;
    reg  [AXIL_DW-1:0] r_wdata;
    reg                r_bvalid;
    reg                r_rvalid;
    reg  [AXIL_DW-1:0] r_rdata;
    (* syn_maxfan = 24 *) reg r_start_pulse;
    reg                r_soft_rst_p;
    reg                r_done_clear_p;

    // Narrow Configuration Registers (sized to 32 KB DTCM = 13-bit words)
    reg  [ADDR_W-1:0]  r_cfg_w_base;
    reg  [ADDR_W-1:0]  r_cfg_w_total;
    reg  [7:0]         r_cfg_w_bias_pt;
    reg  [7:0]         r_cfg_w_wt_pt;
    reg  [ADDR_W-1:0]  r_cfg_a_base;
    reg  [ADDR_W-1:0]  r_cfg_a_total;
    reg  [ADDR_W-1:0]  r_cfg_a_pt;
    reg  [ADDR_W-1:0]  r_cfg_o_base;
    reg  [ADDR_W-1:0]  r_cfg_o_total;

    // Runtime DMA State
    reg                r_busy;
    reg                r_done;
    reg  [31:0]        r_cycles;

    // Weight channel runtime (3-cycle registered Port B + DPB OREG latency)
    reg  [ADDR_W-1:0]  r_w_ptr;
    reg  [ADDR_W-1:0]  r_w_rem;
    reg  [7:0]         r_w_bias_rem;
    reg  [7:0]         r_w_wt_rem;
    reg                r_w_rd_p1;
    reg                r_w_rd_p2;
    reg                r_w_rd_p3;
    reg                r_w_rd_tuser_p1;
    reg                r_w_rd_tuser_p2;
    reg                r_w_rd_tuser_p3;
    reg                r_w_buf_valid;
    reg  [31:0]        r_w_buf_data;
    reg                r_w_buf_tuser;

    // Activation channel runtime (3-cycle registered Port B + DPB OREG latency)
    reg  [ADDR_W-1:0]  r_a_ptr;
    reg  [ADDR_W-1:0]  r_a_rem;
    reg  [ADDR_W-1:0]  r_a_tile_rem;
    reg                r_a_rd_p1;
    reg                r_a_rd_p2;
    reg                r_a_rd_p3;
    reg                r_a_rd_tlast_p1;
    reg                r_a_rd_tlast_p2;
    reg                r_a_rd_tlast_p3;
    reg                r_a_buf_valid;
    reg  [31:0]        r_a_buf_data;
    reg                r_a_buf_tlast;
    reg                r_a_skid_valid;
    reg  [31:0]        r_a_skid_data;
    reg                r_a_skid_tlast;

    // Pre-registered non-zero flags (1-bit FFs -> 0 LUTs on TREADY & BRAM CEB!)
    reg                r_w_rem_nz;
    reg                r_a_rem_nz;
    reg                r_o_rem_nz;
    reg                r_o_tready;

    // Output drain runtime: 1-beat local capture FF isolates u_accel r_tvalid
    // from DMA arbiter, AND registered Port B outputs isolate 16 DPB BRAMs!
    reg  [ADDR_W-1:0]  r_o_ptr;
    reg  [ADDR_W-1:0]  r_o_rem;
    (* syn_maxfan = 16 *) reg r_o_cap_valid;
    reg  [31:0]        r_o_cap_data;
    (* syn_maxfan = 8 *) reg               r_mem_en;
    (* syn_maxfan = 8 *) reg               r_mem_we;
    (* syn_maxfan = 8 *) reg  [ADDR_W-1:0] r_mem_word_addr;
    reg  [31:0]        r_mem_wdata;

    // Unused sink
    wire w_unused_sink;
    assign w_unused_sink = (&i_s_axil_wstrb) ^ i_s_axis_out_tlast
                         ^ (^i_s_axil_awaddr[1:0]) ^ (^i_s_axil_araddr[1:0]);

    // AXI4-Lite Handshakes
    wire               w_aw_hs;
    wire               w_w_hs;
    wire               w_wr_commit;
    wire [3:0]         w_wr_idx_eff;
    wire [AXIL_DW-1:0] w_wr_data_eff;
    wire               w_ar_hs;

    assign o_s_axil_awready = ~r_aw_seen & ~r_bvalid;
    assign o_s_axil_wready  = ~r_w_seen  & ~r_bvalid;
    assign w_aw_hs          = i_s_axil_awvalid & o_s_axil_awready;
    assign w_w_hs           = i_s_axil_wvalid  & o_s_axil_wready;
    // Invariant: r_aw_seen & r_w_seen can only both be 1 when r_bvalid == 0!
    assign w_wr_commit      = r_aw_seen & r_w_seen;
    assign w_wr_idx_eff     = r_awidx;
    assign w_wr_data_eff    = r_wdata;
    assign o_s_axil_arready = ~r_rvalid;
    assign w_ar_hs          = i_s_axil_arvalid & o_s_axil_arready;

    // Stream Handshakes & Completion Flags
    wire w_w_hs_axis;
    wire w_a_hs_axis;
    wire w_w_rem_nz;
    wire w_a_rem_nz;
    wire w_o_rem_nz;
    wire w_w_done;
    wire w_a_done;
    wire w_o_done;

    assign w_w_hs_axis = r_w_buf_valid & i_m_axis_w_tready;
    assign w_a_hs_axis = r_a_buf_valid & i_m_axis_act_tready;
    assign w_w_rem_nz  = r_w_rem_nz;
    assign w_a_rem_nz  = r_a_rem_nz;
    assign w_o_rem_nz  = r_o_rem_nz;
    assign w_w_done    = ~w_w_rem_nz & ~r_w_rd_p1 & ~r_w_rd_p2 & ~r_w_rd_p3 & ~r_w_buf_valid;
    assign w_a_done    = ~w_a_rem_nz & ~r_a_rd_p1 & ~r_a_rd_p2 & ~r_a_rd_p3 & ~r_a_buf_valid & ~r_a_skid_valid;
    assign w_o_done    = ~w_o_rem_nz & ~r_o_cap_valid & ~r_mem_we;

    // Port B Arbitration (Priority 1: Out Drain, 2: Weight Read, 3: Act Read)
    // 100% local FF inputs (r_o_cap_valid) AND 100% FF-registered Port B outputs!
    wire       w_o_hs_axis;
    wire       w_do_o_wr;
    wire       w_w_need_rd;
    wire       w_a_need_rd;
    wire       w_do_w_rd;
    wire       w_do_a_rd;
    wire [2:0] w_a_occ_cur;

    assign o_s_axis_out_tready = r_o_tready;
    assign w_o_hs_axis         = r_o_tready & i_s_axis_out_tvalid;
    assign w_do_o_wr           = r_busy & r_o_cap_valid;

    assign w_w_need_rd = r_busy & w_w_rem_nz & ~r_w_rd_p1 & ~r_w_rd_p2 & ~r_w_rd_p3 & ~r_w_buf_valid;
    assign w_do_w_rd   = ~w_do_o_wr & w_w_need_rd;

    assign w_a_occ_cur = ({2'b00, r_a_buf_valid} + {2'b00, r_a_skid_valid})
                       + ({2'b00, r_a_rd_p1} + {2'b00, r_a_rd_p2} + {2'b00, r_a_rd_p3});
    assign w_a_need_rd = r_busy & w_a_rem_nz & ~w_a_occ_cur[2] & ~w_a_occ_cur[1];
    assign w_do_a_rd   = ~w_do_o_wr & ~w_do_w_rd & w_a_need_rd;

    // DTCM Port B (100% pure registered outputs!) & AXI4-Stream Master Outputs
    assign o_mem_en            = r_mem_en;
    assign o_mem_we            = r_mem_we;
    assign o_mem_word_addr     = r_mem_word_addr;
    assign o_mem_wdata         = r_mem_wdata;

    assign o_m_axis_w_tdata    = r_w_buf_data;
    assign o_m_axis_w_tvalid   = r_w_buf_valid;
    assign o_m_axis_w_tuser    = r_w_buf_tuser;
    assign o_m_axis_w_tlast    = 1'b0;

    assign o_m_axis_act_tdata  = r_a_buf_data;
    assign o_m_axis_act_tvalid = r_a_buf_valid;
    assign o_m_axis_act_tlast  = r_a_buf_tlast;

    assign o_dma_active        = r_busy | r_start_pulse;
    assign o_dma_done          = r_done;

    // Control Pulses (pre-decoded & registered -> cuts r_bvalid -> 100+ DMA CEs!)
    wire w_cmd_ctrl;
    wire w_start_pulse;
    wire w_soft_rst;
    wire w_done_clear;
    assign w_cmd_ctrl    = w_wr_commit & r_aw_is_ctrl;
    assign w_start_pulse = w_cmd_ctrl & w_wr_data_eff[0] & ~r_busy & ~r_start_pulse;
    assign w_soft_rst    = w_cmd_ctrl & w_wr_data_eff[1];
    assign w_done_clear  = w_cmd_ctrl & w_wr_data_eff[2];

    // Non-reset datapath buffer registers (guarded by valid flags -> saves reset LUTs)
    always @(posedge i_clk) begin
        if (w_o_hs_axis) begin
            r_o_cap_data <= i_s_axis_out_tdata;
        end
        if (w_do_o_wr) begin
            r_mem_word_addr <= r_o_ptr;
            r_mem_wdata     <= r_o_cap_data;
        end else if (w_do_w_rd) begin
            r_mem_word_addr <= r_w_ptr;
        end else if (w_do_a_rd) begin
            r_mem_word_addr <= r_a_ptr;
        end
        if (r_busy && r_w_rd_p3) begin
            r_w_buf_data  <= i_mem_rdata;
            r_w_buf_tuser <= r_w_rd_tuser_p3;
        end
        if (r_busy) begin
            case ({w_a_hs_axis, r_a_rd_p3})
                2'b10: begin
                    if (r_a_skid_valid) begin
                        r_a_buf_data  <= r_a_skid_data;
                        r_a_buf_tlast <= r_a_skid_tlast;
                    end
                end
                2'b01: begin
                    if (!r_a_buf_valid) begin
                        r_a_buf_data  <= i_mem_rdata;
                        r_a_buf_tlast <= r_a_rd_tlast_p3;
                    end else begin
                        r_a_skid_data  <= i_mem_rdata;
                        r_a_skid_tlast <= r_a_rd_tlast_p3;
                    end
                end
                2'b11: begin
                    if (r_a_skid_valid) begin
                        r_a_buf_data   <= r_a_skid_data;
                        r_a_buf_tlast  <= r_a_skid_tlast;
                        r_a_skid_data  <= i_mem_rdata;
                        r_a_skid_tlast <= r_a_rd_tlast_p3;
                    end else begin
                        r_a_buf_data  <= i_mem_rdata;
                        r_a_buf_tlast <= r_a_rd_tlast_p3;
                    end
                end
                default: ;
            endcase
        end
    end

    // Sequential Control & Counter Logic
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_aw_seen       <= 1'b0;
            r_awidx         <= 4'd0;
            r_aw_is_ctrl    <= 1'b0;
            r_w_seen        <= 1'b0;
            r_wdata         <= {AXIL_DW{1'b0}};
            r_bvalid        <= 1'b0;
            r_rvalid        <= 1'b0;
            r_rdata         <= {AXIL_DW{1'b0}};
            r_start_pulse   <= 1'b0;
            r_soft_rst_p    <= 1'b0;
            r_done_clear_p  <= 1'b0;
            r_cfg_w_base    <= CNT_ZERO;
            r_cfg_w_total   <= CNT_ZERO;
            r_cfg_w_bias_pt <= 8'd0;
            r_cfg_w_wt_pt   <= 8'd0;
            r_cfg_a_base    <= CNT_ZERO;
            r_cfg_a_total   <= CNT_ZERO;
            r_cfg_a_pt      <= CNT_ZERO;
            r_cfg_o_base    <= CNT_ZERO;
            r_cfg_o_total   <= CNT_ZERO;
            r_busy          <= 1'b0;
            r_done          <= 1'b0;
            r_cycles        <= 32'd0;
            r_w_ptr         <= CNT_ZERO;
            r_w_rem         <= CNT_ZERO;
            r_w_bias_rem    <= 8'd0;
            r_w_wt_rem      <= 8'd0;
            r_w_rd_p1       <= 1'b0;
            r_w_rd_p2       <= 1'b0;
            r_w_rd_p3       <= 1'b0;
            r_w_rd_tuser_p1 <= 1'b0;
            r_w_rd_tuser_p2 <= 1'b0;
            r_w_rd_tuser_p3 <= 1'b0;
            r_w_buf_valid   <= 1'b0;
            r_a_ptr         <= CNT_ZERO;
            r_a_rem         <= CNT_ZERO;
            r_a_tile_rem    <= CNT_ZERO;
            r_a_rd_p1       <= 1'b0;
            r_a_rd_p2       <= 1'b0;
            r_a_rd_p3       <= 1'b0;
            r_a_rd_tlast_p1 <= 1'b0;
            r_a_rd_tlast_p2 <= 1'b0;
            r_a_rd_tlast_p3 <= 1'b0;
            r_a_buf_valid   <= 1'b0;
            r_a_skid_valid  <= 1'b0;
            r_o_ptr         <= CNT_ZERO;
            r_o_rem         <= CNT_ZERO;
            r_o_cap_valid   <= 1'b0;
            r_mem_en        <= 1'b0;
            r_mem_we        <= 1'b0;
            r_w_rem_nz      <= 1'b0;
            r_a_rem_nz      <= 1'b0;
            r_o_rem_nz      <= 1'b0;
            r_o_tready      <= 1'b0;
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
                    case (w_wr_idx_eff)
                        REG_W_BASE: r_cfg_w_base <= w_wr_data_eff[ADDR_W+1:2];
                        REG_W_CFG: begin
                            r_cfg_w_total   <= w_wr_data_eff[ADDR_W-1:0];
                            r_cfg_w_bias_pt <= w_wr_data_eff[23:16];
                            r_cfg_w_wt_pt   <= w_wr_data_eff[31:24];
                        end
                        REG_A_BASE: r_cfg_a_base <= w_wr_data_eff[ADDR_W+1:2];
                        REG_A_CFG: begin
                            r_cfg_a_total <= w_wr_data_eff[ADDR_W-1:0];
                            r_cfg_a_pt    <= w_wr_data_eff[16+ADDR_W-1:16];
                        end
                        REG_O_BASE: r_cfg_o_base  <= w_wr_data_eff[ADDR_W+1:2];
                        REG_O_LEN:  r_cfg_o_total <= w_wr_data_eff[ADDR_W-1:0];
                        default: ;
                    endcase
                end
            end else begin
                if (w_aw_hs) begin
                    r_aw_seen    <= 1'b1;
                    r_awidx      <= i_s_axil_awaddr[5:2];
                    r_aw_is_ctrl <= (i_s_axil_awaddr[5:2] == REG_CTRL);
                end
                if (w_w_hs) begin
                    r_w_seen <= 1'b1;
                    r_wdata  <= i_s_axil_wdata;
                end
            end

            // Register control pulses for single-FF-driven CE fanout
            r_start_pulse  <= w_start_pulse;
            r_soft_rst_p   <= w_soft_rst;
            r_done_clear_p <= w_done_clear;

            // AXI4-Lite Read Channel (Compact status + cycles readback)
            if (r_rvalid && i_s_axil_rready) begin
                r_rvalid <= 1'b0;
            end else if (w_ar_hs) begin
                r_rvalid <= 1'b1;
                case (i_s_axil_araddr[5:2])
                    REG_STATUS: r_rdata <= {27'd0, w_o_done, w_a_done, w_w_done, r_done, (r_busy | r_start_pulse)};
                    REG_CYCLES: r_rdata <= r_cycles;
                    default:    r_rdata <= 32'd0;
                endcase
            end

            // DMA Runtime Datapath Control
            if (r_soft_rst_p) begin
                r_busy         <= 1'b0;
                r_done         <= 1'b0;
                r_w_rem        <= CNT_ZERO;
                r_w_rem_nz     <= 1'b0;
                r_w_rd_p1      <= 1'b0;
                r_w_rd_p2      <= 1'b0;
                r_w_rd_p3      <= 1'b0;
                r_w_buf_valid  <= 1'b0;
                r_a_rem        <= CNT_ZERO;
                r_a_rem_nz     <= 1'b0;
                r_a_rd_p1      <= 1'b0;
                r_a_rd_p2      <= 1'b0;
                r_a_rd_p3      <= 1'b0;
                r_a_buf_valid  <= 1'b0;
                r_a_skid_valid <= 1'b0;
                r_o_rem        <= CNT_ZERO;
                r_o_rem_nz     <= 1'b0;
                r_o_tready     <= 1'b0;
                r_o_cap_valid  <= 1'b0;
                r_mem_en       <= 1'b0;
                r_mem_we       <= 1'b0;
            end else begin
                if (r_done_clear_p) begin
                    r_done <= 1'b0;
                end

                if (r_start_pulse) begin
                    r_busy         <= 1'b1;
                    r_done         <= 1'b0;
                    r_cycles       <= 32'd0;
                    r_w_ptr        <= r_cfg_w_base;
                    r_w_rem        <= r_cfg_w_total;
                    r_w_rem_nz     <= |r_cfg_w_total;
                    r_w_bias_rem   <= r_cfg_w_bias_pt;
                    r_w_wt_rem     <= r_cfg_w_wt_pt;
                    r_w_rd_p1      <= 1'b0;
                    r_w_rd_p2      <= 1'b0;
                    r_w_rd_p3      <= 1'b0;
                    r_w_buf_valid  <= 1'b0;
                    r_a_ptr        <= r_cfg_a_base;
                    r_a_rem        <= r_cfg_a_total;
                    r_a_rem_nz     <= |r_cfg_a_total;
                    r_a_tile_rem   <= r_cfg_a_pt;
                    r_a_rd_p1      <= 1'b0;
                    r_a_rd_p2      <= 1'b0;
                    r_a_rd_p3      <= 1'b0;
                    r_a_buf_valid  <= 1'b0;
                    r_a_skid_valid <= 1'b0;
                    r_o_ptr        <= r_cfg_o_base;
                    r_o_rem        <= r_cfg_o_total;
                    r_o_rem_nz     <= |r_cfg_o_total;
                    r_o_tready     <= |r_cfg_o_total;
                    r_o_cap_valid  <= 1'b0;
                    r_mem_en       <= 1'b0;
                    r_mem_we       <= 1'b0;
                end else if (r_busy) begin
                    r_cycles <= r_cycles + 32'd1;
                    r_mem_en <= w_do_o_wr | w_do_w_rd | w_do_a_rd;
                    r_mem_we <= w_do_o_wr;

                    // 1) Output drain: capture locally -> launch into Port B reg
                    r_o_cap_valid <= w_o_hs_axis;
                    if (w_o_hs_axis) begin
                        r_o_rem    <= r_o_rem - CNT_ONE;
                        r_o_rem_nz <= (r_o_rem != CNT_ONE);
                        r_o_tready <= (r_o_rem != CNT_ONE);
                    end
                    if (w_do_o_wr) begin
                        r_o_ptr    <= r_o_ptr + CNT_ONE;
                    end

                    // 2) Weight channel valid tracking & countdown bias/weight framing
                    if (r_w_rd_p3) begin
                        r_w_buf_valid <= 1'b1;
                    end else if (w_w_hs_axis) begin
                        r_w_buf_valid <= 1'b0;
                    end

                    r_w_rd_p1       <= w_do_w_rd;
                    r_w_rd_p2       <= r_w_rd_p1;
                    r_w_rd_p3       <= r_w_rd_p2;
                    r_w_rd_tuser_p2 <= r_w_rd_tuser_p1;
                    r_w_rd_tuser_p3 <= r_w_rd_tuser_p2;
                    if (w_do_w_rd) begin
                        r_w_ptr    <= r_w_ptr + CNT_ONE;
                        r_w_rem    <= r_w_rem - CNT_ONE;
                        r_w_rem_nz <= (r_w_rem != CNT_ONE);
                        if (|r_w_bias_rem) begin
                            r_w_rd_tuser_p1 <= 1'b1;
                            r_w_bias_rem    <= r_w_bias_rem - 8'd1;
                        end else begin
                            r_w_rd_tuser_p1 <= 1'b0;
                            if (r_w_wt_rem <= 8'd1) begin
                                r_w_bias_rem <= r_cfg_w_bias_pt;
                                r_w_wt_rem   <= r_cfg_w_wt_pt;
                            end else begin
                                r_w_wt_rem <= r_w_wt_rem - 8'd1;
                            end
                        end
                    end

                    // 3) Activation 2-slot valid tracking & countdown tile tlast
                    case ({w_a_hs_axis, r_a_rd_p3})
                        2'b10: begin
                            if (r_a_skid_valid) begin
                                r_a_buf_valid  <= 1'b1;
                                r_a_skid_valid <= 1'b0;
                            end else begin
                                r_a_buf_valid  <= 1'b0;
                            end
                        end
                        2'b01: begin
                            if (!r_a_buf_valid) begin
                                r_a_buf_valid  <= 1'b1;
                            end else begin
                                r_a_skid_valid <= 1'b1;
                            end
                        end
                        2'b11: begin
                            r_a_buf_valid <= 1'b1;
                        end
                        default: ;
                    endcase

                    r_a_rd_p1       <= w_do_a_rd;
                    r_a_rd_p2       <= r_a_rd_p1;
                    r_a_rd_p3       <= r_a_rd_p2;
                    r_a_rd_tlast_p2 <= r_a_rd_tlast_p1;
                    r_a_rd_tlast_p3 <= r_a_rd_tlast_p2;
                    if (w_do_a_rd) begin
                        r_a_ptr    <= r_a_ptr + CNT_ONE;
                        r_a_rem    <= r_a_rem - CNT_ONE;
                        r_a_rem_nz <= (r_a_rem != CNT_ONE);
                        if (r_a_tile_rem == CNT_ONE) begin
                            r_a_rd_tlast_p1 <= 1'b1;
                            r_a_tile_rem    <= r_cfg_a_pt;
                        end else begin
                            r_a_rd_tlast_p1 <= 1'b0;
                            if (|r_a_tile_rem) begin
                                r_a_tile_rem <= r_a_tile_rem - CNT_ONE;
                            end
                        end
                    end

                    // Finish when all 3 channels have completely drained
                    if (w_w_done && w_a_done && w_o_done) begin
                        r_busy     <= 1'b0;
                        r_done     <= 1'b1;
                        r_o_tready <= 1'b0;
                        r_mem_en   <= 1'b0;
                        r_mem_we   <= 1'b0;
                    end
                end else begin
                    r_mem_en <= 1'b0;
                    r_mem_we <= 1'b0;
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
