// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_stream_pio
// Author       : Team Spec2Signoff (Stage 2 SoC Integration)
// Created      : 2026-12-18
// Description  : AXI4-Lite to AXI4-Stream PIO Bridge at 0x4002_0000.
//                Strictly implements Spec §6.3, Errata E3, Rule R13 (decoupled
//                AW/W write collector), and Rule R14 (ARM IHI0051 valid
//                qualification with SLVERR on not-ready target).
//
// Register Map (AXIL_AW = 6):
//   0x00 WDATA       (W)   : Push 1 beat to s_axis_w (tuser=0, tlast=0)
//   0x04 ADATA       (W)   : Push 1 beat to s_axis_act (tlast=0)
//   0x08 RDATA       (R)   : Pop 1 beat from m_axis_out (0xDEAD_BEEF+SLVERR if empty)
//   0x0C PIO_STATUS  (R)   : {29'd0, m_axis_out_tvalid, s_axis_act_tready, s_axis_w_tready}
//   0x10 BEATS       (R)   : 32-bit count of result beats popped from m_axis_out
//   0x14 WDATA_BIAS  (W)   : Push 1 beat to s_axis_w (tuser=1, tlast=0)
//   0x18 ADATA_LAST  (W)   : Push 1 beat to s_axis_act (tlast=1)
//   0x1C-0x3C Reserved (RW): Read 0 + OKAY, Write ignored + OKAY
//
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_stream_pio #(
    parameter integer AXIL_AW = 6,
    parameter integer AXIL_DW = 32
) (
    input  wire                i_clk,
    input  wire                i_rst_n,

    // AXI4-Lite Slave Interface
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

    // AXI4-Stream Master -> Accelerator Weight/Bias Channel
    output wire [AXIL_DW-1:0]  o_m_axis_w_tdata,
    output wire                o_m_axis_w_tvalid,
    output wire                o_m_axis_w_tuser,
    output wire                o_m_axis_w_tlast,
    input  wire                i_m_axis_w_tready,

    // AXI4-Stream Master -> Accelerator Activation Channel
    output wire [AXIL_DW-1:0]  o_m_axis_act_tdata,
    output wire                o_m_axis_act_tvalid,
    output wire                o_m_axis_act_tlast,
    input  wire                i_m_axis_act_tready,

    // AXI4-Stream Slave <- Accelerator Egress Channel
    input  wire [AXIL_DW-1:0]  i_s_axis_out_tdata,
    input  wire                i_s_axis_out_tvalid,
    input  wire                i_s_axis_out_tlast,
    output wire                o_s_axis_out_tready
);

    localparam [1:0]          RESP_OKAY   = 2'b00;
    localparam [1:0]          RESP_SLVERR = 2'b10;
    localparam [AXIL_DW-1:0]  TRAP_RDATA  = 32'hDEAD_BEEF;

    localparam [5:0] ADDR_WDATA      = 6'h00;
    localparam [5:0] ADDR_ADATA      = 6'h04;
    localparam [5:0] ADDR_RDATA      = 6'h08;
    localparam [5:0] ADDR_PIO_STATUS = 6'h0C;
    localparam [5:0] ADDR_BEATS      = 6'h10;
    localparam [5:0] ADDR_WDATA_BIAS = 6'h14;
    localparam [5:0] ADDR_ADATA_LAST = 6'h18;

    // ------------------------------------------------------------------------
    // Rule R13: Decoupled AW/W Write Collector
    // ------------------------------------------------------------------------
    reg                r_aw_seen;
    reg                r_sel_wdata;
    reg                r_sel_wdata_bias;
    reg                r_sel_adata;
    reg                r_sel_adata_last;
    reg                r_w_seen;
    reg  [AXIL_DW-1:0] r_wdata;
    reg                r_bvalid;
    reg  [1:0]         r_bresp;

    reg                r_rvalid;
    reg                r_rdata_req;
    reg  [AXIL_DW-1:0] r_rdata;
    reg  [1:0]         r_rresp;
    reg  [15:0]        r_beats_cnt;

    wire               w_aw_hs;
    wire               w_w_hs;
    wire               w_wr_commit;
    wire [AXIL_DW-1:0] w_wr_data_eff;
    wire               w_sel_wdata;
    wire               w_sel_wdata_bias;
    wire               w_sel_adata;
    wire               w_sel_adata_last;
    wire               w_wr_slverr;

    wire               w_ar_hs;
    wire               w_sel_rdata_rd;
    wire               w_out_pop;

    // Sink unused inputs cleanly for zero lint warnings
    wire               w_unused_sink;
    assign w_unused_sink = (&i_s_axil_wstrb) ^ i_s_axis_out_tlast
                         ^ (^i_s_axil_awaddr[1:0]) ^ (^i_s_axil_araddr[1:0]);

    assign o_s_axil_awready = ~r_aw_seen & ~r_bvalid;
    assign o_s_axil_wready  = ~r_w_seen  & ~r_bvalid;
    assign w_aw_hs          = i_s_axil_awvalid & o_s_axil_awready;
    assign w_w_hs           = i_s_axil_wvalid  & o_s_axil_wready;
    // Invariant: r_aw_seen & r_w_seen can only both be 1 when r_bvalid == 0,
    // so removing & ~r_bvalid cuts r_bvalid completely off u_accel FIFO CE!
    assign w_wr_commit      = r_aw_seen & r_w_seen;

    assign w_wr_data_eff    = r_wdata;

    // Errata E3 explicit write decode (pre-decoded on w_aw_hs -> 1 LUT to FIFO!)
    assign w_sel_wdata      = w_wr_commit & r_sel_wdata;
    assign w_sel_wdata_bias = w_wr_commit & r_sel_wdata_bias;
    assign w_sel_adata      = w_wr_commit & r_sel_adata;
    assign w_sel_adata_last = w_wr_commit & r_sel_adata_last;

    // Rule R14: ARM IHI0051 valid qualification (valid only if target tready==1)
    assign o_m_axis_w_tdata    = w_wr_data_eff;
    assign o_m_axis_w_tvalid   = (w_sel_wdata | w_sel_wdata_bias) & i_m_axis_w_tready;
    assign o_m_axis_w_tuser    = w_sel_wdata_bias;
    assign o_m_axis_w_tlast    = 1'b0;

    assign o_m_axis_act_tdata  = w_wr_data_eff;
    assign o_m_axis_act_tvalid = (w_sel_adata | w_sel_adata_last) & i_m_axis_act_tready;
    assign o_m_axis_act_tlast  = w_sel_adata_last;

    // SLVERR if targeting a stream that is not ready; OKAY for reserved/RO offsets
    assign w_wr_slverr = ((w_sel_wdata | w_sel_wdata_bias) & ~i_m_axis_w_tready)
                       | ((w_sel_adata | w_sel_adata_last) & ~i_m_axis_act_tready);

    // Read path: 1-cycle registered RDATA pop cuts decoder -> u_axis_master!
    assign o_s_axil_arready    = ~r_rvalid & ~r_rdata_req;
    assign w_ar_hs             = i_s_axil_arvalid & o_s_axil_arready;
    assign w_sel_rdata_rd      = w_ar_hs & (i_s_axil_araddr[5:2] == ADDR_RDATA[5:2]);
    assign o_s_axis_out_tready = r_rdata_req & i_s_axis_out_tvalid;
    assign w_out_pop           = o_s_axis_out_tready;

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_aw_seen        <= 1'b0;
            r_sel_wdata      <= 1'b0;
            r_sel_wdata_bias <= 1'b0;
            r_sel_adata      <= 1'b0;
            r_sel_adata_last <= 1'b0;
            r_w_seen         <= 1'b0;
            r_wdata          <= {AXIL_DW{1'b0}};
            r_bvalid         <= 1'b0;
            r_bresp          <= RESP_OKAY;
            r_rvalid         <= 1'b0;
            r_rdata_req      <= 1'b0;
            r_rdata          <= {AXIL_DW{1'b0}};
            r_rresp          <= RESP_OKAY;
            r_beats_cnt      <= 16'd0;
        end else begin
            // Write response handshake
            if (r_bvalid && i_s_axil_bready) begin
                r_bvalid <= 1'b0;
            end

            // Capture W payload directly on w_w_hs (mutually exclusive with w_wr_commit)
            if (w_w_hs) begin
                r_wdata <= i_s_axil_wdata;
            end

            // Rule R13: commit write when both AW and W have arrived
            if (w_wr_commit) begin
                r_aw_seen <= 1'b0;
                r_w_seen  <= 1'b0;
                r_bvalid  <= 1'b1;
                r_bresp   <= w_wr_slverr ? RESP_SLVERR : RESP_OKAY;
            end else begin
                if (w_aw_hs) begin
                    r_aw_seen        <= 1'b1;
                    r_sel_wdata      <= (i_s_axil_awaddr[5:2] == ADDR_WDATA[5:2]);
                    r_sel_wdata_bias <= (i_s_axil_awaddr[5:2] == ADDR_WDATA_BIAS[5:2]);
                    r_sel_adata      <= (i_s_axil_awaddr[5:2] == ADDR_ADATA[5:2]);
                    r_sel_adata_last <= (i_s_axil_awaddr[5:2] == ADDR_ADATA_LAST[5:2]);
                end
                if (w_w_hs) begin
                    r_w_seen <= 1'b1;
                end
            end

            // Result beat counter
            if (w_out_pop) begin
                r_beats_cnt <= r_beats_cnt + 16'd1;
            end

            // Read channel (registered 1-cycle RDATA pop cuts decoder -> accel path!)
            if (r_rdata_req) begin
                r_rdata_req <= 1'b0;
                r_rvalid    <= 1'b1;
                if (i_s_axis_out_tvalid) begin
                    r_rdata <= i_s_axis_out_tdata;
                    r_rresp <= RESP_OKAY;
                end else begin
                    r_rdata <= TRAP_RDATA;
                    r_rresp <= RESP_SLVERR;
                end
            end else if (r_rvalid && i_s_axil_rready) begin
                r_rvalid <= 1'b0;
            end else if (w_ar_hs) begin
                if (w_sel_rdata_rd) begin
                    r_rdata_req <= 1'b1;
                end else begin
                    r_rvalid <= 1'b1;
                    case (i_s_axil_araddr[5:2])
                        ADDR_PIO_STATUS[5:2]: begin
                            r_rdata <= {29'd0, i_s_axis_out_tvalid, i_m_axis_act_tready, i_m_axis_w_tready};
                            r_rresp <= RESP_OKAY;
                        end
                        ADDR_BEATS[5:2]: begin
                            r_rdata <= {16'd0, r_beats_cnt};
                            r_rresp <= RESP_OKAY;
                        end
                        default: begin
                            r_rdata <= 32'd0;
                            r_rresp <= RESP_OKAY;
                        end
                    endcase
                end
            end
        end
    end

    assign o_s_axil_bvalid = r_bvalid;
    assign o_s_axil_bresp  = r_bresp;
    assign o_s_axil_rvalid = r_rvalid;
    assign o_s_axil_rdata  = r_rdata;
    assign o_s_axil_rresp  = r_rresp;

endmodule

`default_nettype wire
