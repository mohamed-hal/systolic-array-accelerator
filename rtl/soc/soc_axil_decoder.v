// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_axil_decoder
// Author       : Team Spec2Signoff (Stage 2 & Stage 3 SoC Integration)
// Created      : 2026-12-18
// Description  : 1-to-8 AXI4-Lite Address Decoder with FULL Registered Forward
//                (AW/W/AR) AND Reverse (B/R) Register Slices (§6.2).
//                Isolates CPU master timing 100% from all 8 slaves (0 comb
//                paths between CPU and any slave!) for >200 MHz Full-SoC Fmax.
//
// Slave Select Map (addr[31:16]):
//   0 : 16'h4000 -> systolic_accelerator_top (Stage 1 M12)
//   1 : 16'h4001 -> axi_lite_spi_master #0   (Stage 1 M16, LCD SPI)
//   2 : 16'h4002 -> soc_stream_pio           (Stage 2 CPU-to-Stream PIO)
//   3 : 16'h4003 -> soc_stream_dma           (Stage 3 LUT-Only Stream DMA)
//   4 : 16'h4004 -> soc_gpio_axil            (Board LEDs / Buttons / Timer)
//   5 : 16'h4005 -> axi_lite_spi_master #1   (Stage 2 Dual-SPI #2, TF Card)
//   6 : 16'h8000 -> soc_bram_axil            (32 KB Unified ITCM/DTCM)
//   7 : default  -> soc_axil_default_slave   (0x0000_xxxx Trap + Unmapped -> SLVERR)
//
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_axil_decoder #(
    parameter integer NUM_SLAVES = 8
) (
    input  wire                     i_clk,
    input  wire                     i_rst_n,

    // Master Interface (from RV32I CPU)
    input  wire [31:0]              i_m_awaddr,
    input  wire                     i_m_awvalid,
    output wire                     o_m_awready,
    input  wire [31:0]              i_m_wdata,
    input  wire [3:0]               i_m_wstrb,
    input  wire                     i_m_wvalid,
    output wire                     o_m_wready,
    output wire [1:0]               o_m_bresp,
    output wire                     o_m_bvalid,
    input  wire                     i_m_bready,
    input  wire [31:0]              i_m_araddr,
    input  wire                     i_m_arvalid,
    output wire                     o_m_arready,
    output wire [31:0]              o_m_rdata,
    output wire [1:0]               o_m_rresp,
    output wire                     o_m_rvalid,
    input  wire                     i_m_rready,

    // Registered Broadcasted Address/Data to Slaves
    output wire [31:0]              o_s_awaddr,
    output wire [31:0]              o_s_wdata,
    output wire [3:0]               o_s_wstrb,
    output wire [31:0]              o_s_araddr,

    // Per-Slave Handshake & Response Buses (100% registered forward valid!)
    output wire [NUM_SLAVES-1:0]    o_s_awvalid,
    input  wire [NUM_SLAVES-1:0]    i_s_awready,
    output wire [NUM_SLAVES-1:0]    o_s_wvalid,
    input  wire [NUM_SLAVES-1:0]    i_s_wready,
    input  wire [NUM_SLAVES-1:0]    i_s_bvalid,
    input  wire [NUM_SLAVES*2-1:0]  i_s_bresp,
    output wire [NUM_SLAVES-1:0]    o_s_bready,

    output wire [NUM_SLAVES-1:0]    o_s_arvalid,
    input  wire [NUM_SLAVES-1:0]    i_s_arready,
    input  wire [NUM_SLAVES-1:0]    i_s_rvalid,
    input  wire [NUM_SLAVES*32-1:0] i_s_rdata,
    input  wire [NUM_SLAVES*2-1:0]  i_s_rresp,
    output wire [NUM_SLAVES-1:0]    o_s_rready
);

    localparam [2:0] SLV_ACCEL   = 3'd0;
    localparam [2:0] SLV_SPI0    = 3'd1;
    localparam [2:0] SLV_PIO     = 3'd2;
    localparam [2:0] SLV_DMA     = 3'd3;
    localparam [2:0] SLV_GPIO    = 3'd4;
    localparam [2:0] SLV_SPI1    = 3'd5;
    localparam [2:0] SLV_BRAM    = 3'd6;
    localparam [2:0] SLV_DEFAULT = 3'd7;

    // ------------------------------------------------------------------------
    // Combinational Address Decode (addr[31:16]) -> Registered Immediately!
    // ------------------------------------------------------------------------
    function [2:0] f_decode_addr;
        input [15:0] hi;
        begin
            case (hi)
                16'h4000: f_decode_addr = SLV_ACCEL;
                16'h4001: f_decode_addr = SLV_SPI0;
                16'h4002: f_decode_addr = SLV_PIO;
                16'h4003: f_decode_addr = SLV_DMA;
                16'h4004: f_decode_addr = SLV_GPIO;
                16'h4005: f_decode_addr = SLV_SPI1;
                16'h8000: f_decode_addr = SLV_BRAM;
                default:  f_decode_addr = SLV_DEFAULT;
            endcase
        end
    endfunction

    // Direct 1-hot decode (cuts binary->1-hot LUT layer off AW/AR launch!)
    function [NUM_SLAVES-1:0] f_decode_oh;
        input [15:0] hi;
        begin
            case (hi)
                16'h4000: f_decode_oh = 8'b0000_0001;
                16'h4001: f_decode_oh = 8'b0000_0010;
                16'h4002: f_decode_oh = 8'b0000_0100;
                16'h4003: f_decode_oh = 8'b0000_1000;
                16'h4004: f_decode_oh = 8'b0001_0000;
                16'h4005: f_decode_oh = 8'b0010_0000;
                16'h8000: f_decode_oh = 8'b0100_0000;
                default:  f_decode_oh = 8'b1000_0000;
            endcase
        end
    endfunction

    wire [2:0]            w_aw_sel_comb;
    wire [2:0]            w_ar_sel_comb;
    wire [NUM_SLAVES-1:0] w_aw_oh_comb;
    wire [NUM_SLAVES-1:0] w_ar_oh_comb;
    assign w_aw_sel_comb = f_decode_addr(i_m_awaddr[31:16]);
    assign w_ar_sel_comb = f_decode_addr(i_m_araddr[31:16]);
    assign w_aw_oh_comb  = f_decode_oh(i_m_awaddr[31:16]);
    assign w_ar_oh_comb  = f_decode_oh(i_m_araddr[31:16]);

    // ------------------------------------------------------------------------
    // Write Channel: Full Forward Register Slice + Registered B Response Slice
    // ------------------------------------------------------------------------
    reg                  r_aw_cap;
    reg                  r_w_cap;
    (* syn_maxfan = 16 *) reg                  r_wr_busy;
    reg  [2:0]           r_wr_sel;
    reg  [NUM_SLAVES-1:0] r_wr_oh;
    reg  [15:0]          r_s_awaddr;
    reg  [31:0]          r_s_wdata;
    reg  [3:0]           r_s_wstrb;
    reg  [NUM_SLAVES-1:0] r_s_awvalid;
    reg  [NUM_SLAVES-1:0] r_s_wvalid;
    reg                  r_m_bvalid;
    reg  [1:0]           r_m_bresp;

    wire       w_aw_hs;
    wire       w_w_hs;
    wire       w_wr_launch;
    wire [NUM_SLAVES-1:0] w_wr_oh_new;
    wire       w_slv_b_cap;
    wire       w_m_b_hs;

    // 100% FF-driven master ready (ZERO comb path from slaves back to CPU!)
    assign o_m_awready = ~r_wr_busy & ~r_aw_cap;
    assign o_m_wready  = ~r_wr_busy & ~r_w_cap;
    assign w_aw_hs     = i_m_awvalid & o_m_awready;
    assign w_w_hs      = i_m_wvalid  & o_m_wready;
    assign w_wr_launch = (r_aw_cap | w_aw_hs) & (r_w_cap | w_w_hs);
    assign w_wr_oh_new = r_aw_cap ? r_wr_oh : w_aw_oh_comb;

    assign o_s_awaddr  = {16'd0, r_s_awaddr};
    assign o_s_wdata   = r_s_wdata;
    assign o_s_wstrb   = r_s_wstrb;
    assign o_s_awvalid = r_s_awvalid;
    assign o_s_wvalid  = r_s_wvalid;

    assign w_slv_b_cap = r_wr_busy & ~r_m_bvalid & i_s_bvalid[r_wr_sel];
    assign o_m_bvalid  = r_m_bvalid;
    assign o_m_bresp   = r_m_bresp;
    assign w_m_b_hs    = r_m_bvalid & i_m_bready;

    // ------------------------------------------------------------------------
    // Read Channel: Full Forward Register Slice + Registered R Response Slice
    // ------------------------------------------------------------------------
    (* syn_maxfan = 16 *) reg                  r_rd_busy;
    (* syn_maxfan = 16 *) reg  [2:0]           r_rd_sel;
    reg  [15:0]          r_s_araddr;
    reg  [NUM_SLAVES-1:0] r_s_arvalid;
    reg                  r_m_rvalid;
    reg  [31:0]          r_m_rdata;
    reg  [1:0]           r_m_rresp;

    wire                 w_ar_hs;
    wire                 w_slv_r_cap;
    wire                 w_m_r_hs;

    // 100% FF-driven master ready (ZERO comb path from slaves back to CPU!)
    assign o_m_arready = ~r_rd_busy;
    assign w_ar_hs     = i_m_arvalid & o_m_arready;

    assign o_s_araddr  = {16'd0, r_s_araddr};
    assign o_s_arvalid = r_s_arvalid;

    assign w_slv_r_cap = r_rd_busy & ~r_m_rvalid & i_s_rvalid[r_rd_sel];
    assign o_m_rvalid  = r_m_rvalid;
    assign o_m_rdata   = r_m_rdata;
    assign o_m_rresp   = r_m_rresp;
    assign w_m_r_hs    = r_m_rvalid & i_m_rready;

    // Per-slave response ready (1-hot registered select)
    genvar s;
    generate
        for (s = 0; s < NUM_SLAVES; s = s + 1) begin : gen_slv
            assign o_s_bready[s] = r_wr_busy & ~r_m_bvalid & r_wr_oh[s];
            assign o_s_rready[s] = r_rd_busy & ~r_m_rvalid & (r_rd_sel == s[2:0]);
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Sequential State Update
    // ------------------------------------------------------------------------
    integer idx;

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_aw_cap    <= 1'b0;
            r_w_cap     <= 1'b0;
            r_wr_busy   <= 1'b0;
            r_wr_sel    <= SLV_DEFAULT;
            r_wr_oh     <= 8'b1000_0000;
            r_s_awaddr  <= 16'd0;
            r_s_wdata   <= 32'd0;
            r_s_wstrb   <= 4'd0;
            r_s_awvalid <= {NUM_SLAVES{1'b0}};
            r_s_wvalid  <= {NUM_SLAVES{1'b0}};
            r_m_bvalid  <= 1'b0;
            r_m_bresp   <= 2'b00;

            r_rd_busy   <= 1'b0;
            r_rd_sel    <= SLV_DEFAULT;
            r_s_araddr  <= 16'd0;
            r_s_arvalid <= {NUM_SLAVES{1'b0}};
            r_m_rvalid  <= 1'b0;
            r_m_rdata   <= 32'd0;
            r_m_rresp   <= 2'b00;
        end else begin
            // Write forward capture & launch
            if (w_aw_hs) begin
                r_s_awaddr <= i_m_awaddr[15:0];
                r_wr_sel   <= w_aw_sel_comb;
                r_wr_oh    <= w_aw_oh_comb;
            end
            if (w_w_hs) begin
                r_s_wdata <= i_m_wdata;
                r_s_wstrb <= i_m_wstrb;
            end

            if (w_wr_launch) begin
                r_aw_cap    <= 1'b0;
                r_w_cap     <= 1'b0;
                r_wr_busy   <= 1'b1;
                r_s_awvalid <= w_wr_oh_new;
                r_s_wvalid  <= w_wr_oh_new;
            end else begin
                if (w_aw_hs) r_aw_cap <= 1'b1;
                if (w_w_hs)  r_w_cap  <= 1'b1;
                for (idx = 0; idx < NUM_SLAVES; idx = idx + 1) begin
                    if (r_s_awvalid[idx] && i_s_awready[idx]) begin
                        r_s_awvalid[idx] <= 1'b0;
                    end
                    if (r_s_wvalid[idx] && i_s_wready[idx]) begin
                        r_s_wvalid[idx] <= 1'b0;
                    end
                end
            end

            // Write response slice
            if (w_m_b_hs) begin
                r_m_bvalid <= 1'b0;
                r_wr_busy  <= 1'b0;
            end else if (w_slv_b_cap) begin
                r_m_bvalid <= 1'b1;
                r_m_bresp  <= i_s_bresp[r_wr_sel*2 +: 2];
            end

            // Read forward capture & launch
            if (w_ar_hs) begin
                r_rd_busy   <= 1'b1;
                r_rd_sel    <= w_ar_sel_comb;
                r_s_araddr  <= i_m_araddr[15:0];
                r_s_arvalid <= w_ar_oh_comb;
            end else begin
                for (idx = 0; idx < NUM_SLAVES; idx = idx + 1) begin
                    if (r_s_arvalid[idx] && i_s_arready[idx]) begin
                        r_s_arvalid[idx] <= 1'b0;
                    end
                end
            end

            // Read response slice
            if (w_m_r_hs) begin
                r_m_rvalid <= 1'b0;
                r_rd_busy  <= 1'b0;
            end else if (w_slv_r_cap) begin
                r_m_rvalid <= 1'b1;
                r_m_rdata  <= i_s_rdata[r_rd_sel*32 +: 32];
                r_m_rresp  <= i_s_rresp[r_rd_sel*2  +: 2];
            end
        end
    end

endmodule

`default_nettype wire
