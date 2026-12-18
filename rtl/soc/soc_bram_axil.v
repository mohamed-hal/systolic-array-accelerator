// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_bram_axil
// Author       : Team Spec2Signoff (Stage 2 & Stage 3 SoC Integration)
// Created      : 2026-12-18
// Description  : Unified 32 KB ITCM/DTCM (0x8000_0000 - 0x8000_7FFF, 8192x32)
//                with byte-write AXI4-Lite Port A (for picorv32_axi) and
//                synchronous 32-bit True Dual-Port Port B (for Stage 3 DMA).
//                Implemented as 4 independent 8-bit x 8192 byte lanes so Gowin
//                Synthesis infers exact 16 x 18 Kb True Dual-Port BSRAMs with
//                zero LUT RAM and zero byte-enable ambiguity.
//                Returns SLVERR + 0xDEAD_BEEF whenever addr[15] == 1 (>= 32 KB).
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_bram_axil #(
    parameter integer MEM_WORDS    = 8192,
    parameter integer ADDR_W       = 13,
    parameter         INIT_FILE_B0 = "",
    parameter         INIT_FILE_B1 = "",
    parameter         INIT_FILE_B2 = "",
    parameter         INIT_FILE_B3 = ""
) (
    input  wire              i_clk,
    input  wire              i_rst_n,

    // Port A: AXI4-Lite Slave (CPU ITCM/DTCM, addr[15:0] inside 0x8000_xxxx)
    input  wire [15:0]       i_s_axil_awaddr,
    input  wire              i_s_axil_awvalid,
    output wire              o_s_axil_awready,
    input  wire [31:0]       i_s_axil_wdata,
    input  wire [3:0]        i_s_axil_wstrb,
    input  wire              i_s_axil_wvalid,
    output wire              o_s_axil_wready,
    output wire [1:0]        o_s_axil_bresp,
    output wire              o_s_axil_bvalid,
    input  wire              i_s_axil_bready,
    input  wire [15:0]       i_s_axil_araddr,
    input  wire              i_s_axil_arvalid,
    output wire              o_s_axil_arready,
    output wire [31:0]       o_s_axil_rdata,
    output wire [1:0]        o_s_axil_rresp,
    output wire              o_s_axil_rvalid,
    input  wire              i_s_axil_rready,

    // Port B: Synchronous 32-bit Native Port (Stage 3 LUT-Only Stream DMA)
    input  wire              i_b_en,
    input  wire              i_b_we,
    input  wire [ADDR_W-1:0] i_b_word_addr,
    input  wire [31:0]       i_b_wdata,
    output wire [31:0]       o_b_rdata
);

    localparam [1:0]  RESP_OKAY   = 2'b00;
    localparam [1:0]  RESP_SLVERR = 2'b10;
    localparam [31:0] TRAP_RDATA  = 32'hDEAD_BEEF;

    // ------------------------------------------------------------------------
    // 4 x 8-bit x 8192 Byte-Lane True Dual-Port BSRAM Arrays (16 x 18 Kb BSRAM)
    // ------------------------------------------------------------------------
    reg [7:0] r_mem_b0 [0:MEM_WORDS-1];
    reg [7:0] r_mem_b1 [0:MEM_WORDS-1];
    reg [7:0] r_mem_b2 [0:MEM_WORDS-1];
    reg [7:0] r_mem_b3 [0:MEM_WORDS-1];

    initial begin
        if (INIT_FILE_B0 != "") $readmemh(INIT_FILE_B0, r_mem_b0);
        if (INIT_FILE_B1 != "") $readmemh(INIT_FILE_B1, r_mem_b1);
        if (INIT_FILE_B2 != "") $readmemh(INIT_FILE_B2, r_mem_b2);
        if (INIT_FILE_B3 != "") $readmemh(INIT_FILE_B3, r_mem_b3);
    end

    // ------------------------------------------------------------------------
    // AXI4-Lite Port A Control (Decoupled AW/W, 1-Cycle Sync BSRAM Read)
    // ------------------------------------------------------------------------
    reg        r_aw_seen;
    reg [15:0] r_awaddr;
    reg        r_w_seen;
    reg [31:0] r_wdata;
    reg [3:0]  r_wstrb;
    reg        r_bvalid;
    reg [1:0]  r_bresp;

    reg        r_rd_s1;
    reg [1:0]  r_rresp_s1;
    reg        r_rd_oob_s1;
    reg        r_rvalid;
    reg [1:0]  r_rresp;
    reg        r_rd_oob;

    wire        w_aw_hs;
    wire        w_w_hs;
    wire        w_wr_commit;
    wire [15:0] w_wr_addr_eff;
    wire [31:0] w_wr_data_eff;
    wire [3:0]  w_wr_strb_eff;
    wire        w_wr_in_range;

    wire        w_ar_hs;
    wire        w_rd_in_range;
    wire        w_port_a_we;
    wire [ADDR_W-1:0] w_port_a_addr;

    reg [7:0]   r_a_q0;
    reg [7:0]   r_a_q1;
    reg [7:0]   r_a_q2;
    reg [7:0]   r_a_q3;
    reg [7:0]   r_a_q0_d;
    reg [7:0]   r_a_q1_d;
    reg [7:0]   r_a_q2_d;
    reg [7:0]   r_a_q3_d;

    reg [7:0]   r_b_q0;
    reg [7:0]   r_b_q1;
    reg [7:0]   r_b_q2;
    reg [7:0]   r_b_q3;
    reg [7:0]   r_b_q0_d;
    reg [7:0]   r_b_q1_d;
    reg [7:0]   r_b_q2_d;
    reg [7:0]   r_b_q3_d;
    reg         r_b_rd_d1;

    // Stall AR if a write is committing or a pipelined read is in flight
    assign o_s_axil_awready = ~r_aw_seen & ~r_bvalid;
    assign o_s_axil_wready  = ~r_w_seen  & ~r_bvalid;
    assign w_aw_hs          = i_s_axil_awvalid & o_s_axil_awready;
    assign w_w_hs           = i_s_axil_wvalid  & o_s_axil_wready;
    assign w_wr_commit      = (r_aw_seen | w_aw_hs) & (r_w_seen | w_w_hs);

    assign o_s_axil_arready = ~r_rd_s1 & ~r_rvalid & ~w_wr_commit;
    assign w_ar_hs          = i_s_axil_arvalid & o_s_axil_arready;

    assign w_wr_addr_eff    = r_aw_seen ? r_awaddr : i_s_axil_awaddr;
    assign w_wr_data_eff    = r_w_seen  ? r_wdata  : i_s_axil_wdata;
    assign w_wr_strb_eff    = r_w_seen  ? r_wstrb  : i_s_axil_wstrb;
    assign w_wr_in_range    = ~w_wr_addr_eff[15];
    assign w_rd_in_range    = ~i_s_axil_araddr[15];

    assign w_port_a_we      = w_wr_commit & w_wr_in_range;
    assign w_port_a_addr    = w_wr_commit ? w_wr_addr_eff[ADDR_W+1:2]
                                          : i_s_axil_araddr[ADDR_W+1:2];

    // ------------------------------------------------------------------------
    // True Dual-Port Byte-Lane BSRAM Inference (Port A = CPU, Port B = DMA)
    // Exact Gowin GW5A DPB WRITE_MODE = 2'b00 (Normal Mode) template
    // ------------------------------------------------------------------------
    wire w_a_ce;
    assign w_a_ce = w_port_a_we | (w_ar_hs & w_rd_in_range);

    always @(posedge i_clk) begin
        if (w_a_ce) begin
            if (w_port_a_we && w_wr_strb_eff[0]) begin
                r_mem_b0[w_port_a_addr] <= w_wr_data_eff[7:0];
            end else begin
                r_a_q0 <= r_mem_b0[w_port_a_addr];
            end
        end
    end

    always @(posedge i_clk) begin
        if (w_a_ce) begin
            if (w_port_a_we && w_wr_strb_eff[1]) begin
                r_mem_b1[w_port_a_addr] <= w_wr_data_eff[15:8];
            end else begin
                r_a_q1 <= r_mem_b1[w_port_a_addr];
            end
        end
    end

    always @(posedge i_clk) begin
        if (w_a_ce) begin
            if (w_port_a_we && w_wr_strb_eff[2]) begin
                r_mem_b2[w_port_a_addr] <= w_wr_data_eff[23:16];
            end else begin
                r_a_q2 <= r_mem_b2[w_port_a_addr];
            end
        end
    end

    always @(posedge i_clk) begin
        if (w_a_ce) begin
            if (w_port_a_we && w_wr_strb_eff[3]) begin
                r_mem_b3[w_port_a_addr] <= w_wr_data_eff[31:24];
            end else begin
                r_a_q3 <= r_mem_b3[w_port_a_addr];
            end
        end
    end

    // Port B (DMA synchronous 32-bit read/write, WRITE_MODE = 2'b00 Normal)
    always @(posedge i_clk) begin
        if (i_b_en) begin
            if (i_b_we) begin
                r_mem_b0[i_b_word_addr] <= i_b_wdata[7:0];
            end else begin
                r_b_q0 <= r_mem_b0[i_b_word_addr];
            end
        end
    end

    always @(posedge i_clk) begin
        if (i_b_en) begin
            if (i_b_we) begin
                r_mem_b1[i_b_word_addr] <= i_b_wdata[15:8];
            end else begin
                r_b_q1 <= r_mem_b1[i_b_word_addr];
            end
        end
    end

    always @(posedge i_clk) begin
        if (i_b_en) begin
            if (i_b_we) begin
                r_mem_b2[i_b_word_addr] <= i_b_wdata[23:16];
            end else begin
                r_b_q2 <= r_mem_b2[i_b_word_addr];
            end
        end
    end

    always @(posedge i_clk) begin
        if (i_b_en) begin
            if (i_b_we) begin
                r_mem_b3[i_b_word_addr] <= i_b_wdata[31:24];
            end else begin
                r_b_q3 <= r_mem_b3[i_b_word_addr];
            end
        end
    end

    // Internal DPB OREG pipeline stages (READ_MODE0/1 = 1'b1 -> 339.8 MHz on GW5A!)
    // Both OCEA (r_rd_s1) and OCEB (r_b_rd_d1) are strictly read-gated -> zero idle OREG power!
    always @(posedge i_clk) begin
        if (r_rd_s1) begin
            r_a_q0_d <= r_a_q0;
            r_a_q1_d <= r_a_q1;
            r_a_q2_d <= r_a_q2;
            r_a_q3_d <= r_a_q3;
        end
        if (r_b_rd_d1) begin
            r_b_q0_d <= r_b_q0;
            r_b_q1_d <= r_b_q1;
            r_b_q2_d <= r_b_q2;
            r_b_q3_d <= r_b_q3;
        end
    end

    assign o_b_rdata = {r_b_q3_d, r_b_q2_d, r_b_q1_d, r_b_q0_d};

    // ------------------------------------------------------------------------
    // AXI4-Lite Handshake Registers
    // ------------------------------------------------------------------------
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_aw_seen   <= 1'b0;
            r_awaddr    <= 16'd0;
            r_w_seen    <= 1'b0;
            r_wdata     <= 32'd0;
            r_wstrb     <= 4'd0;
            r_bvalid    <= 1'b0;
            r_bresp     <= RESP_OKAY;
            r_rd_s1     <= 1'b0;
            r_rresp_s1  <= RESP_OKAY;
            r_rd_oob_s1 <= 1'b0;
            r_rvalid    <= 1'b0;
            r_rresp     <= RESP_OKAY;
            r_rd_oob    <= 1'b0;
            r_b_rd_d1   <= 1'b0;
        end else begin
            // Port B read output-register enable (OCEB power gating across 16 DPBs)
            r_b_rd_d1 <= i_b_en & ~i_b_we;
            // Write response clear
            if (r_bvalid && i_s_axil_bready) begin
                r_bvalid <= 1'b0;
            end

            // Write commit
            if (w_wr_commit) begin
                r_aw_seen <= 1'b0;
                r_w_seen  <= 1'b0;
                r_bvalid  <= 1'b1;
                r_bresp   <= w_wr_in_range ? RESP_OKAY : RESP_SLVERR;
            end else begin
                if (w_aw_hs) begin
                    r_aw_seen <= 1'b1;
                    r_awaddr  <= i_s_axil_awaddr;
                end
                if (w_w_hs) begin
                    r_w_seen <= 1'b1;
                    r_wdata  <= i_s_axil_wdata;
                    r_wstrb  <= i_s_axil_wstrb;
                end
            end

            // Read channel (2-cycle DPB + OREG latency matches r_rd_s1 -> r_rvalid)
            r_rd_s1 <= w_ar_hs;
            if (w_ar_hs) begin
                r_rresp_s1  <= w_rd_in_range ? RESP_OKAY : RESP_SLVERR;
                r_rd_oob_s1 <= ~w_rd_in_range;
            end

            if (r_rvalid && i_s_axil_rready) begin
                r_rvalid <= 1'b0;
            end else if (r_rd_s1) begin
                r_rvalid <= 1'b1;
                r_rresp  <= r_rresp_s1;
                r_rd_oob <= r_rd_oob_s1;
            end
        end
    end

    assign o_s_axil_bvalid = r_bvalid;
    assign o_s_axil_bresp  = r_bresp;
    assign o_s_axil_rvalid = r_rvalid;
    assign o_s_axil_rresp  = r_rresp;
    assign o_s_axil_rdata  = r_rd_oob ? TRAP_RDATA : {r_a_q3_d, r_a_q2_d, r_a_q1_d, r_a_q0_d};

endmodule

`default_nettype wire
