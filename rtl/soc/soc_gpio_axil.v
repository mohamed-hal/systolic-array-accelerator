// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_gpio_axil
// Author       : Team Spec2Signoff (Stage 2 Board I/O Peripheral)
// Created      : 2026-12-18
// Description  : AXI4-Lite GPIO + 50 MHz Free-Running Cycle Timer at 0x4004_0000.
//                Drives Tang Primer 25K PMOD-LEDx8 and onboard READY/DONE LEDs,
//                and reads synchronized PMOD-BTN 4+4 + Dock S2 push-button.
//
// Register Map (AXIL_AW = 6):
//   0x00 GPIO_LED   (R/W) : [7:0] PMOD-LEDx8 (active-high), [8] led_ready, [9] led_done
//   0x04 GPIO_BTN   (R)   : [3:0] PMOD BTN0..3 (active-high), [7:4] PMOD SW0..3, [8] Dock S2
//   0x08 SYS_TIMER  (R)   : 32-bit free-running 50 MHz cycle counter
//   0x0C SCRATCH    (R/W) : 32-bit general-purpose debug/status register (checked by TB!)
//
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module soc_gpio_axil #(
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

    // Board Inputs (active-high after pin polarity conditioning at board top)
    input  wire [8:0]          i_btn_raw,

    // Board Outputs
    output wire [7:0]          o_pmod_led,
    output wire                o_led_ready,
    output wire                o_led_done,
    output wire [31:0]         o_scratch
);

    localparam [1:0] RESP_OKAY = 2'b00;

    reg                r_aw_seen;
    reg  [3:0]         r_awidx;
    reg                r_w_seen;
    reg  [AXIL_DW-1:0] r_wdata;
    reg                r_bvalid;
    reg                r_rvalid;
    reg  [AXIL_DW-1:0] r_rdata;

    reg  [9:0]         r_led;
    reg  [31:0]        r_timer;
    reg  [31:0]        r_scratch;
    reg  [8:0]         r_btn_s1;
    reg  [8:0]         r_btn_s2;

    wire               w_aw_hs;
    wire               w_w_hs;
    wire               w_wr_commit;
    wire [3:0]         w_wr_idx_eff;
    wire [AXIL_DW-1:0] w_wr_data_eff;
    wire               w_ar_hs;

    wire w_unused_sink;
    assign w_unused_sink = (&i_s_axil_wstrb) ^ (^i_s_axil_awaddr[1:0]) ^ (^i_s_axil_araddr[1:0]);

    assign o_s_axil_awready = ~r_aw_seen & ~r_bvalid;
    assign o_s_axil_wready  = ~r_w_seen  & ~r_bvalid;
    assign w_aw_hs          = i_s_axil_awvalid & o_s_axil_awready;
    assign w_w_hs           = i_s_axil_wvalid  & o_s_axil_wready;
    assign w_wr_commit      = (r_aw_seen | w_aw_hs) & (r_w_seen | w_w_hs);
    assign w_wr_idx_eff     = r_aw_seen ? r_awidx : i_s_axil_awaddr[5:2];
    assign w_wr_data_eff    = r_w_seen  ? r_wdata : i_s_axil_wdata;
    assign o_s_axil_arready = ~r_rvalid;
    assign w_ar_hs          = i_s_axil_arvalid & o_s_axil_arready;

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_aw_seen <= 1'b0;
            r_awidx   <= 4'd0;
            r_w_seen  <= 1'b0;
            r_wdata   <= {AXIL_DW{1'b0}};
            r_bvalid  <= 1'b0;
            r_rvalid  <= 1'b0;
            r_rdata   <= {AXIL_DW{1'b0}};
            r_led     <= 10'd0;
            r_timer   <= 32'd0;
            r_scratch <= 32'd0;
            r_btn_s1  <= 9'd0;
            r_btn_s2  <= 9'd0;
        end else begin
            r_timer  <= r_timer + 32'd1;
            r_btn_s1 <= i_btn_raw;
            r_btn_s2 <= r_btn_s1;

            if (r_bvalid && i_s_axil_bready) begin
                r_bvalid <= 1'b0;
            end
            if (w_wr_commit) begin
                r_aw_seen <= 1'b0;
                r_w_seen  <= 1'b0;
                r_bvalid  <= 1'b1;
                case (w_wr_idx_eff)
                    4'h0: r_led     <= w_wr_data_eff[9:0];
                    4'h3: r_scratch <= w_wr_data_eff;
                    default: ;
                endcase
            end else begin
                if (w_aw_hs) begin
                    r_aw_seen <= 1'b1;
                    r_awidx   <= i_s_axil_awaddr[5:2];
                end
                if (w_w_hs) begin
                    r_w_seen <= 1'b1;
                    r_wdata  <= i_s_axil_wdata;
                end
            end

            if (r_rvalid && i_s_axil_rready) begin
                r_rvalid <= 1'b0;
            end else if (w_ar_hs) begin
                r_rvalid <= 1'b1;
                case (i_s_axil_araddr[5:2])
                    4'h0: r_rdata <= {22'd0, r_led};
                    4'h1: r_rdata <= {23'd0, r_btn_s2};
                    4'h2: r_rdata <= r_timer;
                    4'h3: r_rdata <= r_scratch;
                    default: r_rdata <= 32'd0;
                endcase
            end
        end
    end

    assign o_s_axil_bvalid = r_bvalid;
    assign o_s_axil_bresp  = RESP_OKAY;
    assign o_s_axil_rvalid = r_rvalid;
    assign o_s_axil_rdata  = r_rdata;
    assign o_s_axil_rresp  = RESP_OKAY;

    assign o_pmod_led      = r_led[7:0];
    assign o_led_ready     = r_led[8];
    assign o_led_done      = r_led[9];
    assign o_scratch       = r_scratch;

endmodule

`default_nettype wire
