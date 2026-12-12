// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : stage15_rom_demo_top
// Author       : Team Spec2Signoff (Tang Primer 25K Interactive AI Demo)
// Created      : 2026-12-12
// Description  : Self-contained Tang Primer 25K (GW5A-LV25MG121NES, 50 MHz)
//                interactive hardware demo executing TWO real workloads on
//                systolic_accelerator_top (N=4):
//                  1) Golden 4x8x4 (TK=2, Bias+ReLU) bit-exact verification
//                  2) Real 32x32 4-Channel 3x3 Conv2D (ORIG, SOBEL-X, SOBEL-Y,
//                     LAPLACIAN EDGE) stored live into a Dual-Port BSRAM
//                Displays 4 interactive pages on the 0.96" ST7735S IPS LCD
//                (J6, driven via our M16 axi_lite_spi_master IP), controlled
//                by Sipeed Buttons PMOD (J4) + LEDx8 Telemetry Bar (J5).
// Clock Domain : i_clk (50 MHz single clock)
// Reset Type   : Automatic power-on reset + synchronized S1 button (i_btn_rst)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module stage15_rom_demo_top #(
    parameter integer N          = 4,
    parameter integer DATA_W     = 8,
    parameter integer ACC_W      = 32,
    parameter integer SPI_FIFO_D = 8,
    parameter integer SIM_FAST   = 0
) (
    // Clocks and Dock Push-Buttons
    input  wire       i_clk,
    input  wire       i_btn_rst,
    input  wire       i_btn_rerun,

    // PMOD Bottom Slot (J4): Sipeed Buttons PMOD (Active-Low, Pull-Up)
    input  wire [3:0] i_pmod_btn_n,
    input  wire [3:0] i_pmod_alt_n,

    // PMOD Middle Slot (J5): Sipeed PMOD-LEDx8 (Active-Low 8-LED Bar)
    output wire [7:0] o_pmod_led_n,

    // PMOD Top Slot (J6): Sipeed 0.96" ST7735S SPI IPS LCD (via M16 SPI IP)
    output wire       o_lcd_cs_n,
    output wire       o_lcd_mosi,
    output wire       o_lcd_dc,
    output wire       o_lcd_sclk,
    output wire       o_lcd_rst_n,

    // Onboard Tang Primer 25K Core Status LEDs
    output wire       o_led_ready,
    output wire       o_led_done
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer AXIL_AW  = 6;
localparam integer AXIL_DW  = 32;
localparam integer STREAM_W = N * DATA_W;

// Main Dual-Workload Sequencer States
localparam [3:0] ST_GEMM_CFG   = 4'd0;
localparam [3:0] ST_GEMM_RUN   = 4'd1;
localparam [3:0] ST_GEMM_CYC   = 4'd2;
localparam [3:0] ST_GEMM_ACT   = 4'd3;
localparam [3:0] ST_GEMM_CLR   = 4'd4;
localparam [3:0] ST_CONV_CFG   = 4'd5;
localparam [3:0] ST_CONV_RUN   = 4'd6;
localparam [3:0] ST_CONV_CYC   = 4'd7;
localparam [3:0] ST_CONV_ACT   = 4'd8;
localparam [3:0] ST_CONV_CLR   = 4'd9;
localparam [3:0] ST_CALC_UTIL  = 4'd10;
localparam [3:0] ST_HOLD       = 4'd11;

// AXI4-Lite Master Sub-States
localparam [1:0] AXIL_IDLE = 2'd0;
localparam [1:0] AXIL_WR   = 2'd1;
localparam [1:0] AXIL_WR_B = 2'd2;
localparam [1:0] AXIL_RD   = 2'd3;

// Workload 1 (Golden 4x8x4 GEMM) Beat Counts
localparam [3:0] W_BEAT_CNT   = 4'd12;
localparam [3:0] ACT_BEAT_CNT = 4'd8;
localparam [2:0] OUT_BEAT_CNT = 3'd4;

// Workload 2 (32x32 4-Ch 3x3 Conv2D) Tile Count (shortened in SIM_FAST)
localparam [5:0] CONV_LAST_TM  = (SIM_FAST != 0) ? 6'd1 : 6'd63;
localparam [7:0] CONV_TM_CFG   = (SIM_FAST != 0) ? 8'd2 : 8'd64;
localparam [10:0] CONV_OUT_CNT = (SIM_FAST != 0) ? 11'd32 : 11'd1024;

// Debounce Threshold (10 ms @ 50 MHz, 2 clocks in SIM_FAST)
localparam [18:0] DEBOUNCE_MAX = (SIM_FAST != 0) ? 19'd2 : 19'd500_000;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Power-On Reset, Registered Reset, Heartbeat & Button Synchronizers
(* syn_preserve = 1 *) reg [1:0] r_rst_sync   = 2'b00;
(* syn_preserve = 1 *) reg [1:0] r_rerun_sync = 2'b00;
(* syn_preserve = 1 *) reg [3:0] r_btn_s1;
(* syn_preserve = 1 *) reg [3:0] r_btn_s2;
(* syn_preserve = 1 *) reg [3:0] r_alt_s1;
(* syn_preserve = 1 *) reg [3:0] r_alt_s2;
reg [3:0]                        r_por_cnt    = 4'd0;
reg                              r_sys_rst_n  = 1'b0;
reg [18:0]                       r_db_cnt;
reg                              r_rerun_clean;
reg                              r_rerun_prev;
reg [18:0]                       r_pmod_db_cnt;
reg [3:0]                        r_btn_clean;
reg [3:0]                        r_btn_prev;
reg [3:0]                        r_alt_clean;
reg [3:0]                        r_alt_prev;
reg [24:0]                       r_hb_cnt;
wire                             w_rst_n;
wire                             w_rerun_rise;
wire [3:0]                       w_btn_press;

// Interactive LCD Page Selector
reg [1:0]                        r_page;
reg                              r_lcd_redraw;

// Main Sequencer & AXI4-Lite Master Registers
reg [3:0]          r_state;
reg [1:0]          r_axil_st;
reg [2:0]          r_step_idx;
reg                r_aw_done;
reg                r_w_done;
reg                r_acc_awvalid;
reg [AXIL_AW-1:0]  r_acc_awaddr;
reg                r_acc_wvalid;
reg [AXIL_DW-1:0]  r_acc_wdata;
reg                r_acc_bready;
reg                r_acc_arvalid;
reg [AXIL_AW-1:0]  r_acc_araddr;
reg                r_acc_rready;

// Workload 1 (Golden GEMM) Counters & Results
reg [3:0]          r_w_idx;
reg [3:0]          r_act_idx;
reg [2:0]          r_out_idx;
reg                r_mismatch;
reg [3:0]          r_beat_ok;
reg [31:0]         r_out0;
reg [31:0]         r_out1;
reg [31:0]         r_out2;
reg [31:0]         r_out3;
reg [15:0]         r_gemm_cyc;
reg [15:0]         r_gemm_act;
reg [7:0]          r_run_cnt;
reg                r_pass_flag;
reg                r_fail_flag;

// Workload 2 (Real 32x32 4-Ch Conv2D) Counters, ROM Prefetch & BSRAM
reg [5:0]          r_conv_w_tm;
reg [3:0]          r_conv_w_k;
reg                r_conv_w_done;
reg [5:0]          r_conv_tm;
reg [1:0]          r_conv_tk;
reg [3:0]          r_conv_row;
reg                r_conv_act_done;
reg                r_conv_act_v;
reg                r_conv_act_last;
reg [3:0]          r_conv_act_oob;
reg [10:0]         r_conv_out_idx;
reg                r_conv_done;
reg [15:0]         r_conv_cyc;
reg [15:0]         r_conv_act;

// Live Hardware Utilization Divider (r_conv_act * 100 / r_conv_cyc -> BCD)
reg [23:0]         r_div_rem;
reg [23:0]         r_div_num;
reg [6:0]          r_div_quot;
reg [3:0]          r_div_step;
reg [3:0]          r_util_tens;
reg [3:0]          r_util_ones;

// Dual-Port 1024x32 BSRAM Storing All 4 Real Systolic Conv2D Channels
reg [31:0]         r_feat_mem [0:1023];
reg [31:0]         r_fb_rdata;
wire [9:0]         w_fb_addr;

// 4-Lane Synchronous Image ROM Addresses & Outputs
wire               w_rom_en;
reg [9:0]          c_rom_addr0;
reg [9:0]          c_rom_addr1;
reg [9:0]          c_rom_addr2;
reg [9:0]          c_rom_addr3;
reg [3:0]          c_lane_oob;
wire [7:0]         w_rom_px0;
wire [7:0]         w_rom_px1;
wire [7:0]         w_rom_px2;
wire [7:0]         w_rom_px3;
wire [31:0]        w_conv_act_data;

// Combinational ROM & AXI-Stream Multiplexer Signals
reg [STREAM_W-1:0] c_gemm_w_tdata;
reg                c_gemm_w_tlast;
reg                c_gemm_w_tuser;
reg [STREAM_W-1:0] c_gemm_act_tdata;
reg                c_gemm_act_tlast;
reg [STREAM_W-1:0] c_exp_tdata;
reg                c_exp_tlast;
reg [STREAM_W-1:0] c_conv_w_tdata;
reg [AXIL_AW-1:0]  c_cfg_addr;
reg [AXIL_DW-1:0]  c_cfg_data;

wire [4:0]         w_cur_y;
wire [4:0]         w_cur_x;
wire [4:0]         w_xm1;
wire [4:0]         w_xp1;
wire [4:0]         w_ym1;
wire [4:0]         w_yp1;

// Accelerator AXI4-Lite & AXI4-Stream Wires
wire               w_acc_awready;
wire               w_acc_wready;
wire               w_acc_bvalid;
wire [1:0]         w_acc_bresp;
wire               w_acc_arready;
wire               w_acc_rvalid;
wire [AXIL_DW-1:0] w_acc_rdata;
wire [1:0]         w_acc_rresp;

wire               w_in_conv;
wire               w_w_tvalid;
wire               w_w_tlast;
wire               w_w_tuser;
wire [STREAM_W-1:0] w_w_tdata;
wire               w_w_tready;
wire               w_act_tvalid;
wire               w_act_tlast;
wire [STREAM_W-1:0] w_act_tdata;
wire               w_act_tready;
wire               w_out_tvalid;
wire               w_out_tlast;
wire [STREAM_W-1:0] w_out_tdata;
wire               w_out_tready;
wire               w_accel_done_irq;
wire               w_accel_busy;

// LCD Controller <-> SPI Master IP (M16) AXI4-Lite Wires
wire               w_spi_awvalid;
wire               w_spi_awready;
wire [AXIL_AW-1:0] w_spi_awaddr;
wire               w_spi_wvalid;
wire               w_spi_wready;
wire [AXIL_DW-1:0] w_spi_wdata;
wire               w_spi_bvalid;
wire               w_spi_bready;
wire [1:0]         w_spi_bresp;
wire               w_spi_arvalid;
wire               w_spi_arready;
wire [AXIL_AW-1:0] w_spi_araddr;
wire               w_spi_rvalid;
wire               w_spi_rready;
wire [AXIL_DW-1:0] w_spi_rdata;
wire [1:0]         w_spi_rresp;
wire               w_spi_irq;
wire               w_lcd_ready;

// Active-High Logical LED Bus (inverted for active-low PMOD-LEDx8)
wire [7:0]         w_pmod_led_pos;

// Lint sink for unused upper bits / status flags
/* verilator lint_off UNUSED */
wire               w_unused_top;
/* verilator lint_on UNUSED */

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
assign w_rst_n      = r_sys_rst_n;
assign w_rerun_rise = r_rerun_clean && !r_rerun_prev;

// Falling-edge press detection on active-low Buttons PMOD (both rows supported)
assign w_btn_press  = (~r_btn_clean & r_btn_prev) | (~r_alt_clean & r_alt_prev);

// Current 32x32 image coordinates for im2col patch fetcher
assign w_cur_y = r_conv_tm[5:1];
assign w_cur_x = {r_conv_tm[0], r_conv_row};
assign w_xm1   = w_cur_x - 5'd1;
assign w_xp1   = w_cur_x + 5'd1;
assign w_ym1   = w_cur_y - 5'd1;
assign w_yp1   = w_cur_y + 5'd1;

// Stall-free ROM clock enable during Conv2D activation streaming
assign w_rom_en = (r_state == ST_CONV_RUN) && !r_conv_act_done &&
                  (!r_conv_act_v || w_act_tready);

assign w_conv_act_data = {
    r_conv_act_oob[3] ? 8'd0 : w_rom_px3,
    r_conv_act_oob[2] ? 8'd0 : w_rom_px2,
    r_conv_act_oob[1] ? 8'd0 : w_rom_px1,
    r_conv_act_oob[0] ? 8'd0 : w_rom_px0
};

// Multiplex AXI4-Stream Ingress between Workload 1 (GEMM) & Workload 2 (Conv2D)
assign w_in_conv    = (r_state == ST_CONV_RUN);
assign w_w_tvalid   = w_in_conv ? !r_conv_w_done :
                      ((r_state == ST_GEMM_RUN) && (r_w_idx < W_BEAT_CNT));
assign w_w_tdata    = w_in_conv ? c_conv_w_tdata : c_gemm_w_tdata;
assign w_w_tuser    = w_in_conv ? 1'b0 : c_gemm_w_tuser;
assign w_w_tlast    = w_in_conv ?
                      ((r_conv_w_tm == CONV_LAST_TM) && (r_conv_w_k == 4'd11)) :
                      c_gemm_w_tlast;

assign w_act_tvalid = w_in_conv ? r_conv_act_v :
                      ((r_state == ST_GEMM_RUN) && (r_act_idx < ACT_BEAT_CNT));
assign w_act_tdata  = w_in_conv ? w_conv_act_data : c_gemm_act_tdata;
assign w_act_tlast  = w_in_conv ? r_conv_act_last : c_gemm_act_tlast;
assign w_out_tready = (r_state == ST_GEMM_RUN) || (r_state == ST_CONV_RUN);

// PMOD-LEDx8 (J5) Telemetry Bar (Active-Low on Hardware!)
//   [0]=PASS [1]=FAIL [2]=CONV_DONE [3]=LCD_READY
//   [4]=PAGE[0] [5]=PAGE[1] [6]=RUN[0] [7]=HEARTBEAT
assign w_pmod_led_pos = {
    r_hb_cnt[24],
    r_run_cnt[0],
    r_page[1],
    r_page[0],
    w_lcd_ready,
    r_conv_done,
    r_fail_flag,
    r_pass_flag
};
assign o_pmod_led_n = ~w_pmod_led_pos;

// Onboard Core LEDs
assign o_led_ready = r_pass_flag;
assign o_led_done  = r_conv_done;

assign w_unused_top = &{1'b0, w_acc_bresp, w_acc_rresp, w_acc_rdata[31:16],
                        w_spi_bresp, w_spi_rresp, w_accel_busy, w_spi_irq,
                        r_div_rem, r_div_num};

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Workload 1: Weight & Bias ROM (4 bias beats + 8 weight beats)
always @(*) begin
    c_gemm_w_tdata = 32'h0000_0000;
    c_gemm_w_tlast = 1'b0;
    c_gemm_w_tuser = 1'b0;
    case (r_w_idx)
        4'd0  : begin c_gemm_w_tuser = 1'b1; c_gemm_w_tdata = 32'h0000_000A; end
        4'd1  : begin c_gemm_w_tuser = 1'b1; c_gemm_w_tdata = 32'hFFFF_FFE7; end
        4'd2  : begin c_gemm_w_tuser = 1'b1; c_gemm_w_tdata = 32'h0000_0028; end
        4'd3  : begin c_gemm_w_tuser = 1'b1; c_gemm_w_tdata = 32'hFFFF_FFF1; end
        4'd4  : begin c_gemm_w_tdata = 32'h0002_FF01; end
        4'd5  : begin c_gemm_w_tdata = 32'h03FF_0102; end
        4'd6  : begin c_gemm_w_tdata = 32'hFE01_02FF; end
        4'd7  : begin c_gemm_w_tdata = 32'h01FE_0300; end
        4'd8  : begin c_gemm_w_tdata = 32'h0201_FE03; end
        4'd9  : begin c_gemm_w_tdata = 32'hFF03_01FE; end
        4'd10 : begin c_gemm_w_tdata = 32'h04FF_0001; end
        4'd11 : begin c_gemm_w_tlast = 1'b1; c_gemm_w_tdata = 32'h0102_FD02; end
        default : begin c_gemm_w_tdata = 32'h0000_0000; end
    endcase
end

// Workload 1: Activation ROM (8 beats)
always @(*) begin
    c_gemm_act_tdata = 32'h0000_0000;
    c_gemm_act_tlast = 1'b0;
    case (r_act_idx)
        4'd0 : begin c_gemm_act_tdata = 32'h0403_0201; end
        4'd1 : begin c_gemm_act_tdata = 32'h08FA_04FE; end
        4'd2 : begin c_gemm_act_tdata = 32'hFDFD_0303; end
        4'd3 : begin c_gemm_act_tdata = 32'hFE04_FB0A; end
        4'd4 : begin c_gemm_act_tdata = 32'h0807_0605; end
        4'd5 : begin c_gemm_act_tdata = 32'hF905_FD01; end
        4'd6 : begin c_gemm_act_tdata = 32'hFEFE_0202; end
        4'd7 : begin c_gemm_act_tlast = 1'b1; c_gemm_act_tdata = 32'hFF02_FC08; end
        default : begin c_gemm_act_tdata = 32'h0000_0000; end
    endcase
end

// Workload 1: Expected Golden Output ROM (4 beats)
always @(*) begin
    c_exp_tdata = 32'h0000_0000;
    c_exp_tlast = 1'b0;
    case (r_out_idx)
        3'd0 : begin c_exp_tdata = 32'h1D43_0026; end
        3'd1 : begin c_exp_tdata = 32'h2300_0916; end
        3'd2 : begin c_exp_tdata = 32'h0034_0012; end
        3'd3 : begin c_exp_tlast = 1'b1; c_exp_tdata = 32'h0041_0026; end
        default : begin c_exp_tdata = 32'h0000_0000; end
    endcase
end

// Workload 2: 4-Channel 3x3 Conv2D Weight Table {Col3:EDGE, Col2:DY, Col1:DX, Col0:ORIG}
always @(*) begin
    case (r_conv_w_k)
        4'd0  : c_conv_w_tdata = 32'hFFFF_FF00; // p0 (TL): -1, -1, -1,  0
        4'd1  : c_conv_w_tdata = 32'hFFFE_0000; // p1 (T) : -1, -2,  0,  0
        4'd2  : c_conv_w_tdata = 32'hFFFF_0100; // p2 (TR): -1, -1, +1,  0
        4'd3  : c_conv_w_tdata = 32'hFF00_FE00; // p3 (L) : -1,  0, -2,  0
        4'd4  : c_conv_w_tdata = 32'h0800_0002; // p4 (C) : +8,  0,  0, +2
        4'd5  : c_conv_w_tdata = 32'hFF00_0200; // p5 (R) : -1,  0, +2,  0
        4'd6  : c_conv_w_tdata = 32'hFF01_FF00; // p6 (BL): -1, +1, -1,  0
        4'd7  : c_conv_w_tdata = 32'hFF02_0000; // p7 (B) : -1, +2,  0,  0
        4'd8  : c_conv_w_tdata = 32'hFF01_0100; // p8 (BR): -1, +1, +1,  0
        default : c_conv_w_tdata = 32'h0000_0000; // k=9..11 zero pad
    endcase
end

// Workload 2: 3x3 Patch Neighbor Addresses & Border Out-Of-Bounds Mask
always @(*) begin
    c_rom_addr0 = 10'd0;
    c_rom_addr1 = 10'd0;
    c_rom_addr2 = 10'd0;
    c_rom_addr3 = 10'd0;
    c_lane_oob  = 4'b1111;
    case (r_conv_tk)
        2'd0 : begin // {p3(L), p2(TR), p1(T), p0(TL)}
            c_rom_addr0   = {w_ym1, w_xm1};
            c_rom_addr1   = {w_ym1, w_cur_x};
            c_rom_addr2   = {w_ym1, w_xp1};
            c_rom_addr3   = {w_cur_y, w_xm1};
            c_lane_oob[0] = (w_cur_x == 5'd0)  || (w_cur_y == 5'd0);
            c_lane_oob[1] = (w_cur_y == 5'd0);
            c_lane_oob[2] = (w_cur_x == 5'd31) || (w_cur_y == 5'd0);
            c_lane_oob[3] = (w_cur_x == 5'd0);
        end
        2'd1 : begin // {p7(B), p6(BL), p5(R), p4(C)}
            c_rom_addr0   = {w_cur_y, w_cur_x};
            c_rom_addr1   = {w_cur_y, w_xp1};
            c_rom_addr2   = {w_yp1, w_xm1};
            c_rom_addr3   = {w_yp1, w_cur_x};
            c_lane_oob[0] = 1'b0;
            c_lane_oob[1] = (w_cur_x == 5'd31);
            c_lane_oob[2] = (w_cur_x == 5'd0)  || (w_cur_y == 5'd31);
            c_lane_oob[3] = (w_cur_y == 5'd31);
        end
        default : begin // tk==2: {0, 0, 0, p8(BR)}
            c_rom_addr0   = {w_yp1, w_xp1};
            c_lane_oob[0] = (w_cur_x == 5'd31) || (w_cur_y == 5'd31);
            c_lane_oob[3:1] = 3'b111;
        end
    endcase
end

// AXI4-Lite Configuration Command Table (Workload 1 GEMM & Workload 2 Conv2D)
always @(*) begin
    c_cfg_addr = 6'h00;
    c_cfg_data = 32'h0000_0000;
    if (r_state == ST_GEMM_CFG) begin
        case (r_step_idx)
            3'd0 : begin c_cfg_addr = 6'h08; c_cfg_data = 32'h0000_0402; end // TK=2, M=4
            3'd1 : begin c_cfg_addr = 6'h0C; c_cfg_data = 32'h0000_0005; end // Bias+ReLU
            3'd2 : begin c_cfg_addr = 6'h10; c_cfg_data = 32'h0000_0001; end // M0=1, s=0
            3'd3 : begin c_cfg_addr = 6'h1C; c_cfg_data = 32'h0000_0101; end // TM=1, TP=1
            3'd4 : begin c_cfg_addr = 6'h00; c_cfg_data = 32'h0000_0001; end // Start
            default : ;
        endcase
    end else if (r_state == ST_CONV_CFG) begin
        case (r_step_idx)
            3'd0 : begin c_cfg_addr = 6'h08; c_cfg_data = 32'h0000_1003; end // TK=3, M=16
            3'd1 : begin c_cfg_addr = 6'h0C; c_cfg_data = 32'h0000_0001; end // ReLU, noBias
            3'd2 : begin c_cfg_addr = 6'h10; c_cfg_data = 32'h0001_0001; end // M0=1, s=1
            3'd3 : begin
                c_cfg_addr = 6'h1C;
                c_cfg_data = {16'd0, CONV_TM_CFG, 8'h01};                    // TM=64, TP=1
            end
            3'd4 : begin c_cfg_addr = 6'h00; c_cfg_data = 32'h0000_0001; end // Start
            default : ;
        endcase
    end else if ((r_state == ST_GEMM_CLR) || (r_state == ST_CONV_CLR)) begin
        c_cfg_addr = 6'h00;
        c_cfg_data = 32'h0000_0004; // CTRL done_clear
    end
end

// 2-FF External Synchronizers & Registered Power-On Reset
always @(posedge i_clk) begin
    r_rst_sync   <= {r_rst_sync[0], i_btn_rst};
    r_rerun_sync <= {r_rerun_sync[0], i_btn_rerun};
    r_btn_s1     <= i_pmod_btn_n;
    r_btn_s2     <= r_btn_s1;
    r_alt_s1     <= i_pmod_alt_n;
    r_alt_s2     <= r_alt_s1;
    if (r_rst_sync[1]) begin
        r_por_cnt   <= 4'd0;
        r_sys_rst_n <= 1'b0;
    end else if (r_por_cnt != 4'd15) begin
        r_por_cnt   <= r_por_cnt + 4'd1;
        r_sys_rst_n <= 1'b0;
    end else begin
        r_sys_rst_n <= 1'b1;
    end
end

// Dual-Port BSRAM Feature Map Storage (Port A: u_accel write, Port B: LCD read)
always @(posedge i_clk) begin
    if ((r_state == ST_CONV_RUN) && w_out_tvalid && w_out_tready &&
        (r_conv_out_idx < CONV_OUT_CNT)) begin
        r_feat_mem[r_conv_out_idx[9:0]] <= w_out_tdata;
    end
    r_fb_rdata <= r_feat_mem[w_fb_addr];
end

// Main 50 MHz Dual-Workload Sequencer, Utilization Divider & Page Controller
always @(posedge i_clk) begin
    if (!w_rst_n) begin
        r_db_cnt        <= 19'd0;
        r_rerun_clean   <= 1'b0;
        r_rerun_prev    <= 1'b0;
        r_pmod_db_cnt   <= 19'd0;
        r_btn_clean     <= 4'hF;
        r_btn_prev      <= 4'hF;
        r_alt_clean     <= 4'hF;
        r_alt_prev      <= 4'hF;
        r_hb_cnt        <= 25'd0;
        r_page          <= 2'd0;
        r_lcd_redraw    <= 1'b0;
        r_state         <= ST_GEMM_CFG;
        r_axil_st       <= AXIL_IDLE;
        r_step_idx      <= 3'd0;
        r_aw_done       <= 1'b0;
        r_w_done        <= 1'b0;
        r_acc_awvalid   <= 1'b0;
        r_acc_awaddr    <= 6'h00;
        r_acc_wvalid    <= 1'b0;
        r_acc_wdata     <= 32'd0;
        r_acc_bready    <= 1'b0;
        r_acc_arvalid   <= 1'b0;
        r_acc_araddr    <= 6'h00;
        r_acc_rready    <= 1'b0;
        r_w_idx         <= 4'd0;
        r_act_idx       <= 4'd0;
        r_out_idx       <= 3'd0;
        r_mismatch      <= 1'b0;
        r_beat_ok       <= 4'd0;
        r_out0          <= 32'd0;
        r_out1          <= 32'd0;
        r_out2          <= 32'd0;
        r_out3          <= 32'd0;
        r_gemm_cyc      <= 16'd0;
        r_gemm_act      <= 16'd0;
        r_run_cnt       <= 8'd0;
        r_pass_flag     <= 1'b0;
        r_fail_flag     <= 1'b0;
        r_conv_w_tm     <= 6'd0;
        r_conv_w_k      <= 4'd0;
        r_conv_w_done   <= 1'b0;
        r_conv_tm       <= 6'd0;
        r_conv_tk       <= 2'd0;
        r_conv_row      <= 4'd0;
        r_conv_act_done <= 1'b0;
        r_conv_act_v    <= 1'b0;
        r_conv_act_last <= 1'b0;
        r_conv_act_oob  <= 4'hF;
        r_conv_out_idx  <= 11'd0;
        r_conv_done     <= 1'b0;
        r_conv_cyc      <= 16'd0;
        r_conv_act      <= 16'd0;
        r_div_rem       <= 24'd0;
        r_div_num       <= 24'd0;
        r_div_quot      <= 7'd0;
        r_div_step      <= 4'd0;
        r_util_tens     <= 4'd0;
        r_util_ones     <= 4'd0;
    end else begin
        r_hb_cnt     <= r_hb_cnt + 25'd1;
        r_lcd_redraw <= 1'b0;

        // S2 Dock Button Debouncer
        if (r_rerun_sync[1] != r_rerun_clean) begin
            if (r_db_cnt >= DEBOUNCE_MAX) begin
                r_rerun_clean <= r_rerun_sync[1];
                r_db_cnt      <= 19'd0;
            end else begin
                r_db_cnt <= r_db_cnt + 19'd1;
            end
        end else begin
            r_db_cnt <= 19'd0;
        end
        r_rerun_prev <= r_rerun_clean;

        // PMOD Buttons Debouncer (both 4-bit rows)
        if ((r_btn_s2 != r_btn_clean) || (r_alt_s2 != r_alt_clean)) begin
            if (r_pmod_db_cnt >= DEBOUNCE_MAX) begin
                r_btn_clean   <= r_btn_s2;
                r_alt_clean   <= r_alt_s2;
                r_pmod_db_cnt <= 19'd0;
            end else begin
                r_pmod_db_cnt <= r_pmod_db_cnt + 19'd1;
            end
        end else begin
            r_pmod_db_cnt <= 19'd0;
        end
        r_btn_prev <= r_btn_clean;
        r_alt_prev <= r_alt_clean;

        // Interactive Page Selection via Buttons PMOD (active anytime after init)
        if (w_btn_press[0]) begin
            r_page       <= 2'd0;
            r_lcd_redraw <= 1'b1;
        end else if (w_btn_press[1]) begin
            r_page       <= 2'd1;
            r_lcd_redraw <= 1'b1;
        end else if (w_btn_press[2]) begin
            r_page       <= 2'd2;
            r_lcd_redraw <= 1'b1;
        end else if (w_btn_press[3]) begin
            r_page       <= 2'd3;
            r_lcd_redraw <= 1'b1;
        end

        case (r_state)
            // ================================================================
            // WORKLOAD 1: GOLDEN 4x8x4 (TK=2, BIAS + RELU) VERIFICATION
            // ================================================================
            ST_GEMM_CFG : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_awvalid <= 1'b1;
                        r_acc_awaddr  <= c_cfg_addr;
                        r_acc_wvalid  <= 1'b1;
                        r_acc_wdata   <= c_cfg_data;
                        r_acc_bready  <= 1'b1;
                        r_aw_done     <= 1'b0;
                        r_w_done      <= 1'b0;
                        r_axil_st     <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_acc_awvalid && w_acc_awready) begin
                            r_acc_awvalid <= 1'b0;
                            r_aw_done     <= 1'b1;
                        end
                        if (r_acc_wvalid && w_acc_wready) begin
                            r_acc_wvalid <= 1'b0;
                            r_w_done     <= 1'b1;
                        end
                        if ((r_aw_done || (r_acc_awvalid && w_acc_awready)) &&
                            (r_w_done  || (r_acc_wvalid  && w_acc_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_acc_bvalid && r_acc_bready) begin
                            r_acc_bready <= 1'b0;
                            r_axil_st    <= AXIL_IDLE;
                            if (r_step_idx == 3'd4) begin
                                r_step_idx <= 3'd0;
                                r_w_idx    <= 4'd0;
                                r_act_idx  <= 4'd0;
                                r_out_idx  <= 3'd0;
                                r_mismatch <= 1'b0;
                                r_beat_ok  <= 4'd0;
                                r_state    <= ST_GEMM_RUN;
                            end else begin
                                r_step_idx <= r_step_idx + 3'd1;
                            end
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_GEMM_RUN : begin
                if (w_w_tvalid && w_w_tready) begin
                    r_w_idx <= r_w_idx + 4'd1;
                end
                if (w_act_tvalid && w_act_tready) begin
                    r_act_idx <= r_act_idx + 4'd1;
                end
                if (w_out_tvalid && w_out_tready) begin
                    case (r_out_idx)
                        3'd0 : begin
                            r_out0       <= w_out_tdata;
                            r_beat_ok[0] <= (w_out_tdata == c_exp_tdata) &&
                                            (w_out_tlast == c_exp_tlast);
                        end
                        3'd1 : begin
                            r_out1       <= w_out_tdata;
                            r_beat_ok[1] <= (w_out_tdata == c_exp_tdata) &&
                                            (w_out_tlast == c_exp_tlast);
                        end
                        3'd2 : begin
                            r_out2       <= w_out_tdata;
                            r_beat_ok[2] <= (w_out_tdata == c_exp_tdata) &&
                                            (w_out_tlast == c_exp_tlast);
                        end
                        3'd3 : begin
                            r_out3       <= w_out_tdata;
                            r_beat_ok[3] <= (w_out_tdata == c_exp_tdata) &&
                                            (w_out_tlast == c_exp_tlast);
                        end
                        default : ;
                    endcase
                    if ((r_out_idx >= OUT_BEAT_CNT) ||
                        (w_out_tdata != c_exp_tdata) ||
                        (w_out_tlast != c_exp_tlast)) begin
                        r_mismatch <= 1'b1;
                    end
                    if (r_out_idx < OUT_BEAT_CNT) begin
                        r_out_idx <= r_out_idx + 3'd1;
                    end
                end
                if ((r_w_idx == W_BEAT_CNT) && (r_act_idx == ACT_BEAT_CNT) &&
                    (r_out_idx == OUT_BEAT_CNT) && w_accel_done_irq) begin
                    r_pass_flag <= !r_mismatch;
                    r_fail_flag <= r_mismatch;
                    r_axil_st   <= AXIL_IDLE;
                    r_state     <= ST_GEMM_CYC;
                end
            end

            ST_GEMM_CYC : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_arvalid <= 1'b1;
                        r_acc_araddr  <= 6'h14;
                        r_acc_rready  <= 1'b1;
                        r_axil_st     <= AXIL_RD;
                    end
                    AXIL_RD : begin
                        if (r_acc_arvalid && w_acc_arready) r_acc_arvalid <= 1'b0;
                        if (w_acc_rvalid && r_acc_rready) begin
                            r_acc_rready <= 1'b0;
                            r_gemm_cyc   <= w_acc_rdata[15:0];
                            r_axil_st    <= AXIL_IDLE;
                            r_state      <= ST_GEMM_ACT;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_GEMM_ACT : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_arvalid <= 1'b1;
                        r_acc_araddr  <= 6'h18;
                        r_acc_rready  <= 1'b1;
                        r_axil_st     <= AXIL_RD;
                    end
                    AXIL_RD : begin
                        if (r_acc_arvalid && w_acc_arready) r_acc_arvalid <= 1'b0;
                        if (w_acc_rvalid && r_acc_rready) begin
                            r_acc_rready <= 1'b0;
                            r_gemm_act   <= w_acc_rdata[15:0];
                            r_axil_st    <= AXIL_IDLE;
                            r_state      <= ST_GEMM_CLR;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_GEMM_CLR : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_awvalid <= 1'b1;
                        r_acc_awaddr  <= c_cfg_addr;
                        r_acc_wvalid  <= 1'b1;
                        r_acc_wdata   <= c_cfg_data;
                        r_acc_bready  <= 1'b1;
                        r_aw_done     <= 1'b0;
                        r_w_done      <= 1'b0;
                        r_axil_st     <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_acc_awvalid && w_acc_awready) begin
                            r_acc_awvalid <= 1'b0;
                            r_aw_done     <= 1'b1;
                        end
                        if (r_acc_wvalid && w_acc_wready) begin
                            r_acc_wvalid <= 1'b0;
                            r_w_done     <= 1'b1;
                        end
                        if ((r_aw_done || (r_acc_awvalid && w_acc_awready)) &&
                            (r_w_done  || (r_acc_wvalid  && w_acc_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_acc_bvalid && r_acc_bready) begin
                            r_acc_bready <= 1'b0;
                            r_axil_st    <= AXIL_IDLE;
                            r_step_idx   <= 3'd0;
                            r_state      <= ST_CONV_CFG;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            // ================================================================
            // WORKLOAD 2: REAL 32x32 4-CHANNEL 3x3 CONV2D ON SYSTOLIC ARRAY
            // ================================================================
            ST_CONV_CFG : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_awvalid <= 1'b1;
                        r_acc_awaddr  <= c_cfg_addr;
                        r_acc_wvalid  <= 1'b1;
                        r_acc_wdata   <= c_cfg_data;
                        r_acc_bready  <= 1'b1;
                        r_aw_done     <= 1'b0;
                        r_w_done      <= 1'b0;
                        r_axil_st     <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_acc_awvalid && w_acc_awready) begin
                            r_acc_awvalid <= 1'b0;
                            r_aw_done     <= 1'b1;
                        end
                        if (r_acc_wvalid && w_acc_wready) begin
                            r_acc_wvalid <= 1'b0;
                            r_w_done     <= 1'b1;
                        end
                        if ((r_aw_done || (r_acc_awvalid && w_acc_awready)) &&
                            (r_w_done  || (r_acc_wvalid  && w_acc_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_acc_bvalid && r_acc_bready) begin
                            r_acc_bready <= 1'b0;
                            r_axil_st    <= AXIL_IDLE;
                            if (r_step_idx == 3'd4) begin
                                r_step_idx      <= 3'd0;
                                r_conv_w_tm     <= 6'd0;
                                r_conv_w_k      <= 4'd0;
                                r_conv_w_done   <= 1'b0;
                                r_conv_tm       <= 6'd0;
                                r_conv_tk       <= 2'd0;
                                r_conv_row      <= 4'd0;
                                r_conv_act_done <= 1'b0;
                                r_conv_act_v    <= 1'b0;
                                r_conv_act_last <= 1'b0;
                                r_conv_act_oob  <= 4'hF;
                                r_conv_out_idx  <= 11'd0;
                                r_state         <= ST_CONV_RUN;
                            end else begin
                                r_step_idx <= r_step_idx + 3'd1;
                            end
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_CONV_RUN : begin
                // Weight channel: 12 beats/tile x 64 tiles
                if (w_w_tvalid && w_w_tready) begin
                    if (r_conv_w_k == 4'd11) begin
                        r_conv_w_k <= 4'd0;
                        if (r_conv_w_tm == CONV_LAST_TM) begin
                            r_conv_w_done <= 1'b1;
                        end else begin
                            r_conv_w_tm <= r_conv_w_tm + 6'd1;
                        end
                    end else begin
                        r_conv_w_k <= r_conv_w_k + 4'd1;
                    end
                end

                // Activation channel: 1 beat/cycle stall-free 4-ROM im2col
                if (w_rom_en) begin
                    r_conv_act_v    <= 1'b1;
                    r_conv_act_oob  <= c_lane_oob;
                    r_conv_act_last <= (r_conv_tm == CONV_LAST_TM) &&
                                       (r_conv_tk == 2'd2) &&
                                       (r_conv_row == 4'd15);
                    if (r_conv_row == 4'd15) begin
                        r_conv_row <= 4'd0;
                        if (r_conv_tk == 2'd2) begin
                            r_conv_tk <= 2'd0;
                            if (r_conv_tm == CONV_LAST_TM) begin
                                r_conv_act_done <= 1'b1;
                            end else begin
                                r_conv_tm <= r_conv_tm + 6'd1;
                            end
                        end else begin
                            r_conv_tk <= r_conv_tk + 2'd1;
                        end
                    end else begin
                        r_conv_row <= r_conv_row + 4'd1;
                    end
                end else if (r_conv_act_done && r_conv_act_v && w_act_tready) begin
                    r_conv_act_v <= 1'b0;
                end

                // Output egress counter (data written into r_feat_mem BSRAM above)
                if (w_out_tvalid && w_out_tready && (r_conv_out_idx < CONV_OUT_CNT)) begin
                    r_conv_out_idx <= r_conv_out_idx + 11'd1;
                end

                if (r_conv_w_done && r_conv_act_done && !r_conv_act_v &&
                    (r_conv_out_idx == CONV_OUT_CNT) && w_accel_done_irq) begin
                    r_axil_st <= AXIL_IDLE;
                    r_state   <= ST_CONV_CYC;
                end
            end

            ST_CONV_CYC : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_arvalid <= 1'b1;
                        r_acc_araddr  <= 6'h14;
                        r_acc_rready  <= 1'b1;
                        r_axil_st     <= AXIL_RD;
                    end
                    AXIL_RD : begin
                        if (r_acc_arvalid && w_acc_arready) r_acc_arvalid <= 1'b0;
                        if (w_acc_rvalid && r_acc_rready) begin
                            r_acc_rready <= 1'b0;
                            r_conv_cyc   <= w_acc_rdata[15:0];
                            r_axil_st    <= AXIL_IDLE;
                            r_state      <= ST_CONV_ACT;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_CONV_ACT : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_arvalid <= 1'b1;
                        r_acc_araddr  <= 6'h18;
                        r_acc_rready  <= 1'b1;
                        r_axil_st     <= AXIL_RD;
                    end
                    AXIL_RD : begin
                        if (r_acc_arvalid && w_acc_arready) r_acc_arvalid <= 1'b0;
                        if (w_acc_rvalid && r_acc_rready) begin
                            r_acc_rready <= 1'b0;
                            r_conv_act   <= w_acc_rdata[15:0];
                            r_axil_st    <= AXIL_IDLE;
                            r_state      <= ST_CONV_CLR;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_CONV_CLR : begin
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_acc_awvalid <= 1'b1;
                        r_acc_awaddr  <= c_cfg_addr;
                        r_acc_wvalid  <= 1'b1;
                        r_acc_wdata   <= c_cfg_data;
                        r_acc_bready  <= 1'b1;
                        r_aw_done     <= 1'b0;
                        r_w_done      <= 1'b0;
                        r_axil_st     <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_acc_awvalid && w_acc_awready) begin
                            r_acc_awvalid <= 1'b0;
                            r_aw_done     <= 1'b1;
                        end
                        if (r_acc_wvalid && w_acc_wready) begin
                            r_acc_wvalid <= 1'b0;
                            r_w_done     <= 1'b1;
                        end
                        if ((r_aw_done || (r_acc_awvalid && w_acc_awready)) &&
                            (r_w_done  || (r_acc_wvalid  && w_acc_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_acc_bvalid && r_acc_bready) begin
                            r_acc_bready <= 1'b0;
                            r_axil_st    <= AXIL_IDLE;
                            // Prepare r_conv_act * 100 = (act<<6) + (act<<5) + (act<<2)
                            r_div_num    <= ({2'd0, r_conv_act, 6'd0}) +
                                            ({3'd0, r_conv_act, 5'd0}) +
                                            ({6'd0, r_conv_act, 2'd0});
                            r_div_rem    <= 24'd0;
                            r_div_quot   <= 7'd0;
                            r_div_step   <= 4'd0;
                            r_state      <= ST_CALC_UTIL;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            // Compact iterative percentage: r_util_pct = (r_conv_act * 100) / r_conv_cyc
            ST_CALC_UTIL : begin
                if (r_div_step == 4'd0) begin
                    // Subtract r_conv_cyc repeatedly (max 99 cycles -> 2 us, tiny LUTs!)
                    if ((r_conv_cyc != 16'd0) && (r_div_num >= {8'd0, r_conv_cyc}) &&
                        (r_div_quot < 7'd99)) begin
                        r_div_num  <= r_div_num - {8'd0, r_conv_cyc};
                        r_div_quot <= r_div_quot + 7'd1;
                    end else begin
                        r_util_tens <= 4'd0;
                        r_div_step  <= 4'd1;
                    end
                end else begin
                    // Convert 0..99 binary quotient to 2 BCD digits
                    if (r_div_quot >= 7'd10) begin
                        r_div_quot  <= r_div_quot - 7'd10;
                        r_util_tens <= r_util_tens + 4'd1;
                    end else begin
                        r_util_ones  <= r_div_quot[3:0];
                        r_run_cnt    <= r_run_cnt + 8'd1;
                        r_conv_done  <= 1'b1;
                        r_lcd_redraw <= 1'b1;
                        r_state      <= ST_HOLD;
                    end
                end
            end

            // Idle: wait for S2 Re-run press (Buttons PMOD handled globally above)
            ST_HOLD : begin
                if (w_rerun_rise) begin
                    r_conv_done <= 1'b0;
                    r_pass_flag <= 1'b0;
                    r_fail_flag <= 1'b0;
                    r_step_idx  <= 3'd0;
                    r_axil_st   <= AXIL_IDLE;
                    r_state     <= ST_GEMM_CFG;
                end
            end

            default : r_state <= ST_HOLD;
        endcase
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// 4 Parallel Synchronous Image ROMs for Stall-Free 1-Beat/Cycle im2col Streaming
img32x32_rom u_img_rom0 (.i_clk(i_clk), .i_en(w_rom_en), .i_addr(c_rom_addr0), .o_pixel(w_rom_px0));
img32x32_rom u_img_rom1 (.i_clk(i_clk), .i_en(w_rom_en), .i_addr(c_rom_addr1), .o_pixel(w_rom_px1));
img32x32_rom u_img_rom2 (.i_clk(i_clk), .i_en(w_rom_en), .i_addr(c_rom_addr2), .o_pixel(w_rom_px2));
img32x32_rom u_img_rom3 (.i_clk(i_clk), .i_en(w_rom_en), .i_addr(c_rom_addr3), .o_pixel(w_rom_px3));

// Module 12: 2D Systolic Array AI Accelerator (N=4)
systolic_accelerator_top #(
    .N             (N),
    .DATA_W        (DATA_W),
    .ACC_W         (ACC_W),
    .MAX_TILE_ROWS (16),
    .AXIL_AW       (AXIL_AW),
    .AXIL_DW       (AXIL_DW)
) u_accel (
    .i_clk               (i_clk),
    .i_rst_n             (w_rst_n),
    .i_s_axil_awvalid    (r_acc_awvalid),
    .o_s_axil_awready    (w_acc_awready),
    .i_s_axil_wvalid     (r_acc_wvalid),
    .o_s_axil_wready     (w_acc_wready),
    .o_s_axil_bvalid     (w_acc_bvalid),
    .i_s_axil_bready     (r_acc_bready),
    .i_s_axil_arvalid    (r_acc_arvalid),
    .o_s_axil_arready    (w_acc_arready),
    .o_s_axil_rvalid     (w_acc_rvalid),
    .i_s_axil_rready     (r_acc_rready),
    .i_s_axis_act_tvalid (w_act_tvalid),
    .i_s_axis_act_tlast  (w_act_tlast),
    .o_s_axis_act_tready (w_act_tready),
    .i_s_axis_w_tvalid   (w_w_tvalid),
    .i_s_axis_w_tlast    (w_w_tlast),
    .i_s_axis_w_tuser    (w_w_tuser),
    .o_s_axis_w_tready   (w_w_tready),
    .o_m_axis_out_tvalid (w_out_tvalid),
    .o_m_axis_out_tlast  (w_out_tlast),
    .i_m_axis_out_tready (w_out_tready),
    .i_s_axil_awaddr     (r_acc_awaddr),
    .i_s_axil_wdata      (r_acc_wdata),
    .i_s_axil_wstrb      (4'hF),
    .i_s_axil_araddr     (r_acc_araddr),
    .i_s_axis_act_tdata  (w_act_tdata),
    .i_s_axis_w_tdata    (w_w_tdata),
    .o_s_axil_rdata      (w_acc_rdata),
    .o_m_axis_out_tdata  (w_out_tdata),
    .o_s_axil_bresp      (w_acc_bresp),
    .o_s_axil_rresp      (w_acc_rresp),
    .o_done_irq          (w_accel_done_irq),
    .o_busy_flag         (w_accel_busy)
);

// 4-Page Interactive ST7735S 0.96" IPS LCD Controller
st7735_lcd_ctrl #(
    .SIM_FAST (SIM_FAST)
) u_lcd_ctrl (
    .i_clk            (i_clk),
    .i_rst_n          (w_rst_n),
    .i_page           (r_page),
    .i_redraw_req     (r_lcd_redraw),
    .o_lcd_ready      (w_lcd_ready),
    .i_pass           (r_pass_flag),
    .i_fail           (r_fail_flag),
    .i_run_cnt        (r_run_cnt),
    .i_gemm_cyc       (r_gemm_cyc),
    .i_gemm_act       (r_gemm_act),
    .i_conv_cyc       (r_conv_cyc),
    .i_conv_act       (r_conv_act),
    .i_util_tens      (r_util_tens),
    .i_util_ones      (r_util_ones),
    .i_beat_ok        (r_beat_ok),
    .i_out0           (r_out0),
    .i_out1           (r_out1),
    .i_out2           (r_out2),
    .i_out3           (r_out3),
    .o_fb_addr        (w_fb_addr),
    .i_fb_rdata       (r_fb_rdata),
    .o_m_axil_awvalid (w_spi_awvalid),
    .i_m_axil_awready (w_spi_awready),
    .o_m_axil_awaddr  (w_spi_awaddr),
    .o_m_axil_wvalid  (w_spi_wvalid),
    .i_m_axil_wready  (w_spi_wready),
    .o_m_axil_wdata   (w_spi_wdata),
    .i_m_axil_bvalid  (w_spi_bvalid),
    .o_m_axil_bready  (w_spi_bready),
    .o_m_axil_arvalid (w_spi_arvalid),
    .i_m_axil_arready (w_spi_arready),
    .o_m_axil_araddr  (w_spi_araddr),
    .i_m_axil_rvalid  (w_spi_rvalid),
    .o_m_axil_rready  (w_spi_rready),
    .i_m_axil_rdata   (w_spi_rdata)
);

// Module 16: Standalone AXI4-Lite SPI Master Peripheral IP -> 0.96" LCD PMOD
axi_lite_spi_master #(
    .AXIL_AW    (AXIL_AW),
    .AXIL_DW    (AXIL_DW),
    .DIV_W      (16),
    .SPI_W      (8),
    .SPI_FIFO_D (SPI_FIFO_D)
) u_spi (
    .i_clk            (i_clk),
    .i_rst_n          (w_rst_n),
    .i_s_axil_awvalid (w_spi_awvalid),
    .o_s_axil_awready (w_spi_awready),
    .i_s_axil_wvalid  (w_spi_wvalid),
    .o_s_axil_wready  (w_spi_wready),
    .o_s_axil_bvalid  (w_spi_bvalid),
    .i_s_axil_bready  (w_spi_bready),
    .i_s_axil_arvalid (w_spi_arvalid),
    .o_s_axil_arready (w_spi_arready),
    .o_s_axil_rvalid  (w_spi_rvalid),
    .i_s_axil_rready  (w_spi_rready),
    .i_s_axil_awaddr  (w_spi_awaddr),
    .i_s_axil_wdata   (w_spi_wdata),
    .i_s_axil_wstrb   (4'hF),
    .i_s_axil_araddr  (w_spi_araddr),
    .i_spi_miso       (1'b0),
    .o_s_axil_rdata   (w_spi_rdata),
    .o_spi_sclk       (o_lcd_sclk),
    .o_spi_mosi       (o_lcd_mosi),
    .o_s_axil_bresp   (w_spi_bresp),
    .o_s_axil_rresp   (w_spi_rresp),
    .o_spi_cs_n       (o_lcd_cs_n),
    .o_aux_dc         (o_lcd_dc),
    .o_aux_rst_n      (o_lcd_rst_n),
    .o_spi_irq        (w_spi_irq)
);

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
