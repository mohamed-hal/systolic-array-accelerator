// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : st7735_lcd_ctrl
// Author       : Team Spec2Signoff (Tang Primer 25K Interactive AI Demo)
// Created      : 2026-12-12
// Description  : 4-Page Interactive AXI4-Lite Master Controller driving the
//                Sipeed 0.96-inch 160x80 ST7735S IPS LCD (J6) via our own
//                axi_lite_spi_master IP (M16):
//                  Page 0: Live System Metrics (Freq, Fmax, DSP/LUT, Util%)
//                  Page 1: Live Golden 4x8x4 GEMM Matrix Output (R0..R3)
//                  Page 2: Live 32x32 Input vs Real Systolic Edge Output
//                  Page 3: Live 4-Channel Parallel Systolic Feature Maps
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

// ------------------------------------------------------------------------
// Compiler Directives
// ------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Module Declaration & Port List
// ------------------------------------------------------------------------
module st7735_lcd_ctrl #(
    parameter integer SIM_FAST = 0
) (
    // Clocks and Resets
    input  wire        i_clk,
    input  wire        i_rst_n,

    // Page Control, Trigger & Status
    input  wire [1:0]  i_page,
    input  wire        i_redraw_req,
    output reg         o_lcd_ready,

    // Live Accelerator Metrics & GEMM Results
    input  wire        i_pass,
    input  wire        i_fail,
    input  wire [7:0]  i_run_cnt,
    input  wire [15:0] i_gemm_cyc,
    input  wire [15:0] i_gemm_act,
    input  wire [15:0] i_conv_cyc,
    input  wire [15:0] i_conv_act,
    input  wire [3:0]  i_util_tens,
    input  wire [3:0]  i_util_ones,
    input  wire [3:0]  i_beat_ok,
    input  wire [31:0] i_out0,
    input  wire [31:0] i_out1,
    input  wire [31:0] i_out2,
    input  wire [31:0] i_out3,

    // Live 32x32 4-Channel Hardware Feature Map BSRAM Read Port
    output reg  [9:0]  o_fb_addr,
    input  wire [31:0] i_fb_rdata,

    // AXI4-Lite Master Interface -> axi_lite_spi_master (M16)
    output reg         o_m_axil_awvalid,
    input  wire        i_m_axil_awready,
    output reg  [5:0]  o_m_axil_awaddr,
    output reg         o_m_axil_wvalid,
    input  wire        i_m_axil_wready,
    output reg  [31:0] o_m_axil_wdata,
    input  wire        i_m_axil_bvalid,
    output reg         o_m_axil_bready,
    output reg         o_m_axil_arvalid,
    input  wire        i_m_axil_arready,
    output reg  [5:0]  o_m_axil_araddr,
    input  wire        i_m_axil_rvalid,
    output reg         o_m_axil_rready,
    input  wire [31:0] i_m_axil_rdata
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam [23:0] DLY_100MS = (SIM_FAST != 0) ? 24'd10 : 24'd5_000_000;
localparam [23:0] DLY_120MS = (SIM_FAST != 0) ? 24'd12 : 24'd6_000_000;
localparam [23:0] DLY_200MS = (SIM_FAST != 0) ? 24'd20 : 24'd10_000_000;

localparam [7:0]  LCD_W     = (SIM_FAST != 0) ? 8'd8 : 8'd160;
localparam [6:0]  LCD_H     = (SIM_FAST != 0) ? 7'd2 : 7'd80;
localparam [6:0]  CMD_WIN_S = 7'd77;
localparam [6:0]  CMD_LAST  = 7'd87;

// Main LCD Sequencer States
localparam [3:0] ST_SET_DIV   = 4'd0;
localparam [3:0] ST_RST_LOW   = 4'd1;
localparam [3:0] ST_WAIT_100M = 4'd2;
localparam [3:0] ST_RST_HIGH  = 4'd3;
localparam [3:0] ST_WAIT_200M = 4'd4;
localparam [3:0] ST_CMD_DC    = 4'd5;
localparam [3:0] ST_CMD_TX    = 4'd6;
localparam [3:0] ST_CMD_WAIT  = 4'd7;
localparam [3:0] ST_WAIT_120M = 4'd8;
localparam [3:0] ST_PIX_DC    = 4'd9;
localparam [3:0] ST_PIX_POLL  = 4'd10;
localparam [3:0] ST_PIX_TX    = 4'd11;
localparam [3:0] ST_PIX_FLUSH = 4'd12;
localparam [3:0] ST_CS_HIGH   = 4'd13;
localparam [3:0] ST_IDLE      = 4'd14;

// AXI4-Lite Transaction Sub-States
localparam [1:0] AX_IDLE = 2'd0;
localparam [1:0] AX_WR   = 2'd1;
localparam [1:0] AX_WR_B = 2'd2;
localparam [1:0] AX_RD   = 2'd3;

// SPI_CTRL Values: [2]=aux_rst_n, [1]=aux_dc, [0]=cs_n (Mode 0)
localparam [31:0] CTRL_RST_LOW = 32'h0000_0001;
localparam [31:0] CTRL_IDLE_HI = 32'h0000_0005;
localparam [31:0] CTRL_CS_CMD  = 32'h0000_0004;
localparam [31:0] CTRL_CS_DATA = 32'h0000_0006;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
reg [3:0]  r_state;
reg [1:0]  r_ax_st;
reg        r_aw_done;
reg        r_w_done;
reg        r_inited;
reg        r_redraw_pend;
reg [6:0]  r_cmd_idx;
reg [23:0] r_dly_cnt;
reg [7:0]  r_px;
reg [6:0]  r_py;
reg        r_pix_lo;
reg [15:0] r_pix_565;

// Combinational ROM, Text & Image Renderer Signals
reg [8:0]  c_init_word;
reg [6:0]  c_ascii;
wire [4:0] w_font_row;
wire       w_char_pix;
reg [15:0] c_fg_565;
reg [15:0] c_bg_565;
reg        c_img_active;
reg [15:0] c_img_565;
wire [15:0] w_pix_565;
wire [7:0] w_pix_byte;

wire [4:0] w_col;
wire [3:0] w_row;
wire [2:0] w_gx;
wire [2:0] w_gy;

reg [4:0]  c_fb_x;
reg [4:0]  c_fb_y;
reg [7:0]  c_val;
reg [7:0]  c_dx;
reg [6:0]  c_dy;

function [6:0] hex2asc;
    input [3:0] nib;
    begin
        if (nib < 4'd10) begin
            hex2asc = 7'h30 + {3'd0, nib};
        end else begin
            hex2asc = 7'h41 + {3'd0, nib - 4'd10};
        end
    end
endfunction

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
assign w_col      = r_px[7:3]; // 0..19 (20 chars across 160 px)
assign w_row      = r_py[6:3]; // 0..9  (10 rows across 80 px)
assign w_gx       = r_px[2:0];
assign w_gy       = r_py[2:0];
assign w_char_pix = (w_gx < 3'd5) && (w_gy < 3'd7) ? w_font_row[3'd4 - w_gx] : 1'b0;
assign w_pix_565  = c_img_active ? c_img_565 : (w_char_pix ? c_fg_565 : c_bg_565);
assign w_pix_byte = r_pix_lo ? r_pix_565[7:0] : r_pix_565[15:8];

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Sipeed Verified ST7735S 0.96" IPS Init Table (Landscape 160x80 RGB565)
always @(*) begin
    case (r_cmd_idx)
        7'd0  : c_init_word = 9'h011;
        7'd1  : c_init_word = 9'h0B1;
        7'd2  : c_init_word = 9'h105;
        7'd3  : c_init_word = 9'h13C;
        7'd4  : c_init_word = 9'h13C;
        7'd5  : c_init_word = 9'h0B2;
        7'd6  : c_init_word = 9'h105;
        7'd7  : c_init_word = 9'h13C;
        7'd8  : c_init_word = 9'h13C;
        7'd9  : c_init_word = 9'h0B3;
        7'd10 : c_init_word = 9'h105;
        7'd11 : c_init_word = 9'h13C;
        7'd12 : c_init_word = 9'h13C;
        7'd13 : c_init_word = 9'h105;
        7'd14 : c_init_word = 9'h13C;
        7'd15 : c_init_word = 9'h13C;
        7'd16 : c_init_word = 9'h0B4;
        7'd17 : c_init_word = 9'h103;
        7'd18 : c_init_word = 9'h0C0;
        7'd19 : c_init_word = 9'h1AB;
        7'd20 : c_init_word = 9'h10B;
        7'd21 : c_init_word = 9'h104;
        7'd22 : c_init_word = 9'h0C1;
        7'd23 : c_init_word = 9'h1C5;
        7'd24 : c_init_word = 9'h0C2;
        7'd25 : c_init_word = 9'h10D;
        7'd26 : c_init_word = 9'h100;
        7'd27 : c_init_word = 9'h0C3;
        7'd28 : c_init_word = 9'h18D;
        7'd29 : c_init_word = 9'h16A;
        7'd30 : c_init_word = 9'h0C4;
        7'd31 : c_init_word = 9'h18D;
        7'd32 : c_init_word = 9'h1EE;
        7'd33 : c_init_word = 9'h0C5;
        7'd34 : c_init_word = 9'h10F;
        7'd35 : c_init_word = 9'h0E0;
        7'd36 : c_init_word = 9'h107;
        7'd37 : c_init_word = 9'h10E;
        7'd38 : c_init_word = 9'h108;
        7'd39 : c_init_word = 9'h107;
        7'd40 : c_init_word = 9'h110;
        7'd41 : c_init_word = 9'h107;
        7'd42 : c_init_word = 9'h102;
        7'd43 : c_init_word = 9'h107;
        7'd44 : c_init_word = 9'h109;
        7'd45 : c_init_word = 9'h10F;
        7'd46 : c_init_word = 9'h125;
        7'd47 : c_init_word = 9'h136;
        7'd48 : c_init_word = 9'h100;
        7'd49 : c_init_word = 9'h108;
        7'd50 : c_init_word = 9'h104;
        7'd51 : c_init_word = 9'h110;
        7'd52 : c_init_word = 9'h0E1;
        7'd53 : c_init_word = 9'h10A;
        7'd54 : c_init_word = 9'h10D;
        7'd55 : c_init_word = 9'h108;
        7'd56 : c_init_word = 9'h107;
        7'd57 : c_init_word = 9'h10F;
        7'd58 : c_init_word = 9'h107;
        7'd59 : c_init_word = 9'h102;
        7'd60 : c_init_word = 9'h107;
        7'd61 : c_init_word = 9'h109;
        7'd62 : c_init_word = 9'h10F;
        7'd63 : c_init_word = 9'h125;
        7'd64 : c_init_word = 9'h135;
        7'd65 : c_init_word = 9'h100;
        7'd66 : c_init_word = 9'h109;
        7'd67 : c_init_word = 9'h104;
        7'd68 : c_init_word = 9'h110;
        7'd69 : c_init_word = 9'h0FC;
        7'd70 : c_init_word = 9'h180;
        7'd71 : c_init_word = 9'h03A;
        7'd72 : c_init_word = 9'h105;
        7'd73 : c_init_word = 9'h036;
        7'd74 : c_init_word = 9'h178;
        7'd75 : c_init_word = 9'h021;
        7'd76 : c_init_word = 9'h029;
        7'd77 : c_init_word = 9'h02A;
        7'd78 : c_init_word = 9'h100;
        7'd79 : c_init_word = 9'h101;
        7'd80 : c_init_word = 9'h100;
        7'd81 : c_init_word = 9'h1A0;
        7'd82 : c_init_word = 9'h02B;
        7'd83 : c_init_word = 9'h100;
        7'd84 : c_init_word = 9'h11A;
        7'd85 : c_init_word = 9'h100;
        7'd86 : c_init_word = 9'h169;
        7'd87 : c_init_word = 9'h02C;
        default : c_init_word = 9'h000;
    endcase
end

// 32x32 Hardware Feature Map Address & Pixel Colorizer (Pages 2 & 3)
always @(*) begin
    c_fb_x       = 5'd0;
    c_fb_y       = 5'd0;
    o_fb_addr    = 10'd0;
    c_img_active = 1'b0;
    c_img_565    = 16'h0000;
    c_val        = 8'd0;
    c_dx         = 8'd0;
    c_dy         = 7'd0;

    if (i_page == 2'd2) begin
        // Page 2: Left 64x64 Original (x=8..71, y=16..79) | Right 64x64 Edge (x=88..151)
        if (r_py >= 7'd16) begin
            c_dy   = r_py - 7'd16;
            c_fb_y = c_dy[5:1];
            if ((r_px >= 8'd8) && (r_px < 8'd72)) begin
                c_dx         = r_px - 8'd8;
                c_fb_x       = c_dx[5:1];
                o_fb_addr    = {c_fb_y, c_fb_x};
                c_img_active = 1'b1;
                c_val        = i_fb_rdata[7:0]; // Ch0: Original through Col 0
                if ((r_px == 8'd8) || (r_px == 8'd71) || (r_py == 7'd16) || (r_py == 7'd79)) begin
                    c_img_565 = 16'h4A69; // subtle border
                end else begin
                    c_img_565 = {c_val[6:2], c_val[6:1], c_val[6:2]};
                end
            end else if ((r_px >= 8'd88) && (r_px < 8'd152)) begin
                c_dx         = r_px - 8'd88;
                c_fb_x       = c_dx[5:1];
                o_fb_addr    = {c_fb_y, c_fb_x};
                c_img_active = 1'b1;
                c_val        = i_fb_rdata[31:24]; // Ch3: Laplacian Edge from Col 3
                if ((r_px == 8'd88) || (r_px == 8'd151) || (r_py == 7'd16) || (r_py == 7'd79)) begin
                    c_img_565 = 16'h07FF; // cyan border
                end else if (c_val == 8'd0) begin
                    c_img_565 = 16'h0008; // deep midnight blue background
                end else begin
                    c_img_565 = {c_val[6:3], 1'b0, c_val[6:1], c_val[6:2]};
                end
            end
        end
    end else if (i_page == 2'd3) begin
        // Page 3: 4 Side-by-Side 32x32 Live Systolic Feature Maps (y=24..55)
        if ((r_py >= 7'd24) && (r_py < 7'd56)) begin
            c_dy   = r_py - 7'd24;
            c_fb_y = c_dy[4:0];
            if ((r_px >= 8'd4) && (r_px < 8'd36)) begin
                c_dx         = r_px - 8'd4;
                c_fb_x       = c_dx[4:0];
                o_fb_addr    = {c_fb_y, c_fb_x};
                c_img_active = 1'b1;
                c_val        = i_fb_rdata[7:0]; // Col 0: ORIG (White)
                c_img_565    = {c_val[6:2], c_val[6:1], c_val[6:2]};
            end else if ((r_px >= 8'd44) && (r_px < 8'd76)) begin
                c_dx         = r_px - 8'd44;
                c_fb_x       = c_dx[4:0];
                o_fb_addr    = {c_fb_y, c_fb_x};
                c_img_active = 1'b1;
                c_val        = i_fb_rdata[15:8]; // Col 1: SOBEL-X (Green)
                c_img_565    = {5'd0, c_val[6:1], c_val[6:4], 2'b00};
            end else if ((r_px >= 8'd84) && (r_px < 8'd116)) begin
                c_dx         = r_px - 8'd84;
                c_fb_x       = c_dx[4:0];
                o_fb_addr    = {c_fb_y, c_fb_x};
                c_img_active = 1'b1;
                c_val        = i_fb_rdata[23:16]; // Col 2: SOBEL-Y (Gold)
                c_img_565    = {c_val[6:2], c_val[6:1], 5'd0};
            end else if ((r_px >= 8'd124) && (r_px < 8'd156)) begin
                c_dx         = r_px - 8'd124;
                c_fb_x       = c_dx[4:0];
                o_fb_addr    = {c_fb_y, c_fb_x};
                c_img_active = 1'b1;
                c_val        = i_fb_rdata[31:24]; // Col 3: EDGE (Cyan)
                c_img_565    = {c_val[6:3], 1'b0, c_val[6:1], c_val[6:2]};
            end
        end
    end
end

// 4-Page Text HUD Character & Color Lookup (20 cols x 10 rows)
always @(*) begin
    c_ascii  = " ";
    c_bg_565 = 16'h0842; // deep navy background
    c_fg_565 = 16'hFFFF; // white text

    case (i_page)
        // ====================================================================
        // PAGE 0: SYSTEM METRICS, FREQUENCY, DSP/LUT & LIVE UTILIZATION
        // ====================================================================
        2'd0 : begin
            if (w_row <= 4'd1) begin
                c_bg_565 = i_pass ? 16'h04C4 : (i_fail ? 16'hB800 : 16'h8320);
            end else if (w_row == 4'd2) begin
                c_fg_565 = 16'h5E7F; // cyan clocks
            end else if (w_row == 4'd5) begin
                c_fg_565 = 16'hFFE0; // yellow cycles
            end else if (w_row == 4'd6) begin
                c_fg_565 = 16'h47EA; // bright green utilization
            end else if (w_row == 4'd9) begin
                c_bg_565 = 16'h18E5;
                c_fg_565 = 16'hCE79;
            end

            case (w_row)
                4'd0 : begin // " SPEC2SIGNOFF  PASS "
                    case (w_col)
                        5'd1  : c_ascii = "S"; 5'd2  : c_ascii = "P";
                        5'd3  : c_ascii = "E"; 5'd4  : c_ascii = "C";
                        5'd5  : c_ascii = "2"; 5'd6  : c_ascii = "S";
                        5'd7  : c_ascii = "I"; 5'd8  : c_ascii = "G";
                        5'd9  : c_ascii = "N"; 5'd10 : c_ascii = "O";
                        5'd11 : c_ascii = "F"; 5'd12 : c_ascii = "F";
                        5'd15 : c_ascii = i_pass ? "P" : "F";
                        5'd16 : c_ascii = "A";
                        5'd17 : c_ascii = i_pass ? "S" : "I";
                        5'd18 : c_ascii = i_pass ? "S" : "L";
                        default : c_ascii = " ";
                    endcase
                end
                4'd1 : begin // " P1/4  SYS METRICS  "
                    case (w_col)
                        5'd1  : c_ascii = "P"; 5'd2  : c_ascii = "1";
                        5'd3  : c_ascii = "/"; 5'd4  : c_ascii = "4";
                        5'd7  : c_ascii = "S"; 5'd8  : c_ascii = "Y";
                        5'd9  : c_ascii = "S"; 5'd11 : c_ascii = "M";
                        5'd12 : c_ascii = "E"; 5'd13 : c_ascii = "T";
                        5'd14 : c_ascii = "R"; 5'd15 : c_ascii = "I";
                        5'd16 : c_ascii = "C"; 5'd17 : c_ascii = "S";
                        default : c_ascii = " ";
                    endcase
                end
                4'd2 : begin // " CLK:50M  FMAX:85M  "
                    case (w_col)
                        5'd1  : c_ascii = "C"; 5'd2  : c_ascii = "L";
                        5'd3  : c_ascii = "K"; 5'd4  : c_ascii = ":";
                        5'd5  : c_ascii = "5"; 5'd6  : c_ascii = "0";
                        5'd7  : c_ascii = "M"; 5'd10 : c_ascii = "F";
                        5'd11 : c_ascii = "M"; 5'd12 : c_ascii = "A";
                        5'd13 : c_ascii = "X"; 5'd14 : c_ascii = ":";
                        5'd15 : c_ascii = "8"; 5'd16 : c_ascii = "5";
                        5'd17 : c_ascii = "M";
                        default : c_ascii = " ";
                    endcase
                end
                4'd3 : begin // " CORE:4X4 WS  INT8  "
                    case (w_col)
                        5'd1  : c_ascii = "C"; 5'd2  : c_ascii = "O";
                        5'd3  : c_ascii = "R"; 5'd4  : c_ascii = "E";
                        5'd5  : c_ascii = ":"; 5'd6  : c_ascii = "4";
                        5'd7  : c_ascii = "X"; 5'd8  : c_ascii = "4";
                        5'd10 : c_ascii = "W"; 5'd11 : c_ascii = "S";
                        5'd14 : c_ascii = "I"; 5'd15 : c_ascii = "N";
                        5'd16 : c_ascii = "T"; 5'd17 : c_ascii = "8";
                        default : c_ascii = " ";
                    endcase
                end
                4'd4 : begin // " DSP:16/28  BSR:13  "
                    case (w_col)
                        5'd1  : c_ascii = "D"; 5'd2  : c_ascii = "S";
                        5'd3  : c_ascii = "P"; 5'd4  : c_ascii = ":";
                        5'd5  : c_ascii = "1"; 5'd6  : c_ascii = "6";
                        5'd7  : c_ascii = "/"; 5'd8  : c_ascii = "2";
                        5'd9  : c_ascii = "8"; 5'd12 : c_ascii = "L";
                        5'd13 : c_ascii = "U"; 5'd14 : c_ascii = "T";
                        5'd15 : c_ascii = ":"; 5'd16 : c_ascii = "1";
                        5'd17 : c_ascii = "8";
                        default : c_ascii = " ";
                    endcase
                end
                4'd5 : begin // " CONV:XXXX ACT:XXXX "
                    case (w_col)
                        5'd1  : c_ascii = "C"; 5'd2  : c_ascii = "N";
                        5'd3  : c_ascii = "V"; 5'd4  : c_ascii = ":";
                        5'd5  : c_ascii = hex2asc(i_conv_cyc[15:12]);
                        5'd6  : c_ascii = hex2asc(i_conv_cyc[11:8]);
                        5'd7  : c_ascii = hex2asc(i_conv_cyc[7:4]);
                        5'd8  : c_ascii = hex2asc(i_conv_cyc[3:0]);
                        5'd10 : c_ascii = "A"; 5'd11 : c_ascii = "C";
                        5'd12 : c_ascii = "T"; 5'd13 : c_ascii = ":";
                        5'd14 : c_ascii = hex2asc(i_conv_act[15:12]);
                        5'd15 : c_ascii = hex2asc(i_conv_act[11:8]);
                        5'd16 : c_ascii = hex2asc(i_conv_act[7:4]);
                        5'd17 : c_ascii = hex2asc(i_conv_act[3:0]);
                        default : c_ascii = " ";
                    endcase
                end
                4'd6 : begin // " ARRAY UTIL: XX PCT "
                    case (w_col)
                        5'd1  : c_ascii = "A"; 5'd2  : c_ascii = "R";
                        5'd3  : c_ascii = "R"; 5'd4  : c_ascii = "A";
                        5'd5  : c_ascii = "Y"; 5'd7  : c_ascii = "U";
                        5'd8  : c_ascii = "T"; 5'd9  : c_ascii = "I";
                        5'd10 : c_ascii = "L"; 5'd11 : c_ascii = ":";
                        5'd13 : c_ascii = hex2asc(i_util_tens);
                        5'd14 : c_ascii = hex2asc(i_util_ones);
                        5'd16 : c_ascii = "P"; 5'd17 : c_ascii = "C";
                        5'd18 : c_ascii = "T";
                        default : c_ascii = " ";
                    endcase
                end
                4'd7 : begin // " 36K MACS / 0.08 MS "
                    case (w_col)
                        5'd1  : c_ascii = "3"; 5'd2  : c_ascii = "6";
                        5'd3  : c_ascii = "K"; 5'd5  : c_ascii = "M";
                        5'd6  : c_ascii = "A"; 5'd7  : c_ascii = "C";
                        5'd8  : c_ascii = "S"; 5'd10 : c_ascii = "/";
                        5'd12 : c_ascii = "0"; 5'd13 : c_ascii = ".";
                        5'd14 : c_ascii = "0"; 5'd15 : c_ascii = "8";
                        5'd17 : c_ascii = "M"; 5'd18 : c_ascii = "S";
                        default : c_ascii = " ";
                    endcase
                end
                4'd8 : begin // " GEMM:XXXX   RUN#XX "
                    case (w_col)
                        5'd1  : c_ascii = "G"; 5'd2  : c_ascii = "E";
                        5'd3  : c_ascii = "M"; 5'd4  : c_ascii = "M";
                        5'd5  : c_ascii = ":";
                        5'd6  : c_ascii = hex2asc(i_gemm_cyc[15:12]);
                        5'd7  : c_ascii = hex2asc(i_gemm_cyc[11:8]);
                        5'd8  : c_ascii = hex2asc(i_gemm_cyc[7:4]);
                        5'd9  : c_ascii = hex2asc(i_gemm_cyc[3:0]);
                        5'd12 : c_ascii = "R"; 5'd13 : c_ascii = "U";
                        5'd14 : c_ascii = "N"; 5'd15 : c_ascii = "#";
                        5'd16 : c_ascii = hex2asc(i_run_cnt[7:4]);
                        5'd17 : c_ascii = hex2asc(i_run_cnt[3:0]);
                        default : c_ascii = " ";
                    endcase
                end
                4'd9 : begin // " BTN0-3:PG  S2:RUN  "
                    case (w_col)
                        5'd1  : c_ascii = "B"; 5'd2  : c_ascii = "T";
                        5'd3  : c_ascii = "N"; 5'd4  : c_ascii = "0";
                        5'd5  : c_ascii = "-"; 5'd6  : c_ascii = "3";
                        5'd7  : c_ascii = ":"; 5'd8  : c_ascii = "P";
                        5'd9  : c_ascii = "G"; 5'd12 : c_ascii = "S";
                        5'd13 : c_ascii = "2"; 5'd14 : c_ascii = ":";
                        5'd15 : c_ascii = "R"; 5'd16 : c_ascii = "U";
                        5'd17 : c_ascii = "N";
                        default : c_ascii = " ";
                    endcase
                end
                default : c_ascii = " ";
            endcase
        end

        // ====================================================================
        // PAGE 1: LIVE GOLDEN 4X8X4 GEMM OUTPUT MATRIX
        // ====================================================================
        2'd1 : begin
            if (w_row <= 4'd1) begin
                c_bg_565 = i_pass ? 16'h04C4 : (i_fail ? 16'hB800 : 16'h8320);
            end else if ((w_row >= 4'd3) && (w_row <= 4'd6)) begin
                c_fg_565 = (w_col >= 5'd14) ? (i_pass ? 16'h47EA : 16'hF9C7) : 16'hFFFF;
            end else if (w_row == 4'd8) begin
                c_fg_565 = 16'hFFE0;
            end else if (w_row == 4'd9) begin
                c_bg_565 = 16'h18E5;
                c_fg_565 = 16'hCE79;
            end

            case (w_row)
                4'd0 : begin // " GEMM 4X8X4    PASS "
                    case (w_col)
                        5'd1  : c_ascii = "G"; 5'd2  : c_ascii = "E";
                        5'd3  : c_ascii = "M"; 5'd4  : c_ascii = "M";
                        5'd6  : c_ascii = "4"; 5'd7  : c_ascii = "X";
                        5'd8  : c_ascii = "8"; 5'd9  : c_ascii = "X";
                        5'd10 : c_ascii = "4";
                        5'd15 : c_ascii = i_pass ? "P" : "F";
                        5'd16 : c_ascii = "A";
                        5'd17 : c_ascii = i_pass ? "S" : "I";
                        5'd18 : c_ascii = i_pass ? "S" : "L";
                        default : c_ascii = " ";
                    endcase
                end
                4'd1 : begin // " P2/4  TK=2  B+RELU "
                    case (w_col)
                        5'd1  : c_ascii = "P"; 5'd2  : c_ascii = "2";
                        5'd3  : c_ascii = "/"; 5'd4  : c_ascii = "4";
                        5'd7  : c_ascii = "T"; 5'd8  : c_ascii = "K";
                        5'd9  : c_ascii = "="; 5'd10 : c_ascii = "2";
                        5'd13 : c_ascii = "B"; 5'd14 : c_ascii = "+";
                        5'd15 : c_ascii = "R"; 5'd16 : c_ascii = "E";
                        5'd17 : c_ascii = "L"; 5'd18 : c_ascii = "U";
                        default : c_ascii = " ";
                    endcase
                end
                4'd3 : begin // " R0:XXXXXXXX  [OK]  "
                    case (w_col)
                        5'd1  : c_ascii = "R"; 5'd2  : c_ascii = "0";
                        5'd3  : c_ascii = ":";
                        5'd4  : c_ascii = hex2asc(i_out0[31:28]);
                        5'd5  : c_ascii = hex2asc(i_out0[27:24]);
                        5'd6  : c_ascii = hex2asc(i_out0[23:20]);
                        5'd7  : c_ascii = hex2asc(i_out0[19:16]);
                        5'd8  : c_ascii = hex2asc(i_out0[15:12]);
                        5'd9  : c_ascii = hex2asc(i_out0[11:8]);
                        5'd10 : c_ascii = hex2asc(i_out0[7:4]);
                        5'd11 : c_ascii = hex2asc(i_out0[3:0]);
                        5'd14 : c_ascii = "[";
                        5'd15 : c_ascii = i_beat_ok[0] ? "O" : "N";
                        5'd16 : c_ascii = i_beat_ok[0] ? "K" : "G";
                        5'd17 : c_ascii = "]";
                        default : c_ascii = " ";
                    endcase
                end
                4'd4 : begin // " R1:XXXXXXXX  [OK]  "
                    case (w_col)
                        5'd1  : c_ascii = "R"; 5'd2  : c_ascii = "1";
                        5'd3  : c_ascii = ":";
                        5'd4  : c_ascii = hex2asc(i_out1[31:28]);
                        5'd5  : c_ascii = hex2asc(i_out1[27:24]);
                        5'd6  : c_ascii = hex2asc(i_out1[23:20]);
                        5'd7  : c_ascii = hex2asc(i_out1[19:16]);
                        5'd8  : c_ascii = hex2asc(i_out1[15:12]);
                        5'd9  : c_ascii = hex2asc(i_out1[11:8]);
                        5'd10 : c_ascii = hex2asc(i_out1[7:4]);
                        5'd11 : c_ascii = hex2asc(i_out1[3:0]);
                        5'd14 : c_ascii = "[";
                        5'd15 : c_ascii = i_beat_ok[1] ? "O" : "N";
                        5'd16 : c_ascii = i_beat_ok[1] ? "K" : "G";
                        5'd17 : c_ascii = "]";
                        default : c_ascii = " ";
                    endcase
                end
                4'd5 : begin // " R2:XXXXXXXX  [OK]  "
                    case (w_col)
                        5'd1  : c_ascii = "R"; 5'd2  : c_ascii = "2";
                        5'd3  : c_ascii = ":";
                        5'd4  : c_ascii = hex2asc(i_out2[31:28]);
                        5'd5  : c_ascii = hex2asc(i_out2[27:24]);
                        5'd6  : c_ascii = hex2asc(i_out2[23:20]);
                        5'd7  : c_ascii = hex2asc(i_out2[19:16]);
                        5'd8  : c_ascii = hex2asc(i_out2[15:12]);
                        5'd9  : c_ascii = hex2asc(i_out2[11:8]);
                        5'd10 : c_ascii = hex2asc(i_out2[7:4]);
                        5'd11 : c_ascii = hex2asc(i_out2[3:0]);
                        5'd14 : c_ascii = "[";
                        5'd15 : c_ascii = i_beat_ok[2] ? "O" : "N";
                        5'd16 : c_ascii = i_beat_ok[2] ? "K" : "G";
                        5'd17 : c_ascii = "]";
                        default : c_ascii = " ";
                    endcase
                end
                4'd6 : begin // " R3:XXXXXXXX  [OK]  "
                    case (w_col)
                        5'd1  : c_ascii = "R"; 5'd2  : c_ascii = "3";
                        5'd3  : c_ascii = ":";
                        5'd4  : c_ascii = hex2asc(i_out3[31:28]);
                        5'd5  : c_ascii = hex2asc(i_out3[27:24]);
                        5'd6  : c_ascii = hex2asc(i_out3[23:20]);
                        5'd7  : c_ascii = hex2asc(i_out3[19:16]);
                        5'd8  : c_ascii = hex2asc(i_out3[15:12]);
                        5'd9  : c_ascii = hex2asc(i_out3[11:8]);
                        5'd10 : c_ascii = hex2asc(i_out3[7:4]);
                        5'd11 : c_ascii = hex2asc(i_out3[3:0]);
                        5'd14 : c_ascii = "[";
                        5'd15 : c_ascii = i_beat_ok[3] ? "O" : "N";
                        5'd16 : c_ascii = i_beat_ok[3] ? "K" : "G";
                        5'd17 : c_ascii = "]";
                        default : c_ascii = " ";
                    endcase
                end
                4'd8 : begin // " CYC:XXXX  ACT:XXXX "
                    case (w_col)
                        5'd1  : c_ascii = "C"; 5'd2  : c_ascii = "Y";
                        5'd3  : c_ascii = "C"; 5'd4  : c_ascii = ":";
                        5'd5  : c_ascii = hex2asc(i_gemm_cyc[15:12]);
                        5'd6  : c_ascii = hex2asc(i_gemm_cyc[11:8]);
                        5'd7  : c_ascii = hex2asc(i_gemm_cyc[7:4]);
                        5'd8  : c_ascii = hex2asc(i_gemm_cyc[3:0]);
                        5'd10 : c_ascii = "A"; 5'd11 : c_ascii = "C";
                        5'd12 : c_ascii = "T"; 5'd13 : c_ascii = ":";
                        5'd14 : c_ascii = hex2asc(i_gemm_act[15:12]);
                        5'd15 : c_ascii = hex2asc(i_gemm_act[11:8]);
                        5'd16 : c_ascii = hex2asc(i_gemm_act[7:4]);
                        5'd17 : c_ascii = hex2asc(i_gemm_act[3:0]);
                        default : c_ascii = " ";
                    endcase
                end
                4'd9 : begin // " BTN0-3:PG  S2:RUN  "
                    case (w_col)
                        5'd1  : c_ascii = "B"; 5'd2  : c_ascii = "T";
                        5'd3  : c_ascii = "N"; 5'd4  : c_ascii = "0";
                        5'd5  : c_ascii = "-"; 5'd6  : c_ascii = "3";
                        5'd7  : c_ascii = ":"; 5'd8  : c_ascii = "P";
                        5'd9  : c_ascii = "G"; 5'd12 : c_ascii = "S";
                        5'd13 : c_ascii = "2"; 5'd14 : c_ascii = ":";
                        5'd15 : c_ascii = "R"; 5'd16 : c_ascii = "U";
                        5'd17 : c_ascii = "N";
                        default : c_ascii = " ";
                    endcase
                end
                default : c_ascii = " ";
            endcase
        end

        // ====================================================================
        // PAGE 2: INPUT 32X32 IMAGE VS REAL SYSTOLIC EDGE OUTPUT (HEADER)
        // ====================================================================
        2'd2 : begin
            if (w_row <= 4'd1) begin
                c_bg_565 = 16'h1149; // royal navy header
                c_fg_565 = (w_row == 4'd1 && w_col >= 5'd11) ? 16'h07FF : 16'hFFFF;
            end
            case (w_row)
                4'd0 : begin // " P3/4  SYSTOLIC CNN "
                    case (w_col)
                        5'd1  : c_ascii = "P"; 5'd2  : c_ascii = "3";
                        5'd3  : c_ascii = "/"; 5'd4  : c_ascii = "4";
                        5'd7  : c_ascii = "S"; 5'd8  : c_ascii = "Y";
                        5'd9  : c_ascii = "S"; 5'd10 : c_ascii = "T";
                        5'd11 : c_ascii = "O"; 5'd12 : c_ascii = "L";
                        5'd13 : c_ascii = "I"; 5'd14 : c_ascii = "C";
                        5'd16 : c_ascii = "C"; 5'd17 : c_ascii = "N";
                        5'd18 : c_ascii = "N";
                        default : c_ascii = " ";
                    endcase
                end
                4'd1 : begin // "  INPUT     OUT:EDG "
                    case (w_col)
                        5'd2  : c_ascii = "I"; 5'd3  : c_ascii = "N";
                        5'd4  : c_ascii = "P"; 5'd5  : c_ascii = "U";
                        5'd6  : c_ascii = "T";
                        5'd12 : c_ascii = "O"; 5'd13 : c_ascii = "U";
                        5'd14 : c_ascii = "T"; 5'd15 : c_ascii = ":";
                        5'd16 : c_ascii = "E"; 5'd17 : c_ascii = "D";
                        5'd18 : c_ascii = "G";
                        default : c_ascii = " ";
                    endcase
                end
                default : c_ascii = " ";
            endcase
        end

        // ====================================================================
        // PAGE 3: 4 PARALLEL SYSTOLIC FEATURE MAPS (HEADER + FOOTER)
        // ====================================================================
        2'd3 : begin
            if (w_row == 4'd0) begin
                c_bg_565 = 16'h1149;
            end else if (w_row == 4'd1) begin
                c_bg_565 = 16'h0842;
                if (w_col < 5'd5) begin
                    c_fg_565 = 16'hFFFF;
                end else if (w_col < 5'd10) begin
                    c_fg_565 = 16'h47EA;
                end else if (w_col < 5'd15) begin
                    c_fg_565 = 16'hFFE0;
                end else begin
                    c_fg_565 = 16'h07FF;
                end
            end else if (w_row == 4'd8) begin
                c_fg_565 = 16'hFFE0;
            end else if (w_row == 4'd9) begin
                c_bg_565 = 16'h18E5;
                c_fg_565 = 16'h5E7F;
            end

            case (w_row)
                4'd0 : begin // " P4/4  4-CH FEATURE "
                    case (w_col)
                        5'd1  : c_ascii = "P"; 5'd2  : c_ascii = "4";
                        5'd3  : c_ascii = "/"; 5'd4  : c_ascii = "4";
                        5'd7  : c_ascii = "4"; 5'd8  : c_ascii = "-";
                        5'd9  : c_ascii = "C"; 5'd10 : c_ascii = "H";
                        5'd12 : c_ascii = "F"; 5'd13 : c_ascii = "E";
                        5'd14 : c_ascii = "A"; 5'd15 : c_ascii = "T";
                        5'd16 : c_ascii = "U"; 5'd17 : c_ascii = "R";
                        5'd18 : c_ascii = "E";
                        default : c_ascii = " ";
                    endcase
                end
                4'd1 : begin // " ORIG  DX   DY  EDG "
                    case (w_col)
                        5'd1  : c_ascii = "O"; 5'd2  : c_ascii = "R";
                        5'd3  : c_ascii = "I"; 5'd4  : c_ascii = "G";
                        5'd7  : c_ascii = "D"; 5'd8  : c_ascii = "X";
                        5'd12 : c_ascii = "D"; 5'd13 : c_ascii = "Y";
                        5'd16 : c_ascii = "E"; 5'd17 : c_ascii = "D";
                        5'd18 : c_ascii = "G";
                        default : c_ascii = " ";
                    endcase
                end
                4'd8 : begin // " 4X4 PARALLEL CONV  "
                    case (w_col)
                        5'd1  : c_ascii = "4"; 5'd2  : c_ascii = "X";
                        5'd3  : c_ascii = "4"; 5'd5  : c_ascii = "P";
                        5'd6  : c_ascii = "A"; 5'd7  : c_ascii = "R";
                        5'd8  : c_ascii = "A"; 5'd9  : c_ascii = "L";
                        5'd10 : c_ascii = "L"; 5'd11 : c_ascii = "E";
                        5'd12 : c_ascii = "L"; 5'd14 : c_ascii = "C";
                        5'd15 : c_ascii = "O"; 5'd16 : c_ascii = "N";
                        5'd17 : c_ascii = "V";
                        default : c_ascii = " ";
                    endcase
                end
                4'd9 : begin // " UTIL:XXP  CYC:XXXX "
                    case (w_col)
                        5'd1  : c_ascii = "U"; 5'd2  : c_ascii = "T";
                        5'd3  : c_ascii = "I"; 5'd4  : c_ascii = "L";
                        5'd5  : c_ascii = ":";
                        5'd6  : c_ascii = hex2asc(i_util_tens);
                        5'd7  : c_ascii = hex2asc(i_util_ones);
                        5'd8  : c_ascii = "P";
                        5'd11 : c_ascii = "C"; 5'd12 : c_ascii = "Y";
                        5'd13 : c_ascii = "C"; 5'd14 : c_ascii = ":";
                        5'd15 : c_ascii = hex2asc(i_conv_cyc[15:12]);
                        5'd16 : c_ascii = hex2asc(i_conv_cyc[11:8]);
                        5'd17 : c_ascii = hex2asc(i_conv_cyc[7:4]);
                        5'd18 : c_ascii = hex2asc(i_conv_cyc[3:0]);
                        default : c_ascii = " ";
                    endcase
                end
                default : c_ascii = " ";
            endcase
        end
    endcase
end

// AXI4-Lite Master Sequencer Driving axi_lite_spi_master (M16)
always @(posedge i_clk) begin
    if (!i_rst_n) begin
        r_state          <= ST_SET_DIV;
        r_ax_st          <= AX_IDLE;
        r_aw_done        <= 1'b0;
        r_w_done         <= 1'b0;
        r_inited         <= 1'b0;
        r_redraw_pend    <= 1'b0;
        r_cmd_idx        <= 7'd0;
        r_dly_cnt        <= 24'd0;
        r_px             <= 8'd0;
        r_py             <= 7'd0;
        r_pix_lo         <= 1'b0;
        r_pix_565        <= 16'd0;
        o_lcd_ready      <= 1'b0;
        o_m_axil_awvalid <= 1'b0;
        o_m_axil_awaddr  <= 6'h00;
        o_m_axil_wvalid  <= 1'b0;
        o_m_axil_wdata   <= 32'd0;
        o_m_axil_bready  <= 1'b0;
        o_m_axil_arvalid <= 1'b0;
        o_m_axil_araddr  <= 6'h00;
        o_m_axil_rready  <= 1'b0;
    end else begin
        if (i_redraw_req) begin
            r_redraw_pend <= 1'b1;
        end

        case (r_state)
            ST_SET_DIV : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h08;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= 32'h0000_0001; // 12.5 MHz SCLK
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            r_state         <= ST_RST_LOW;
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_RST_LOW : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h00;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= CTRL_RST_LOW;
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            r_dly_cnt       <= 24'd0;
                            r_state         <= ST_WAIT_100M;
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_WAIT_100M : begin
                if (r_dly_cnt >= DLY_100MS) begin
                    r_dly_cnt <= 24'd0;
                    r_state   <= ST_RST_HIGH;
                end else begin
                    r_dly_cnt <= r_dly_cnt + 24'd1;
                end
            end

            ST_RST_HIGH : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h00;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= CTRL_IDLE_HI;
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            r_dly_cnt       <= 24'd0;
                            r_state         <= ST_WAIT_200M;
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_WAIT_200M : begin
                if (r_dly_cnt >= DLY_200MS) begin
                    r_dly_cnt <= 24'd0;
                    r_cmd_idx <= 7'd0;
                    r_state   <= ST_CMD_DC;
                end else begin
                    r_dly_cnt <= r_dly_cnt + 24'd1;
                end
            end

            ST_CMD_DC : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h00;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= c_init_word[8] ? CTRL_CS_DATA : CTRL_CS_CMD;
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            r_state         <= ST_CMD_TX;
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_CMD_TX : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h0C;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= {24'd0, c_init_word[7:0]};
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            r_state         <= ST_CMD_WAIT;
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_CMD_WAIT : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_arvalid <= 1'b1;
                        o_m_axil_araddr  <= 6'h04;
                        o_m_axil_rready  <= 1'b1;
                        r_ax_st          <= AX_RD;
                    end
                    AX_RD : begin
                        if (o_m_axil_arvalid && i_m_axil_arready) begin
                            o_m_axil_arvalid <= 1'b0;
                        end
                        if (i_m_axil_rvalid && o_m_axil_rready) begin
                            o_m_axil_rready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            if (!i_m_axil_rdata[6] && i_m_axil_rdata[1]) begin
                                if (r_cmd_idx == 7'd0) begin
                                    r_dly_cnt <= 24'd0;
                                    r_state   <= ST_WAIT_120M;
                                end else if (r_cmd_idx == CMD_LAST) begin
                                    r_inited <= 1'b1;
                                    r_px     <= 8'd0;
                                    r_py     <= 7'd0;
                                    r_pix_lo <= 1'b0;
                                    r_state  <= ST_PIX_DC;
                                end else begin
                                    r_cmd_idx <= r_cmd_idx + 7'd1;
                                    r_state   <= ST_CMD_DC;
                                end
                            end
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_WAIT_120M : begin
                if (r_dly_cnt >= DLY_120MS) begin
                    r_dly_cnt <= 24'd0;
                    r_cmd_idx <= 7'd1;
                    r_state   <= ST_CMD_DC;
                end else begin
                    r_dly_cnt <= r_dly_cnt + 24'd1;
                end
            end

            ST_PIX_DC : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        r_redraw_pend    <= 1'b0;
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h00;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= CTRL_CS_DATA;
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            r_state         <= ST_PIX_POLL;
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_PIX_POLL : begin
                r_pix_565 <= w_pix_565;
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_arvalid <= 1'b1;
                        o_m_axil_araddr  <= 6'h04;
                        o_m_axil_rready  <= 1'b1;
                        r_ax_st          <= AX_RD;
                    end
                    AX_RD : begin
                        if (o_m_axil_arvalid && i_m_axil_arready) begin
                            o_m_axil_arvalid <= 1'b0;
                        end
                        if (i_m_axil_rvalid && o_m_axil_rready) begin
                            o_m_axil_rready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            if (!i_m_axil_rdata[5]) begin
                                r_state <= ST_PIX_TX;
                            end
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_PIX_TX : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h0C;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= {24'd0, w_pix_byte};
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            if (!r_pix_lo) begin
                                r_pix_lo <= 1'b1;
                                r_state  <= ST_PIX_POLL;
                            end else begin
                                r_pix_lo <= 1'b0;
                                if (r_px == (LCD_W - 8'd1)) begin
                                    r_px <= 8'd0;
                                    if (r_py == (LCD_H - 7'd1)) begin
                                        r_py    <= 7'd0;
                                        r_state <= ST_PIX_FLUSH;
                                    end else begin
                                        r_py    <= r_py + 7'd1;
                                        r_state <= ST_PIX_POLL;
                                    end
                                end else begin
                                    r_px    <= r_px + 8'd1;
                                    r_state <= ST_PIX_POLL;
                                end
                            end
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_PIX_FLUSH : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_arvalid <= 1'b1;
                        o_m_axil_araddr  <= 6'h04;
                        o_m_axil_rready  <= 1'b1;
                        r_ax_st          <= AX_RD;
                    end
                    AX_RD : begin
                        if (o_m_axil_arvalid && i_m_axil_arready) begin
                            o_m_axil_arvalid <= 1'b0;
                        end
                        if (i_m_axil_rvalid && o_m_axil_rready) begin
                            o_m_axil_rready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            if (!i_m_axil_rdata[6] && i_m_axil_rdata[1]) begin
                                r_state <= ST_CS_HIGH;
                            end
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_CS_HIGH : begin
                case (r_ax_st)
                    AX_IDLE : begin
                        o_m_axil_awvalid <= 1'b1;
                        o_m_axil_awaddr  <= 6'h00;
                        o_m_axil_wvalid  <= 1'b1;
                        o_m_axil_wdata   <= CTRL_IDLE_HI;
                        o_m_axil_bready  <= 1'b1;
                        r_aw_done        <= 1'b0;
                        r_w_done         <= 1'b0;
                        r_ax_st          <= AX_WR;
                    end
                    AX_WR : begin
                        if (o_m_axil_awvalid && i_m_axil_awready) begin
                            o_m_axil_awvalid <= 1'b0;
                            r_aw_done        <= 1'b1;
                        end
                        if (o_m_axil_wvalid && i_m_axil_wready) begin
                            o_m_axil_wvalid <= 1'b0;
                            r_w_done        <= 1'b1;
                        end
                        if ((r_aw_done || (o_m_axil_awvalid && i_m_axil_awready)) &&
                            (r_w_done  || (o_m_axil_wvalid  && i_m_axil_wready))) begin
                            r_ax_st <= AX_WR_B;
                        end
                    end
                    AX_WR_B : begin
                        if (i_m_axil_bvalid && o_m_axil_bready) begin
                            o_m_axil_bready <= 1'b0;
                            r_ax_st         <= AX_IDLE;
                            o_lcd_ready     <= 1'b1;
                            r_state         <= ST_IDLE;
                        end
                    end
                    default : r_ax_st <= AX_IDLE;
                endcase
            end

            ST_IDLE : begin
                if (r_redraw_pend || i_redraw_req) begin
                    r_redraw_pend <= 1'b0;
                    o_lcd_ready   <= 1'b0;
                    r_cmd_idx     <= r_inited ? CMD_WIN_S : 7'd0;
                    r_state       <= ST_CMD_DC;
                end
            end

            default : r_state <= ST_IDLE;
        endcase
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
font5x7_rom u_lcd_font (
    .i_ascii  (c_ascii),
    .i_row    (w_gy),
    .o_pixels (w_font_row)
);

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
