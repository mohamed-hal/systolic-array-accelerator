// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// Module       : stage15_rom_demo_top
// Author       : Team Spec2Signoff (Stage 1.5 Tang Primer 25K Bring-Up)
// Created      : 2026-12-11
// Description  : Self-contained Stage 1.5 FPGA bring-up wrapper targeting
//                Sipeed Tang Primer 25K (GW5A-LV25MG121, 50 MHz). Integrates
//                systolic_accelerator_top (N=4) and axi_lite_spi_master,
//                executes the verified 4x8x4 (TK=2, bias+ReLU) ROM GEMM
//                vector, performs bit-exact hardware output comparison to
//                drive PASS/FAIL/DONE LEDs, and streams a 5-byte status +
//                result telemetry frame over SPI Mode 0 (5 MHz).
// Clock Domain : i_clk (50 MHz)
// Reset Type   : Synchronized power-on reset + external button (i_btn_rst)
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
    parameter integer SPI_FIFO_D = 8
) (
    // Clocks and Resets
    input  wire i_clk,
    input  wire i_btn_rst,
    input  wire i_btn_rerun,

    // SPI Master Interface (PMOD 1)
    input  wire i_spi_miso,
    output wire o_spi_sclk,
    output wire o_spi_mosi,
    output wire o_spi_cs_n,
    output wire o_spi_aux_dc,
    output wire o_spi_aux_rst_n,

    // Onboard & PMOD Status LEDs
    output wire o_led_done,
    output wire o_led_pass,
    output wire o_led_fail
);

// ------------------------------------------------------------------------
// Parameters & Localparams
// ------------------------------------------------------------------------
localparam integer AXIL_AW  = 6;
localparam integer AXIL_DW  = 32;
localparam integer STREAM_W = N * DATA_W;

// Top-Level Sequencer States
localparam [2:0] ST_CFG_ACCEL  = 3'd0;
localparam [2:0] ST_STREAM_RUN = 3'd1;
localparam [2:0] ST_CLR_DONE   = 3'd2;
localparam [2:0] ST_SPI_CFG    = 3'd3;
localparam [2:0] ST_SPI_POLL   = 3'd4;
localparam [2:0] ST_SPI_FINISH = 3'd5;
localparam [2:0] ST_HOLD       = 3'd6;

// AXI4-Lite Transaction Sub-States
localparam [1:0] AXIL_IDLE = 2'd0;
localparam [1:0] AXIL_WR   = 2'd1;
localparam [1:0] AXIL_WR_B = 2'd2;
localparam [1:0] AXIL_RD   = 2'd3;

// ROM Beat Counts (4x8x4, TK=2, bias_en=1, ReLU, M0=1, shift=0)
localparam [3:0] W_BEAT_CNT   = 4'd12;
localparam [3:0] ACT_BEAT_CNT = 4'd8;
localparam [2:0] OUT_BEAT_CNT = 3'd4;

// ------------------------------------------------------------------------
// Internal Signal Declarations
// ------------------------------------------------------------------------
// Reset & Rerun Button Synchronizers (Power-On Reset + Active-High S1/S2)
(* syn_preserve = 1 *) reg [1:0] r_rst_sync   = 2'b00;
(* syn_preserve = 1 *) reg [1:0] r_rerun_sync = 2'b00;
reg [3:0]                        r_por_cnt    = 4'd0;
reg                              r_rerun_prev = 1'b0;
wire                             w_rst_n;
wire                             w_rerun_rise;

// Main Sequencer & AXI4-Lite Master Registers
reg [2:0]          r_state;
reg [1:0]          r_axil_st;
reg [2:0]          r_step_idx;
reg                r_aw_done;
reg                r_w_done;
reg                r_axil_target_spi;
reg                r_axil_awvalid;
reg [AXIL_AW-1:0]  r_axil_awaddr;
reg                r_axil_wvalid;
reg [AXIL_DW-1:0]  r_axil_wdata;
reg                r_axil_bready;
reg                r_axil_arvalid;
reg [AXIL_AW-1:0]  r_axil_araddr;
reg                r_axil_rready;

// ROM Stream Indices & Checker Registers
reg [3:0]          r_w_idx;
reg [3:0]          r_act_idx;
reg [2:0]          r_out_idx;
reg                r_mismatch;
reg [STREAM_W-1:0] r_last_out_beat;
reg                r_led_done;
reg                r_led_pass;
reg                r_led_fail;

// Combinational ROM Readouts
reg [STREAM_W-1:0] c_w_tdata;
reg                c_w_tlast;
reg                c_w_tuser;
reg [STREAM_W-1:0] c_act_tdata;
reg                c_act_tlast;
reg [STREAM_W-1:0] c_exp_tdata;
reg                c_exp_tlast;
reg [AXIL_AW-1:0]  c_cfg_addr;
reg [AXIL_DW-1:0]  c_cfg_data;

// AXI4-Lite Multiplexed Slave Responses
wire               w_acc_awready;
wire               w_acc_wready;
wire               w_acc_bvalid;
wire [1:0]         w_acc_bresp;
wire               w_acc_arready;
wire               w_acc_rvalid;
wire [AXIL_DW-1:0] w_acc_rdata;
wire [1:0]         w_acc_rresp;

wire               w_spi_awready;
wire               w_spi_wready;
wire               w_spi_bvalid;
wire [1:0]         w_spi_bresp;
wire               w_spi_arready;
wire               w_spi_rvalid;
wire [AXIL_DW-1:0] w_spi_rdata;
wire [1:0]         w_spi_rresp;

wire               w_sel_awready;
wire               w_sel_wready;
wire               w_sel_bvalid;
wire               w_sel_arready;
wire               w_sel_rvalid;
wire [AXIL_DW-1:0] w_sel_rdata;

// Accelerator Stream & Status Wires
wire               w_act_tvalid;
wire               w_act_tready;
wire               w_w_tvalid;
wire               w_w_tready;
wire               w_out_tvalid;
wire               w_out_tlast;
wire [STREAM_W-1:0] w_out_tdata;
wire               w_out_tready;
wire               w_accel_done_irq;
wire               w_accel_busy;
wire               w_spi_irq;

// Lint sink for unused response/status outputs
/* verilator lint_off UNUSED */
wire               w_unused_demo_sig;
/* verilator lint_on UNUSED */

// ------------------------------------------------------------------------
// Continuous Assignments
// ------------------------------------------------------------------------
assign w_rst_n      = (r_por_cnt == 4'd15) && !r_rst_sync[1];
assign w_rerun_rise = r_rerun_sync[1] && !r_rerun_prev;

assign w_sel_awready = r_axil_target_spi ? w_spi_awready : w_acc_awready;
assign w_sel_wready  = r_axil_target_spi ? w_spi_wready  : w_acc_wready;
assign w_sel_bvalid  = r_axil_target_spi ? w_spi_bvalid  : w_acc_bvalid;
assign w_sel_arready = r_axil_target_spi ? w_spi_arready : w_acc_arready;
assign w_sel_rvalid  = r_axil_target_spi ? w_spi_rvalid  : w_acc_rvalid;
assign w_sel_rdata   = r_axil_target_spi ? w_spi_rdata   : w_acc_rdata;

assign w_w_tvalid   = (r_state == ST_STREAM_RUN) && (r_w_idx < W_BEAT_CNT);
assign w_act_tvalid = (r_state == ST_STREAM_RUN) && (r_act_idx < ACT_BEAT_CNT);
assign w_out_tready = (r_state == ST_STREAM_RUN);

assign o_led_done = r_led_done;
assign o_led_pass = r_led_pass;
assign o_led_fail = r_led_fail;

assign w_unused_demo_sig = &{1'b0, w_acc_bresp, w_acc_rresp, w_acc_rdata,
                             w_spi_bresp, w_spi_rresp, w_accel_busy, w_spi_irq};

// ------------------------------------------------------------------------
// Combinational & Sequential always Blocks
// ------------------------------------------------------------------------
// Weight & Bias ROM (4 bias beats tuser=1 + 8 weight beats tuser=0)
always @(*) begin
    c_w_tdata = 32'h0000_0000;
    c_w_tlast = 1'b0;
    c_w_tuser = 1'b0;
    case (r_w_idx)
        4'd0  : begin c_w_tuser = 1'b1; c_w_tdata = 32'h0000_000A; end
        4'd1  : begin c_w_tuser = 1'b1; c_w_tdata = 32'hFFFF_FFE7; end
        4'd2  : begin c_w_tuser = 1'b1; c_w_tdata = 32'h0000_0028; end
        4'd3  : begin c_w_tuser = 1'b1; c_w_tdata = 32'hFFFF_FFF1; end
        4'd4  : begin c_w_tdata = 32'h0002_FF01; end
        4'd5  : begin c_w_tdata = 32'h03FF_0102; end
        4'd6  : begin c_w_tdata = 32'hFE01_02FF; end
        4'd7  : begin c_w_tdata = 32'h01FE_0300; end
        4'd8  : begin c_w_tdata = 32'h0201_FE03; end
        4'd9  : begin c_w_tdata = 32'hFF03_01FE; end
        4'd10 : begin c_w_tdata = 32'h04FF_0001; end
        4'd11 : begin c_w_tlast = 1'b1; c_w_tdata = 32'h0102_FD02; end
        default : begin c_w_tdata = 32'h0000_0000; end
    endcase
end

// Activation ROM (8 beats across TK=2, Mtile=4)
always @(*) begin
    c_act_tdata = 32'h0000_0000;
    c_act_tlast = 1'b0;
    case (r_act_idx)
        4'd0 : begin c_act_tdata = 32'h0403_0201; end
        4'd1 : begin c_act_tdata = 32'h08FA_04FE; end
        4'd2 : begin c_act_tdata = 32'hFDFD_0303; end
        4'd3 : begin c_act_tdata = 32'hFE04_FB0A; end
        4'd4 : begin c_act_tdata = 32'h0807_0605; end
        4'd5 : begin c_act_tdata = 32'hF905_FD01; end
        4'd6 : begin c_act_tdata = 32'hFEFE_0202; end
        4'd7 : begin c_act_tlast = 1'b1; c_act_tdata = 32'hFF02_FC08; end
        default : begin c_act_tdata = 32'h0000_0000; end
    endcase
end

// Expected Golden Output ROM (4 quantized ReLU INT8x4 beats)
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

// AXI4-Lite Configuration Command Table (Accelerator & SPI)
always @(*) begin
    c_cfg_addr = 6'h00;
    c_cfg_data = 32'h0000_0000;
    if (r_state == ST_CFG_ACCEL) begin
        case (r_step_idx)
            3'd0 : begin c_cfg_addr = 6'h08; c_cfg_data = 32'h0000_0402; end // TILE_CFG
            3'd1 : begin c_cfg_addr = 6'h0C; c_cfg_data = 32'h0000_0005; end // PPU_CFG
            3'd2 : begin c_cfg_addr = 6'h10; c_cfg_data = 32'h0000_0001; end // QUANT_CFG
            3'd3 : begin c_cfg_addr = 6'h1C; c_cfg_data = 32'h0000_0101; end // TILE_CNT
            3'd4 : begin c_cfg_addr = 6'h00; c_cfg_data = 32'h0000_0001; end // CTRL Start
            default : begin c_cfg_addr = 6'h00; c_cfg_data = 32'h0000_0000; end
        endcase
    end else if (r_state == ST_CLR_DONE) begin
        c_cfg_addr = 6'h00;
        c_cfg_data = 32'h0000_0004; // CTRL done_clear
    end else if (r_state == ST_SPI_CFG) begin
        case (r_step_idx)
            3'd0 : begin c_cfg_addr = 6'h08; c_cfg_data = 32'h0000_0004; end // 5 MHz SCLK
            3'd1 : begin c_cfg_addr = 6'h00; c_cfg_data = 32'h0000_0006; end // cs_n=0, Mode 0
            3'd2 : begin
                c_cfg_addr = 6'h0C;
                c_cfg_data = {24'd0, (r_led_pass ? 8'hAA : 8'hEE)};
            end
            3'd3 : begin c_cfg_addr = 6'h0C; c_cfg_data = {24'd0, r_last_out_beat[7:0]};   end
            3'd4 : begin c_cfg_addr = 6'h0C; c_cfg_data = {24'd0, r_last_out_beat[15:8]};  end
            3'd5 : begin c_cfg_addr = 6'h0C; c_cfg_data = {24'd0, r_last_out_beat[23:16]}; end
            3'd6 : begin c_cfg_addr = 6'h0C; c_cfg_data = {24'd0, r_last_out_beat[31:24]}; end
            default : begin c_cfg_addr = 6'h00; c_cfg_data = 32'h0000_0005; end
        endcase
    end else if (r_state == ST_SPI_FINISH) begin
        c_cfg_addr = 6'h00;
        c_cfg_data = 32'h0000_0005; // cs_n=1, aux_dc=0, aux_rst_n=1
    end
end

// 2-FF External Button Synchronizers & Power-On Reset Counter
always @(posedge i_clk) begin
    r_rst_sync   <= {r_rst_sync[0], i_btn_rst};
    r_rerun_sync <= {r_rerun_sync[0], i_btn_rerun};
    r_rerun_prev <= r_rerun_sync[1];
    if (r_rst_sync[1]) begin
        r_por_cnt <= 4'd0;
    end else if (r_por_cnt != 4'd15) begin
        r_por_cnt <= r_por_cnt + 4'd1;
    end
end

// Main Stage 1.5 Bring-Up Sequencer & Hardware Scoreboard
always @(posedge i_clk) begin
    if (!w_rst_n) begin
        r_state           <= ST_CFG_ACCEL;
        r_axil_st         <= AXIL_IDLE;
        r_step_idx        <= 3'd0;
        r_aw_done         <= 1'b0;
        r_w_done          <= 1'b0;
        r_axil_target_spi <= 1'b0;
        r_axil_awvalid    <= 1'b0;
        r_axil_awaddr     <= 6'h00;
        r_axil_wvalid     <= 1'b0;
        r_axil_wdata      <= 32'h0000_0000;
        r_axil_bready     <= 1'b0;
        r_axil_arvalid    <= 1'b0;
        r_axil_araddr     <= 6'h00;
        r_axil_rready     <= 1'b0;
        r_w_idx           <= 4'd0;
        r_act_idx         <= 4'd0;
        r_out_idx         <= 3'd0;
        r_mismatch        <= 1'b0;
        r_last_out_beat   <= 32'h0000_0000;
        r_led_done        <= 1'b0;
        r_led_pass        <= 1'b0;
        r_led_fail        <= 1'b0;
    end else begin
        case (r_state)
            ST_CFG_ACCEL : begin
                r_axil_target_spi <= 1'b0;
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_axil_awvalid <= 1'b1;
                        r_axil_awaddr  <= c_cfg_addr;
                        r_axil_wvalid  <= 1'b1;
                        r_axil_wdata   <= c_cfg_data;
                        r_axil_bready  <= 1'b1;
                        r_aw_done      <= 1'b0;
                        r_w_done       <= 1'b0;
                        r_axil_st      <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_axil_awvalid && w_sel_awready) begin
                            r_axil_awvalid <= 1'b0;
                            r_aw_done      <= 1'b1;
                        end
                        if (r_axil_wvalid && w_sel_wready) begin
                            r_axil_wvalid <= 1'b0;
                            r_w_done      <= 1'b1;
                        end
                        if ((r_aw_done || (r_axil_awvalid && w_sel_awready)) &&
                            (r_w_done  || (r_axil_wvalid  && w_sel_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_sel_bvalid && r_axil_bready) begin
                            r_axil_bready <= 1'b0;
                            r_axil_st     <= AXIL_IDLE;
                            if (r_step_idx == 3'd4) begin
                                r_step_idx <= 3'd0;
                                r_w_idx    <= 4'd0;
                                r_act_idx  <= 4'd0;
                                r_out_idx  <= 3'd0;
                                r_mismatch <= 1'b0;
                                r_state    <= ST_STREAM_RUN;
                            end else begin
                                r_step_idx <= r_step_idx + 3'd1;
                            end
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_STREAM_RUN : begin
                if (w_w_tvalid && w_w_tready) begin
                    r_w_idx <= r_w_idx + 4'd1;
                end
                if (w_act_tvalid && w_act_tready) begin
                    r_act_idx <= r_act_idx + 4'd1;
                end
                if (w_out_tvalid && w_out_tready) begin
                    if ((r_out_idx >= OUT_BEAT_CNT) ||
                        (w_out_tdata != c_exp_tdata) ||
                        (w_out_tlast != c_exp_tlast)) begin
                        r_mismatch <= 1'b1;
                    end
                    r_last_out_beat <= w_out_tdata;
                    if (r_out_idx < OUT_BEAT_CNT) begin
                        r_out_idx <= r_out_idx + 3'd1;
                    end
                end
                if ((r_w_idx == W_BEAT_CNT) && (r_act_idx == ACT_BEAT_CNT) &&
                    (r_out_idx == OUT_BEAT_CNT) && w_accel_done_irq) begin
                    r_led_done <= 1'b1;
                    r_led_pass <= !r_mismatch;
                    r_led_fail <= r_mismatch;
                    r_step_idx <= 3'd0;
                    r_axil_st  <= AXIL_IDLE;
                    r_state    <= ST_CLR_DONE;
                end
            end

            ST_CLR_DONE : begin
                r_axil_target_spi <= 1'b0;
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_axil_awvalid <= 1'b1;
                        r_axil_awaddr  <= c_cfg_addr;
                        r_axil_wvalid  <= 1'b1;
                        r_axil_wdata   <= c_cfg_data;
                        r_axil_bready  <= 1'b1;
                        r_aw_done      <= 1'b0;
                        r_w_done       <= 1'b0;
                        r_axil_st      <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_axil_awvalid && w_sel_awready) begin
                            r_axil_awvalid <= 1'b0;
                            r_aw_done      <= 1'b1;
                        end
                        if (r_axil_wvalid && w_sel_wready) begin
                            r_axil_wvalid <= 1'b0;
                            r_w_done      <= 1'b1;
                        end
                        if ((r_aw_done || (r_axil_awvalid && w_sel_awready)) &&
                            (r_w_done  || (r_axil_wvalid  && w_sel_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_sel_bvalid && r_axil_bready) begin
                            r_axil_bready     <= 1'b0;
                            r_axil_st         <= AXIL_IDLE;
                            r_step_idx        <= 3'd0;
                            r_axil_target_spi <= 1'b1;
                            r_state           <= ST_SPI_CFG;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_SPI_CFG : begin
                r_axil_target_spi <= 1'b1;
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_axil_awvalid <= 1'b1;
                        r_axil_awaddr  <= c_cfg_addr;
                        r_axil_wvalid  <= 1'b1;
                        r_axil_wdata   <= c_cfg_data;
                        r_axil_bready  <= 1'b1;
                        r_aw_done      <= 1'b0;
                        r_w_done       <= 1'b0;
                        r_axil_st      <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_axil_awvalid && w_sel_awready) begin
                            r_axil_awvalid <= 1'b0;
                            r_aw_done      <= 1'b1;
                        end
                        if (r_axil_wvalid && w_sel_wready) begin
                            r_axil_wvalid <= 1'b0;
                            r_w_done      <= 1'b1;
                        end
                        if ((r_aw_done || (r_axil_awvalid && w_sel_awready)) &&
                            (r_w_done  || (r_axil_wvalid  && w_sel_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_sel_bvalid && r_axil_bready) begin
                            r_axil_bready <= 1'b0;
                            r_axil_st     <= AXIL_IDLE;
                            if (r_step_idx == 3'd6) begin
                                r_step_idx <= 3'd0;
                                r_state    <= ST_SPI_POLL;
                            end else begin
                                r_step_idx <= r_step_idx + 3'd1;
                            end
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_SPI_POLL : begin
                r_axil_target_spi <= 1'b1;
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_axil_arvalid <= 1'b1;
                        r_axil_araddr  <= 6'h04; // SPI_STATUS
                        r_axil_rready  <= 1'b1;
                        r_axil_st      <= AXIL_RD;
                    end
                    AXIL_RD : begin
                        if (r_axil_arvalid && w_sel_arready) begin
                            r_axil_arvalid <= 1'b0;
                        end
                        if (w_sel_rvalid && r_axil_rready) begin
                            r_axil_rready <= 1'b0;
                            r_axil_st     <= AXIL_IDLE;
                            if (!w_sel_rdata[6] && w_sel_rdata[1]) begin
                                r_state <= ST_SPI_FINISH;
                            end
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_SPI_FINISH : begin
                r_axil_target_spi <= 1'b1;
                case (r_axil_st)
                    AXIL_IDLE : begin
                        r_axil_awvalid <= 1'b1;
                        r_axil_awaddr  <= c_cfg_addr;
                        r_axil_wvalid  <= 1'b1;
                        r_axil_wdata   <= c_cfg_data;
                        r_axil_bready  <= 1'b1;
                        r_aw_done      <= 1'b0;
                        r_w_done       <= 1'b0;
                        r_axil_st      <= AXIL_WR;
                    end
                    AXIL_WR : begin
                        if (r_axil_awvalid && w_sel_awready) begin
                            r_axil_awvalid <= 1'b0;
                            r_aw_done      <= 1'b1;
                        end
                        if (r_axil_wvalid && w_sel_wready) begin
                            r_axil_wvalid <= 1'b0;
                            r_w_done      <= 1'b1;
                        end
                        if ((r_aw_done || (r_axil_awvalid && w_sel_awready)) &&
                            (r_w_done  || (r_axil_wvalid  && w_sel_wready))) begin
                            r_axil_st <= AXIL_WR_B;
                        end
                    end
                    AXIL_WR_B : begin
                        if (w_sel_bvalid && r_axil_bready) begin
                            r_axil_bready <= 1'b0;
                            r_axil_st     <= AXIL_IDLE;
                            r_state       <= ST_HOLD;
                        end
                    end
                    default : r_axil_st <= AXIL_IDLE;
                endcase
            end

            ST_HOLD : begin
                if (w_rerun_rise) begin
                    r_led_done        <= 1'b0;
                    r_led_pass        <= 1'b0;
                    r_led_fail        <= 1'b0;
                    r_step_idx        <= 3'd0;
                    r_axil_st         <= AXIL_IDLE;
                    r_axil_target_spi <= 1'b0;
                    r_state           <= ST_CFG_ACCEL;
                end
            end

            default : begin
                r_state <= ST_HOLD;
            end
        endcase
    end
end

// ------------------------------------------------------------------------
// Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------
// Module 12: 2D Systolic Array AI Accelerator (N=4 for Tang Primer 25K)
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
    .i_s_axil_awvalid    (r_axil_awvalid && !r_axil_target_spi),
    .o_s_axil_awready    (w_acc_awready),
    .i_s_axil_wvalid     (r_axil_wvalid && !r_axil_target_spi),
    .o_s_axil_wready     (w_acc_wready),
    .o_s_axil_bvalid     (w_acc_bvalid),
    .i_s_axil_bready     (r_axil_bready && !r_axil_target_spi),
    .i_s_axil_arvalid    (r_axil_arvalid && !r_axil_target_spi),
    .o_s_axil_arready    (w_acc_arready),
    .o_s_axil_rvalid     (w_acc_rvalid),
    .i_s_axil_rready     (r_axil_rready && !r_axil_target_spi),
    .i_s_axis_act_tvalid (w_act_tvalid),
    .i_s_axis_act_tlast  (c_act_tlast),
    .o_s_axis_act_tready (w_act_tready),
    .i_s_axis_w_tvalid   (w_w_tvalid),
    .i_s_axis_w_tlast    (c_w_tlast),
    .i_s_axis_w_tuser    (c_w_tuser),
    .o_s_axis_w_tready   (w_w_tready),
    .o_m_axis_out_tvalid (w_out_tvalid),
    .o_m_axis_out_tlast  (w_out_tlast),
    .i_m_axis_out_tready (w_out_tready),
    .i_s_axil_awaddr     (r_axil_awaddr),
    .i_s_axil_wdata      (r_axil_wdata),
    .i_s_axil_wstrb      (4'hF),
    .i_s_axil_araddr     (r_axil_araddr),
    .i_s_axis_act_tdata  (c_act_tdata),
    .i_s_axis_w_tdata    (c_w_tdata),
    .o_s_axil_rdata      (w_acc_rdata),
    .o_m_axis_out_tdata  (w_out_tdata),
    .o_s_axil_bresp      (w_acc_bresp),
    .o_s_axil_rresp      (w_acc_rresp),
    .o_done_irq          (w_accel_done_irq),
    .o_busy_flag         (w_accel_busy)
);

// Module 16: Standalone AXI4-Lite SPI Master Peripheral IP
axi_lite_spi_master #(
    .AXIL_AW    (AXIL_AW),
    .AXIL_DW    (AXIL_DW),
    .DIV_W      (16),
    .SPI_W      (8),
    .SPI_FIFO_D (SPI_FIFO_D)
) u_spi (
    .i_clk            (i_clk),
    .i_rst_n          (w_rst_n),
    .i_s_axil_awvalid (r_axil_awvalid && r_axil_target_spi),
    .o_s_axil_awready (w_spi_awready),
    .i_s_axil_wvalid  (r_axil_wvalid && r_axil_target_spi),
    .o_s_axil_wready  (w_spi_wready),
    .o_s_axil_bvalid  (w_spi_bvalid),
    .i_s_axil_bready  (r_axil_bready && r_axil_target_spi),
    .i_s_axil_arvalid (r_axil_arvalid && r_axil_target_spi),
    .o_s_axil_arready (w_spi_arready),
    .o_s_axil_rvalid  (w_spi_rvalid),
    .i_s_axil_rready  (r_axil_rready && r_axil_target_spi),
    .i_s_axil_awaddr  (r_axil_awaddr),
    .i_s_axil_wdata   (r_axil_wdata),
    .i_s_axil_wstrb   (4'hF),
    .i_s_axil_araddr  (r_axil_araddr),
    .i_spi_miso       (i_spi_miso),
    .o_s_axil_rdata   (w_spi_rdata),
    .o_spi_sclk       (o_spi_sclk),
    .o_spi_mosi       (o_spi_mosi),
    .o_s_axil_bresp   (w_spi_bresp),
    .o_s_axil_rresp   (w_spi_rresp),
    .o_spi_cs_n       (o_spi_cs_n),
    .o_aux_dc         (o_spi_aux_dc),
    .o_aux_rst_n      (o_spi_aux_rst_n),
    .o_spi_irq        (w_spi_irq)
);

// ------------------------------------------------------------------------
// endmodule & Nettype Restore
// ------------------------------------------------------------------------
endmodule
`default_nettype wire
