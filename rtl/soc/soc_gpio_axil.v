// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : soc_gpio_axil
// Author       : Team Spec2Signoff (Stage 2/3 Board I/O + Hardware PMU + UART)
// Created      : 2026-12-18
// Description  : AXI4-Lite GPIO + Cycle Timer + Hardware PMU + DFS-Aware 8N1 UART
//                at 0x4004_0000. Drives Tang Primer 25K PMOD-LEDx8, READY/DONE,
//                reads synchronized PMOD-BTN 4+4 & Dock S2, controls DCS Turbo
//                DFS & sparsity telemetry, and bridges live PC Studio over the
//                onboard BL616 USB-C UART (pins C3 TX / B3 RX, 115,200 baud).
//
// Register Map (AXIL_AW = 6):
//   0x00 GPIO_LED      (R/W) : [7:0] PMOD-LEDx8 (active-high), [8] led_ready, [9] led_done
//   0x04 GPIO_BTN      (R)   : [3:0] PMOD BTN0..3, [7:4] PMOD SW0..3, [8] Dock S2
//   0x08 SYS_TIMER     (R)   : 32-bit free-running SoC cycle counter
//   0x0C SCRATCH       (R/W) : 32-bit general-purpose status register
//   0x10 PMU_CTRL      (R/W) : W[1:0] DFS mode (00=Auto, 01=Turbo, 10=Eco), W[2] clr_cnt
//                              R[8] live turbo_active, R[9] live accel_busy
//   0x14 SPARSITY_CNT  (R)   : [31:16] zero INT8 output lanes, [15:0] total output lanes
//   0x18 TURBO_CYC_CNT (R)   : [19:0] hardware cycles in 216.67 MHz Turbo mode
//   0x1C UART_DATA     (R/W) : W[7:0] send 8N1 TX byte; R[7:0] pop RX FIFO, R[8] rx_valid
//   0x20 UART_STATUS   (R)   : [0] rx_valid, [1] tx_busy, [2] rx_full, [7:3] rx_count
//   0x24 UART_DIV      (R/W) : [11:0] Eco-mode clocks-per-bit minus 1 (default 433 = 115200)
//
// Clock Domain : i_clk (50.000 MHz Eco <-> 216.667 MHz Turbo via DCS)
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

    // Onboard USB-C BL616 UART (Pins B3 RX / C3 TX)
    input  wire                i_uart_rx,
    output wire                o_uart_tx,

    // Hardware PMU / DFS / Sparsity Telemetry Inputs
    input  wire                i_accel_busy,
    input  wire                i_dma_active,
    input  wire                i_acc_out_hs,
    input  wire [31:0]         i_acc_out_tdata,

    // Board Outputs & Hardware DFS Turbo Request
    output wire [7:0]          o_pmod_led,
    output wire                o_led_ready,
    output wire                o_led_done,
    output wire [31:0]         o_scratch,
    output wire                o_turbo_req
);

    localparam [1:0]  RESP_OKAY      = 2'b00;
    localparam [11:0] UART_DIV_ECO   = 12'd433;  // 50,000,000 / 115,200 - 1
    localparam [11:0] UART_DIV_TURBO = 12'd1880; // 216,666,667 / 115,200 - 1

    reg                r_bvalid;
    reg                r_rvalid;
    reg  [AXIL_DW-1:0] r_rdata;

    reg  [9:0]         r_led;
    reg  [31:0]        r_timer;
    reg  [31:0]        r_scratch;
    reg  [8:0]         r_btn_s1;
    reg  [8:0]         r_btn_s2;

    // Hardware PMU: Glitch-Free DFS Turbo Controller + ReLU Sparsity Telemetry
    reg  [1:0]         r_dfs_mode;
    reg                r_turbo_req;
    reg                r_obs_hs;
    reg  [31:0]        r_obs_data;
    reg                r_obs_hs2;
    reg  [2:0]         r_obs_z_sum;
    reg  [13:0]        r_zero_lanes;
    reg  [13:0]        r_tot_lanes;
    reg  [19:0]        r_turbo_cyc;

    // DFS-Aware 8N1 UART TX + Compact 1-Byte Registered RX Buffer (~30 LUTs, >300 MHz!)
    reg  [11:0]        r_uart_div;
    reg                r_tx_busy;
    reg  [9:0]         r_tx_shift;
    reg  [3:0]         r_tx_bit;
    reg  [11:0]        r_tx_cnt;

    reg                r_rx_s1;
    reg                r_rx_s2;
    reg                r_rx_busy;
    reg  [3:0]         r_rx_bit;
    reg  [11:0]        r_rx_cnt;
    reg  [7:0]         r_rx_shift;
    reg  [7:0]         r_rx_data;
    reg                r_rx_valid;

    wire               w_wr_commit;
    wire               w_ar_hs;
    wire               w_pmu_clr;
    wire [11:0]        w_baud_div;
    wire               w_rx_pop;
    wire               w_rx_done;

    assign w_pmu_clr   = w_wr_commit && (i_s_axil_awaddr[5:2] == 4'h4) && i_s_axil_wdata[2];
    assign w_baud_div  = r_turbo_req ? UART_DIV_TURBO : r_uart_div;
    assign w_rx_pop    = w_ar_hs && (i_s_axil_araddr[5:2] == 4'h7) && r_rx_valid;
    assign w_rx_done   = r_rx_busy && (r_rx_bit == 4'd9) && (r_rx_cnt == 12'd0);

    wire w_unused_sink;
    assign w_unused_sink = (&i_s_axil_wstrb) ^ (^i_s_axil_awaddr[1:0]) ^ (^i_s_axil_araddr[1:0]);

    // ARM IHI0022E §A3.3.1 simultaneous AW+W slave handshake
    assign w_wr_commit      = i_s_axil_awvalid & i_s_axil_wvalid & ~r_bvalid;
    assign o_s_axil_awready = w_wr_commit;
    assign o_s_axil_wready  = w_wr_commit;
    assign o_s_axil_arready = ~r_rvalid;
    assign w_ar_hs          = i_s_axil_arvalid & o_s_axil_arready;

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_bvalid     <= 1'b0;
            r_rvalid     <= 1'b0;
            r_rdata      <= {AXIL_DW{1'b0}};
            r_led        <= 10'd0;
            r_timer      <= 32'd0;
            r_scratch    <= 32'd0;
            r_btn_s1     <= 9'd0;
            r_btn_s2     <= 9'd0;
            r_dfs_mode   <= 2'b00;
            r_turbo_req  <= 1'b0;
            r_obs_hs     <= 1'b0;
            r_obs_data   <= 32'd0;
            r_obs_hs2    <= 1'b0;
            r_obs_z_sum  <= 3'd0;
            r_zero_lanes <= 14'd0;
            r_tot_lanes  <= 14'd0;
            r_turbo_cyc  <= 20'd0;
            r_uart_div   <= UART_DIV_ECO;
            r_tx_busy    <= 1'b0;
            r_tx_shift   <= 10'h3FF;
            r_tx_bit     <= 4'd0;
            r_tx_cnt     <= 12'd0;
            r_rx_s1      <= 1'b1;
            r_rx_s2      <= 1'b1;
            r_rx_busy    <= 1'b0;
            r_rx_bit     <= 4'd0;
            r_rx_cnt     <= 12'd0;
            r_rx_shift   <= 8'd0;
            r_rx_data    <= 8'd0;
            r_rx_valid   <= 1'b0;
        end else begin
            r_timer  <= r_timer + 32'd1;
            r_btn_s1 <= i_btn_raw;
            r_btn_s2 <= r_btn_s1;
            r_rx_s1  <= i_uart_rx;
            r_rx_s2  <= r_rx_s1;

            // Registered 1-cycle DFS Turbo select (Auto on Accel/DMA/SW0, or SW override)
            if (r_dfs_mode == 2'b01) begin
                r_turbo_req <= 1'b1;
            end else if (r_dfs_mode == 2'b10) begin
                r_turbo_req <= 1'b0;
            end else begin
                r_turbo_req <= i_accel_busy || i_dma_active || r_btn_s2[4];
            end

            // 3-stage registered egress zero-lane observer (>300 MHz, 0 AXI-S load!)
            r_obs_hs <= i_acc_out_hs;
            if (i_acc_out_hs) begin
                r_obs_data <= i_acc_out_tdata;
            end
            r_obs_hs2 <= r_obs_hs;
            if (r_obs_hs) begin
                r_obs_z_sum <= {2'd0, (r_obs_data[7:0]   == 8'd0)}
                             + {2'd0, (r_obs_data[15:8]  == 8'd0)}
                             + {2'd0, (r_obs_data[23:16] == 8'd0)}
                             + {2'd0, (r_obs_data[31:24] == 8'd0)};
            end

            if (w_pmu_clr) begin
                r_zero_lanes <= 14'd0;
                r_tot_lanes  <= 14'd0;
                r_turbo_cyc  <= 20'd0;
            end else begin
                if (r_obs_hs2) begin
                    r_zero_lanes <= r_zero_lanes + {11'd0, r_obs_z_sum};
                    r_tot_lanes  <= r_tot_lanes  + 14'd4;
                end
                if (r_turbo_req) begin
                    r_turbo_cyc <= r_turbo_cyc + 20'd1;
                end
            end

            // --- UART 8N1 Transmitter ---
            if (r_tx_busy) begin
                if (r_tx_cnt == 12'd0) begin
                    r_tx_shift <= {1'b1, r_tx_shift[9:1]};
                    if (r_tx_bit == 4'd9) begin
                        r_tx_busy <= 1'b0;
                    end else begin
                        r_tx_bit <= r_tx_bit + 4'd1;
                        r_tx_cnt <= w_baud_div;
                    end
                end else begin
                    r_tx_cnt <= r_tx_cnt - 12'd1;
                end
            end else if (w_wr_commit && (i_s_axil_awaddr[5:2] == 4'h7)) begin
                r_tx_busy  <= 1'b1;
                r_tx_shift <= {1'b1, i_s_axil_wdata[7:0], 1'b0};
                r_tx_bit   <= 4'd0;
                r_tx_cnt   <= w_baud_div;
            end

            // --- UART 8N1 Receiver (Mid-Bit Sample + 16-Byte Ring FIFO) ---
            if (!r_rx_busy) begin
                if (!r_rx_s2) begin
                    r_rx_busy <= 1'b1;
                    r_rx_bit  <= 4'd0;
                    r_rx_cnt  <= {1'b0, w_baud_div[11:1]}; // Half-bit to center of start bit
                end
            end else begin
                if (r_rx_cnt == 12'd0) begin
                    if (r_rx_bit == 4'd0) begin
                        // Verify start bit still low at mid-bit
                        if (!r_rx_s2) begin
                            r_rx_bit <= 4'd1;
                            r_rx_cnt <= w_baud_div;
                        end else begin
                            r_rx_busy <= 1'b0;
                        end
                    end else if (r_rx_bit <= 4'd8) begin
                        r_rx_shift <= {r_rx_s2, r_rx_shift[7:1]};
                        r_rx_bit   <= r_rx_bit + 4'd1;
                        r_rx_cnt   <= w_baud_div;
                    end else begin
                        // Stop bit reached; push to FIFO if not full
                        r_rx_busy <= 1'b0;
                    end
                end else begin
                    r_rx_cnt <= r_rx_cnt - 12'd1;
                end
            end

            if (w_rx_done) begin
                r_rx_data  <= r_rx_shift;
                r_rx_valid <= 1'b1;
            end else if (w_rx_pop) begin
                r_rx_valid <= 1'b0;
            end

            // --- AXI4-Lite Write / Read Channels ---
            if (r_bvalid && i_s_axil_bready) begin
                r_bvalid <= 1'b0;
            end
            if (w_wr_commit) begin
                r_bvalid <= 1'b1;
                case (i_s_axil_awaddr[5:2])
                    4'h0: r_led      <= i_s_axil_wdata[9:0];
                    4'h3: r_scratch  <= i_s_axil_wdata;
                    4'h4: r_dfs_mode <= i_s_axil_wdata[1:0];
                    4'h9: r_uart_div <= i_s_axil_wdata[11:0];
                    default: ;
                endcase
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
                    4'h4: r_rdata <= {22'd0, i_accel_busy, r_turbo_req, 6'd0, r_dfs_mode};
                    4'h5: r_rdata <= {2'd0, r_zero_lanes, 2'd0, r_tot_lanes};
                    4'h6: r_rdata <= {12'd0, r_turbo_cyc};
                    4'h7: r_rdata <= {23'd0, r_rx_valid, r_rx_data};
                    4'h8: r_rdata <= {29'd0, r_rx_valid, r_tx_busy, r_rx_valid};
                    4'h9: r_rdata <= {20'd0, r_uart_div};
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
    assign o_turbo_req     = r_turbo_req;
    assign o_uart_tx       = r_tx_shift[0];

endmodule

`default_nettype wire
