`timescale 1ns / 1ps
`default_nettype none

module spi_master_core #(
    parameter integer DIV_W = 16,
    parameter integer SPI_W = 8
) (
    input  wire                 i_clk,
    input  wire                 i_rst_n,

    input  wire                 r_tx_start,
    input  wire [DIV_W-1:0]     w_clk_div,
    input  wire                 w_cpol,
    input  wire                 w_cpha,
    input  wire [1:0]           w_sample_delay,
    output wire                 w_core_rx_done,
    output wire                 w_core_busy,

    input  wire [SPI_W-1:0]     r_tx_data,
    input  wire                 i_spi_miso,

    output wire                 o_spi_sclk,
    output wire                 o_spi_mosi,
    output wire [SPI_W-1:0]     w_core_rx_data
);

    localparam [1:0]           ST_IDLE        = 2'd0;
    localparam [1:0]           ST_SHIFT       = 2'd1;
    localparam [1:0]           ST_FINISH      = 2'd2;

    localparam integer         TOTAL_EDGES    = 2 * SPI_W;
    localparam integer         EDGE_W         = $clog2(TOTAL_EDGES);
    localparam integer         BIT_CNT_W      = $clog2(SPI_W + 1);

    localparam [31:0]          LAST_EDGE_32   = TOTAL_EDGES - 1;
    localparam [EDGE_W-1:0]    LAST_EDGE      = LAST_EDGE_32[EDGE_W-1:0];
    localparam [EDGE_W-1:0]    EDGE_ZERO      = {EDGE_W{1'b0}};
    localparam [EDGE_W-1:0]    EDGE_ONE       = {{(EDGE_W-1){1'b0}}, 1'b1};

    localparam [31:0]          SPI_W_32       = SPI_W;
    localparam [BIT_CNT_W-1:0] RX_DONE_CNT    = SPI_W_32[BIT_CNT_W-1:0];
    localparam [BIT_CNT_W-1:0] BIT_ZERO       = {BIT_CNT_W{1'b0}};
    localparam [BIT_CNT_W-1:0] BIT_ONE        = {{(BIT_CNT_W-1){1'b0}}, 1'b1};

    localparam [DIV_W-1:0]     DIV_ZERO       = {DIV_W{1'b0}};
    localparam [DIV_W-1:0]     DIV_ONE        = {{(DIV_W-1){1'b0}}, 1'b1};

    reg  [1:0]                  r_state;
    reg                         r_sclk;
    reg                         r_busy;
    reg                         r_rx_done;
    reg  [SPI_W-1:0]            r_rx_data;

    reg                         r_cpol;
    reg                         r_cpha;
    reg  [DIV_W-1:0]            r_eff_div;
    reg  [1:0]                  r_sample_delay;

    reg  [SPI_W-1:0]            r_tx_shreg;
    reg  [SPI_W-1:0]            r_rx_shreg;
    reg  [DIV_W-1:0]            r_div_cnt;
    reg  [EDGE_W-1:0]           r_edge_cnt;
    reg  [BIT_CNT_W-1:0]        r_rx_bit_cnt;
    reg                         r_first_edge;

    reg                         r_dly_active;
    reg  [1:0]                  r_dly_cnt;
    reg                         r_miso_ff1;
    reg                         r_miso_valid;

    wire [DIV_W-1:0]            w_eff_div_in;
    wire                        w_sample_rising;
    wire                        w_drive_rising;
    wire                        w_next_sclk;
    wire                        w_is_sample_edge;
    wire                        w_is_drive_edge;
    wire                        w_sclk_tick;

    assign w_eff_div_in     = (w_clk_div == DIV_ZERO) ? DIV_ONE : w_clk_div;

    assign w_sample_rising  = (r_cpol == r_cpha);
    assign w_drive_rising   = (r_cpol != r_cpha);
    assign w_next_sclk      = ~r_sclk;
    assign w_is_sample_edge = (w_next_sclk == w_sample_rising);
    assign w_is_drive_edge  = (w_next_sclk == w_drive_rising);
    assign w_sclk_tick      = (r_div_cnt == r_eff_div);

    assign o_spi_sclk       = r_sclk;
    assign o_spi_mosi       = r_tx_shreg[SPI_W-1];
    assign w_core_rx_data   = r_rx_data;
    assign w_core_rx_done   = r_rx_done;
    assign w_core_busy      = r_busy;

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_state        <= ST_IDLE;
            r_sclk         <= 1'b0;
            r_busy         <= 1'b0;
            r_rx_done      <= 1'b0;
            r_rx_data      <= {SPI_W{1'b0}};
            r_cpol         <= 1'b0;
            r_cpha         <= 1'b0;
            r_eff_div      <= DIV_ONE;
            r_sample_delay <= 2'd0;
            r_tx_shreg     <= {SPI_W{1'b0}};
            r_rx_shreg     <= {SPI_W{1'b0}};
            r_div_cnt      <= DIV_ZERO;
            r_edge_cnt     <= EDGE_ZERO;
            r_rx_bit_cnt   <= BIT_ZERO;
            r_first_edge   <= 1'b0;
            r_dly_active   <= 1'b0;
            r_dly_cnt      <= 2'd0;
            r_miso_ff1     <= 1'b0;
            r_miso_valid   <= 1'b0;
        end else begin

            r_rx_done <= 1'b0;

            if (r_dly_active) begin
                if (r_dly_cnt == 2'd0) begin
                    r_miso_ff1   <= i_spi_miso;
                    r_miso_valid <= 1'b1;
                    r_dly_active <= 1'b0;
                end else begin
                    r_dly_cnt    <= r_dly_cnt - 2'd1;
                end
            end

            if (r_miso_valid) begin
                r_rx_shreg   <= {r_rx_shreg[SPI_W-2:0], r_miso_ff1};
                r_rx_bit_cnt <= r_rx_bit_cnt + BIT_ONE;
                r_miso_valid <= 1'b0;
            end

            case (r_state)
                ST_IDLE: begin
                    r_sclk <= w_cpol;
                    r_busy <= 1'b0;

                    if (r_tx_start) begin
                        r_state        <= ST_SHIFT;
                        r_busy         <= 1'b1;
                        r_cpol         <= w_cpol;
                        r_cpha         <= w_cpha;
                        r_eff_div      <= w_eff_div_in;
                        r_sample_delay <= w_sample_delay;
                        r_sclk         <= w_cpol;
                        r_tx_shreg     <= r_tx_data;
                        r_rx_shreg     <= {SPI_W{1'b0}};
                        r_div_cnt      <= DIV_ZERO;
                        r_edge_cnt     <= EDGE_ZERO;
                        r_rx_bit_cnt   <= BIT_ZERO;
                        r_first_edge   <= w_cpha;
                        r_dly_active   <= 1'b0;
                        r_dly_cnt      <= 2'd0;
                        r_miso_valid   <= 1'b0;
                    end
                end

                ST_SHIFT: begin
                    if (w_sclk_tick) begin
                        r_div_cnt <= DIV_ZERO;
                        r_sclk    <= w_next_sclk;

                        if (w_is_sample_edge) begin
                            if (r_sample_delay == 2'd0) begin
                                r_miso_ff1   <= i_spi_miso;
                                r_miso_valid <= 1'b1;
                            end else begin
                                r_dly_active <= 1'b1;
                                r_dly_cnt    <= r_sample_delay - 2'd1;
                            end
                        end

                        if (w_is_drive_edge) begin
                            if (r_first_edge) begin
                                r_first_edge <= 1'b0;
                            end else if (r_edge_cnt != LAST_EDGE) begin
                                r_tx_shreg <= {r_tx_shreg[SPI_W-2:0], 1'b0};
                            end
                        end

                        if (r_edge_cnt == LAST_EDGE) begin
                            r_state <= ST_FINISH;
                        end else begin
                            r_edge_cnt <= r_edge_cnt + EDGE_ONE;
                        end
                    end else begin
                        r_div_cnt <= r_div_cnt + DIV_ONE;
                    end
                end

                ST_FINISH: begin

                    if (r_rx_bit_cnt == RX_DONE_CNT) begin
                        r_rx_data <= r_rx_shreg;
                        r_rx_done <= 1'b1;
                        r_busy    <= 1'b0;
                        r_state   <= ST_IDLE;
                    end
                end

                /* verilator coverage_off */
                default: begin
                    r_state <= ST_IDLE;
                    r_busy  <= 1'b0;
                end
                /* verilator coverage_on */
            endcase
        end
    end
endmodule

`default_nettype wire
