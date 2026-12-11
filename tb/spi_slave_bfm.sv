`timescale 1ns / 1ps
// Behavioral SPI Slave BFM supporting all 4 SPI Modes (0-3) for S1-S4 verification.
module spi_slave_bfm (
    input  wire       i_cpol,
    input  wire       i_cpha,
    input  wire       i_cs_n,
    input  wire       i_sclk,
    input  wire       i_mosi,
    output reg        o_miso,
    input  wire [7:0] i_tx_byte,
    output reg  [7:0] o_rx_byte,
    output reg        o_byte_valid
);
    reg [7:0] tx_shreg;
    reg [7:0] rx_shreg;
    integer   bit_cnt;
    reg       first_drive_skip;

    wire sample_on_rising = (i_cpol == i_cpha);

    initial begin
        o_miso           = 1'b0;
        o_rx_byte        = 8'h00;
        o_byte_valid     = 1'b0;
        tx_shreg         = 8'h00;
        rx_shreg         = 8'h00;
        bit_cnt          = 0;
        first_drive_skip = 1'b0;
    end

    // Load TX byte when CS asserts low
    always @(negedge i_cs_n) begin
        tx_shreg         = i_tx_byte;
        rx_shreg         = 8'h00;
        bit_cnt          = 0;
        o_byte_valid     = 1'b0;
        o_miso           = i_tx_byte[7];
        first_drive_skip = i_cpha;
    end

    always @(posedge i_sclk or negedge i_sclk) begin
        if (!i_cs_n) begin
            if ((i_sclk && sample_on_rising) || (!i_sclk && !sample_on_rising)) begin
                // Sample edge
                rx_shreg = {rx_shreg[6:0], i_mosi};
                bit_cnt  = bit_cnt + 1;
                if (bit_cnt == 8) begin
                    o_rx_byte    = rx_shreg;
                    o_byte_valid = 1'b1;
                    bit_cnt      = 0;
                    tx_shreg     = i_tx_byte;
                    if (!i_cpha) begin
                        // Prepare next byte on upcoming drive edge
                    end
                end else begin
                    o_byte_valid = 1'b0;
                end
            end else begin
                // Drive edge
                if (first_drive_skip) begin
                    first_drive_skip = 1'b0;
                end else begin
                    if (bit_cnt == 0) begin
                        tx_shreg = i_tx_byte;
                        o_miso   = tx_shreg[7];
                    end else begin
                        tx_shreg = {tx_shreg[6:0], 1'b0};
                        o_miso   = tx_shreg[7];
                    end
                end
            end
        end
    end
endmodule
