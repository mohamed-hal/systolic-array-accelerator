module spi_reg_file #(
    parameter AXIL_AW = 6,
    parameter AXIL_DW = 32,
    parameter DIV_W   = 16,
    parameter SPI_W   = 8
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // Register write bus from shared axi_lite_slave_if (M10)
    input  wire                   reg_wr_en,
    input  wire [AXIL_AW-1:0]     reg_wr_addr,
    input  wire [AXIL_DW-1:0]     reg_wr_data,
    input  wire [(AXIL_DW/8)-1:0] reg_wr_strb,

    // Register read bus & SLVERR flags to/from axi_lite_slave_if (M10)
    input  wire                   reg_rd_en,
    input  wire [AXIL_AW-1:0]     reg_rd_addr,
    output reg  [AXIL_DW-1:0]     reg_rd_data,
    output reg                    reg_wr_err,
    output reg                    reg_rd_err,

    // Live FIFO & SPI core status from M13 & M14
    input  wire                   tx_full,
    input  wire                   tx_empty,
    input  wire                   rx_full,
    input  wire                   rx_empty,
    input  wire [SPI_W-1:0]       rx_fifo_data,
    input  wire                   core_busy,
    input  wire                   core_rx_done,

    // 1-cycle FIFO strobes to M14 (TX & RX FIFOs)
    output reg                    tx_push,
    output wire [SPI_W-1:0]       tx_push_data,
    output reg                    rx_pop,

    // Configuration, IRQ status/mask & external pin controls
    output reg                    cfg_cpol,
    output reg                    cfg_cpha,
    output reg  [1:0]             cfg_dly,
    output reg  [DIV_W-1:0]       cfg_div,
    output reg                    spi_irq_en,
    output reg                    rx_overrun,
    output reg                    spi_cs_n,
    output reg                    aux_dc,
    output reg                    aux_rst_n
);

    // ------------------------------------------------------------------------
    // Register Address Map (Section 4.1)
    // ------------------------------------------------------------------------
    localparam [AXIL_AW-1:0] ADDR_SPI_CTRL    = 6'h00;
    localparam [AXIL_AW-1:0] ADDR_SPI_STATUS  = 6'h04;
    localparam [AXIL_AW-1:0] ADDR_SPI_CLK_DIV = 6'h08;
    localparam [AXIL_AW-1:0] ADDR_SPI_TX_DATA = 6'h0C;
    localparam [AXIL_AW-1:0] ADDR_SPI_RX_DATA = 6'h10;

    // Default clk_div = 124 (200 kHz @ 50 MHz for SD/TF Card wake-up)
    localparam integer       RST_DIV_INT = 124;
    localparam [DIV_W-1:0]   RST_CLK_DIV = RST_DIV_INT[DIV_W-1:0];

    // Silence intentional unused upper AXI-Lite data/strobe bits in Verilator -Wall
    /* verilator lint_off UNUSED */
    wire unused_axil_bits = &{1'b0, reg_wr_data[AXIL_DW-1:DIV_W], reg_wr_strb[(AXIL_DW/8)-1:2]};
    /* verilator lint_on UNUSED */

    // ------------------------------------------------------------------------
    // Merged Post-WSTRB Candidate Value for SPI_CLK_DIV (0x08)
    // ------------------------------------------------------------------------
    wire [DIV_W-1:0] next_clk_div;
    assign next_clk_div[7:0]       = reg_wr_strb[0] ? reg_wr_data[7:0]       : cfg_div[7:0];
    assign next_clk_div[DIV_W-1:8] = reg_wr_strb[1] ? reg_wr_data[DIV_W-1:8] : cfg_div[DIV_W-1:8];

    wire clk_div_zero = (next_clk_div == {DIV_W{1'b0}});

    // TX FIFO write data directly maps lower byte of write bus
    assign tx_push_data = reg_wr_data[SPI_W-1:0];

    // ------------------------------------------------------------------------
    // Combinational Write Validation (SLVERR) & TX FIFO Push Strobe
    // ------------------------------------------------------------------------
    always @(*) begin
        reg_wr_err = 1'b0;
        tx_push    = 1'b0;

        if (reg_wr_en) begin
            case (reg_wr_addr)
                ADDR_SPI_CTRL: begin
                    reg_wr_err = 1'b0;
                end

                ADDR_SPI_CLK_DIV: begin
                    if (clk_div_zero) begin
                        reg_wr_err = 1'b1;
                    end
                end

                ADDR_SPI_TX_DATA: begin
                    if (tx_full) begin
                        reg_wr_err = 1'b1;
                    end else if (reg_wr_strb[0]) begin
                        tx_push = 1'b1;
                    end
                end

                default: begin
                    // SPI_STATUS (RO), SPI_RX_DATA (RO), undefined or unaligned
                    reg_wr_err = 1'b1;
                end
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Combinational Readback Mux, SLVERR & RX FIFO Pop Strobe
    // ------------------------------------------------------------------------
    always @(*) begin
        reg_rd_data = {AXIL_DW{1'b0}};
        reg_rd_err  = 1'b0;
        rx_pop      = 1'b0;

        case (reg_rd_addr)
            ADDR_SPI_CTRL: begin
                reg_rd_data = {
                    {(AXIL_DW-8){1'b0}},
                    spi_irq_en,
                    cfg_dly,
                    cfg_cpha,
                    cfg_cpol,
                    aux_rst_n,
                    aux_dc,
                    spi_cs_n
                };
            end

            ADDR_SPI_STATUS: begin
                reg_rd_data = {
                    {(AXIL_DW-7){1'b0}},
                    (core_busy | ~tx_empty), // [6] busy
                    tx_full,                 // [5] tx_full
                    rx_overrun,              // [4] rx_overrun (sticky)
                    2'b00,                   // [3:2] reserved
                    tx_empty,                // [1] tx_empty
                    ~rx_empty                // [0] rx_valid
                };
            end

            ADDR_SPI_CLK_DIV: begin
                reg_rd_data = {
                    {(AXIL_DW-DIV_W){1'b0}},
                    cfg_div
                };
            end

            ADDR_SPI_RX_DATA: begin
                if (rx_empty) begin
                    reg_rd_data = {AXIL_DW{1'b0}};
                    reg_rd_err  = reg_rd_en;
                end else begin
                    reg_rd_data = {
                        {(AXIL_DW-SPI_W){1'b0}},
                        rx_fifo_data
                    };
                    rx_pop = reg_rd_en;
                end
            end

            default: begin
                // SPI_TX_DATA (WO), undefined or unaligned
                reg_rd_data = {AXIL_DW{1'b0}};
                reg_rd_err  = reg_rd_en;
            end
        endcase
    end

    // ------------------------------------------------------------------------
    // Synchronous Register Storage & Sticky rx_overrun Flag
    // ------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            spi_cs_n   <= 1'b1;
            aux_dc     <= 1'b0;
            aux_rst_n  <= 1'b1;
            cfg_cpol   <= 1'b0;
            cfg_cpha   <= 1'b0;
            cfg_dly    <= 2'b00;
            spi_irq_en <= 1'b0;
            cfg_div    <= RST_CLK_DIV;
            rx_overrun <= 1'b0;
        end else begin
            // Commit writes only when valid (no SLVERR)
            if (reg_wr_en && !reg_wr_err) begin
                case (reg_wr_addr)
                    ADDR_SPI_CTRL: begin
                        if (reg_wr_strb[0]) begin
                            spi_cs_n   <= reg_wr_data[0];
                            aux_dc     <= reg_wr_data[1];
                            aux_rst_n  <= reg_wr_data[2];
                            cfg_cpol   <= reg_wr_data[3];
                            cfg_cpha   <= reg_wr_data[4];
                            cfg_dly    <= reg_wr_data[6:5];
                            spi_irq_en <= reg_wr_data[7];
                        end
                    end

                    ADDR_SPI_CLK_DIV: begin
                        cfg_div <= next_clk_div;
                    end

                    default: begin
                        // SPI_TX_DATA handled via combinational tx_push strobe
                    end
                endcase
            end

            // Sticky rx_overrun: set on RX overflow, clear on SPI_STATUS read
            // (new overrun takes priority over simultaneous read-clear)
            if (core_rx_done && rx_full) begin
                rx_overrun <= 1'b1;
            end else if (reg_rd_en && (reg_rd_addr == ADDR_SPI_STATUS)) begin
                rx_overrun <= 1'b0;
            end
        end
    end

endmodule
