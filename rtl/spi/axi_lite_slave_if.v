// ============================================================================
// Project      : Systolic Array Accelerator
// Module       : axi_lite_slave_if
// Author       : Not specified
// Created      : Not specified
// Description  : Shared reusable AXI4-Lite slave interface.
//                Handles independent write channels and registered read responses.
// Clock Domain : clk (frequency not specified)
// Reset Type   : Synchronous active-low (rst_n)
// ============================================================================

// ------------------------------------------------------------------------
// Section 2: Compiler Directives
// ------------------------------------------------------------------------

`timescale 1ns / 1ps
`default_nettype none

// ------------------------------------------------------------------------
// Section 3: Module Declaration & Port List
// ------------------------------------------------------------------------

module axi_lite_slave_if #(
    parameter AXIL_AW = 6,
    parameter AXIL_DW = 32
) (
    // --------------------------------------------------------------------
    // Clocks and Resets
    // --------------------------------------------------------------------

    input  wire                       clk,
    input  wire                       rst_n,

    // --------------------------------------------------------------------
    // AXI Write Address Channel (AW)
    // --------------------------------------------------------------------

    input  wire [AXIL_AW-1:0]         s_axil_awaddr,
    input  wire                       s_axil_awvalid,
    output wire                       s_axil_awready,

    // --------------------------------------------------------------------
    // AXI Write Data Channel (W)
    // --------------------------------------------------------------------

    input  wire [AXIL_DW-1:0]         s_axil_wdata,
    input  wire [AXIL_DW/8-1:0]       s_axil_wstrb,
    input  wire                       s_axil_wvalid,
    output wire                       s_axil_wready,

    // --------------------------------------------------------------------
    // AXI Write Response Channel (B)
    // --------------------------------------------------------------------

    output reg  [1:0]                 s_axil_bresp,
    output reg                        s_axil_bvalid,
    input  wire                       s_axil_bready,

    // --------------------------------------------------------------------
    // AXI Read Address Channel (AR)
    // --------------------------------------------------------------------

    input  wire [AXIL_AW-1:0]         s_axil_araddr,
    input  wire                       s_axil_arvalid,
    output wire                       s_axil_arready,

    // --------------------------------------------------------------------
    // AXI Read Data Channel (R)
    // --------------------------------------------------------------------

    output reg  [AXIL_DW-1:0]         s_axil_rdata,
    output reg  [1:0]                 s_axil_rresp,
    output reg                        s_axil_rvalid,
    input  wire                       s_axil_rready,

    // --------------------------------------------------------------------
    // Register File Write Interface
    // --------------------------------------------------------------------

    output wire                       reg_wr_en,
    output wire [AXIL_AW-1:0]         reg_wr_addr,
    output wire [AXIL_DW-1:0]         reg_wr_data,
    output wire [AXIL_DW/8-1:0]       reg_wr_strb,
    input  wire                       reg_wr_err,

    // --------------------------------------------------------------------
    // Register File Read Interface
    // --------------------------------------------------------------------

    output reg                        reg_rd_en,
    output reg  [AXIL_AW-1:0]         reg_rd_addr,
    input  wire [AXIL_DW-1:0]         reg_rd_data,
    input  wire                       reg_rd_err
);

// ------------------------------------------------------------------------
// Section 4: Parameters & Localparams
// ------------------------------------------------------------------------

localparam [1:0] RESP_OKAY   = 2'b00;
localparam [1:0] RESP_SLVERR = 2'b10;

// ------------------------------------------------------------------------
// Section 5: Internal Signal Declarations
// ------------------------------------------------------------------------

// Write Address and Data Registers

reg  [AXIL_AW-1:0]   r_awaddr_reg;
reg  [AXIL_DW-1:0]   r_wdata_reg;
reg  [AXIL_DW/8-1:0] r_wstrb_reg;

reg                  r_aw_captured;
reg                  r_w_captured;

// Read Address Registers

reg  [AXIL_AW-1:0]   r_araddr_reg;
reg                  r_rd_pending;

// Handshake and Write Control Signals

wire                 w_aw_handshake;
wire                 w_w_handshake;
wire                 w_write_commit;
wire                 w_ar_handshake;

// ------------------------------------------------------------------------
// Section 6: Continuous Assignments
// ------------------------------------------------------------------------

// AXI Write Address and Data Channel Handshakes

assign s_axil_awready = !r_aw_captured && !s_axil_bvalid;
assign s_axil_wready  = !r_w_captured  && !s_axil_bvalid;

assign w_aw_handshake = s_axil_awvalid && s_axil_awready;
assign w_w_handshake  = s_axil_wvalid  && s_axil_wready;

// Write Commit Condition

assign w_write_commit =
    r_aw_captured &&
    r_w_captured  &&
    !s_axil_bvalid;

// Register File Write Interface

assign reg_wr_addr = r_awaddr_reg;
assign reg_wr_data = r_wdata_reg;
assign reg_wr_strb = r_wstrb_reg;

// Suppress Write for Unaligned Addresses

assign reg_wr_en =
    w_write_commit &&
    (r_awaddr_reg[1:0] == 2'b00);

// AXI Read Address Channel Handshake

assign s_axil_arready = !r_rd_pending && !s_axil_rvalid;

assign w_ar_handshake =
    s_axil_arvalid && s_axil_arready;

// ------------------------------------------------------------------------
// Section 7: Combinational & Sequential always Blocks
// ------------------------------------------------------------------------

// ------------------------------------------------------------------------
// Write Address and Data Capture
// ------------------------------------------------------------------------

always @(posedge clk) begin

    if (!rst_n) begin

        r_awaddr_reg  <= {AXIL_AW{1'b0}};
        r_wdata_reg   <= {AXIL_DW{1'b0}};
        r_wstrb_reg   <= {(AXIL_DW/8){1'b0}};

        r_aw_captured <= 1'b0;
        r_w_captured  <= 1'b0;

    end
    else begin

        if (w_aw_handshake) begin
            r_awaddr_reg  <= s_axil_awaddr;
            r_aw_captured <= 1'b1;
        end

        if (w_w_handshake) begin
            r_wdata_reg  <= s_axil_wdata;
            r_wstrb_reg  <= s_axil_wstrb;
            r_w_captured <= 1'b1;
        end

        // Clear both capture flags after write commit

        if (w_write_commit) begin
            r_aw_captured <= 1'b0;
            r_w_captured  <= 1'b0;
        end

    end
end

// ------------------------------------------------------------------------
// AXI Write Response Channel (B)
// ------------------------------------------------------------------------

always @(posedge clk) begin

    if (!rst_n) begin

        s_axil_bvalid <= 1'b0;
        s_axil_bresp  <= RESP_OKAY;

    end
    else begin

        // Generate response after write commit

        if (w_write_commit) begin

            if ((r_awaddr_reg[1:0] != 2'b00) ||
                 reg_wr_err) begin

                s_axil_bresp <= RESP_SLVERR;

            end
            else begin

                s_axil_bresp <= RESP_OKAY;

            end

            s_axil_bvalid <= 1'b1;

        end

        // Complete response handshake

        else if (s_axil_bvalid && s_axil_bready) begin

            s_axil_bvalid <= 1'b0;

        end

    end
end

// ------------------------------------------------------------------------
// Read Address Capture and Register File Read Enable
// ------------------------------------------------------------------------

always @(posedge clk) begin

    if (!rst_n) begin

        r_araddr_reg <= {AXIL_AW{1'b0}};
        reg_rd_addr  <= {AXIL_AW{1'b0}};

        reg_rd_en    <= 1'b0;
        r_rd_pending <= 1'b0;

    end
    else begin

        // Default: one-cycle read enable

        reg_rd_en <= 1'b0;

        // Capture read address on handshake

        if (w_ar_handshake) begin

            r_araddr_reg <= s_axil_araddr;
            reg_rd_addr  <= s_axil_araddr;

            reg_rd_en    <= 1'b1;
            r_rd_pending <= 1'b1;

        end

        // Read data will be captured next cycle

        else if (r_rd_pending) begin

            r_rd_pending <= 1'b0;

        end

    end
end

// ------------------------------------------------------------------------
// AXI Read Data and Response Channel (R)
// ------------------------------------------------------------------------

always @(posedge clk) begin

    if (!rst_n) begin

        s_axil_rdata  <= {AXIL_DW{1'b0}};
        s_axil_rresp  <= RESP_OKAY;
        s_axil_rvalid <= 1'b0;

    end
    else begin

        // Capture combinational Register File output

        if (r_rd_pending && !s_axil_rvalid) begin

            // Check alignment and register error

            if ((r_araddr_reg[1:0] != 2'b00) ||
                 reg_rd_err) begin

                s_axil_rdata <= {AXIL_DW{1'b0}};
                s_axil_rresp <= RESP_SLVERR;

            end
            else begin

                s_axil_rdata <= reg_rd_data;
                s_axil_rresp <= RESP_OKAY;

            end

            s_axil_rvalid <= 1'b1;

        end

        // Complete read response handshake

        else if (s_axil_rvalid && s_axil_rready) begin

            s_axil_rvalid <= 1'b0;

        end

    end
end

// ------------------------------------------------------------------------
// Section 8: Sub-Module Instantiations & generate Blocks
// ------------------------------------------------------------------------

// No sub-module instantiations or generate blocks in this module.

// ------------------------------------------------------------------------
// Section 9: endmodule & Nettype Restore
// ------------------------------------------------------------------------

endmodule

`default_nettype wire