
module axi_lite_slave_if #(
    parameter AXIL_AW = 6,
    parameter AXIL_DW = 32
)(
    input  wire                       clk,
    input  wire                       rst_n,

    //================================================
    // AXI WRITE ADDRESS CHANNEL (AW)
    //================================================
    input  wire [AXIL_AW-1:0]         s_axil_awaddr,
    input  wire                       s_axil_awvalid,
    output wire                       s_axil_awready,

    //================================================
    // AXI WRITE DATA CHANNEL (W)
    //================================================
    input  wire [AXIL_DW-1:0]         s_axil_wdata,
    input  wire [AXIL_DW/8-1:0]       s_axil_wstrb,
    input  wire                       s_axil_wvalid,
    output wire                       s_axil_wready,

    //================================================
    // AXI WRITE RESPONSE CHANNEL (B)
    //================================================
    output reg  [1:0]                 s_axil_bresp,
    output reg                        s_axil_bvalid,
    input  wire                       s_axil_bready,

    //================================================
    // AXI READ ADDRESS CHANNEL (AR)
    //================================================
    input  wire [AXIL_AW-1:0]         s_axil_araddr,
    input  wire                       s_axil_arvalid,
    output wire                       s_axil_arready,

    //================================================
    // AXI READ DATA CHANNEL (R)
    //================================================
    output reg  [AXIL_DW-1:0]         s_axil_rdata,
    output reg  [1:0]                 s_axil_rresp,
    output reg                        s_axil_rvalid,
    input  wire                       s_axil_rready,

    //================================================
    // REGISTER FILE WRITE INTERFACE
    //================================================
    output wire                       reg_wr_en,
    output wire [AXIL_AW-1:0]         reg_wr_addr,
    output wire [AXIL_DW-1:0]         reg_wr_data,
    output wire [AXIL_DW/8-1:0]       reg_wr_strb,
    input  wire                       reg_wr_err,

    //================================================
    // REGISTER FILE READ INTERFACE
    //================================================
    output reg                        reg_rd_en,
    output reg  [AXIL_AW-1:0]         reg_rd_addr,
    input  wire [AXIL_DW-1:0]         reg_rd_data,
    input  wire                       reg_rd_err
);

    //================================================
    // CONSTANTS
    //================================================

    localparam [1:0] RESP_OKAY  = 2'b00;
    localparam [1:0] RESP_SLVERR = 2'b10;


    //================================================
    // 1. WRITE ADDRESS AND DATA REGISTERS
    //================================================

    reg [AXIL_AW-1:0]   awaddr_reg;
    reg [AXIL_DW-1:0]   wdata_reg;
    reg [AXIL_DW/8-1:0] wstrb_reg;

    reg aw_captured;
    reg w_captured;

    wire aw_handshake;
    wire w_handshake;

    assign s_axil_awready = !aw_captured && !s_axil_bvalid;
    assign s_axil_wready  = !w_captured  && !s_axil_bvalid;

    assign aw_handshake = s_axil_awvalid && s_axil_awready;
    assign w_handshake  = s_axil_wvalid  && s_axil_wready;


    //================================================
    // 2. CAPTURE AW AND W INDEPENDENTLY
    //================================================

    always @(posedge clk) begin

        if (!rst_n) begin

            awaddr_reg  <= {AXIL_AW{1'b0}};
            wdata_reg   <= {AXIL_DW{1'b0}};
            wstrb_reg   <= {(AXIL_DW/8){1'b0}};

            aw_captured <= 1'b0;
            w_captured  <= 1'b0;

        end
        else begin

            if (aw_handshake) begin
                awaddr_reg  <= s_axil_awaddr;
                aw_captured <= 1'b1;
            end

            if (w_handshake) begin
                wdata_reg  <= s_axil_wdata;
                wstrb_reg  <= s_axil_wstrb;
                w_captured <= 1'b1;
            end

            // Clear both capture flags after write commit
            if (write_commit) begin
                aw_captured <= 1'b0;
                w_captured  <= 1'b0;
            end

        end
    end


    //================================================
    // 3. WRITE EXECUTION CONTROL
    //================================================

    wire write_commit;

    assign write_commit =
        aw_captured &&
        w_captured  &&
        !s_axil_bvalid;

    // Forward captured information to Register File

    assign reg_wr_addr = awaddr_reg;
    assign reg_wr_data = wdata_reg;
    assign reg_wr_strb = wstrb_reg;

    // Suppress write for unaligned addresses

    assign reg_wr_en =
        write_commit &&
        (awaddr_reg[1:0] == 2'b00);


    //================================================
    // 4. WRITE RESPONSE CHANNEL (B)
    //================================================

    always @(posedge clk) begin

        if (!rst_n) begin

            s_axil_bvalid <= 1'b0;
            s_axil_bresp  <= RESP_OKAY;

        end
        else begin

            // Generate response after write commit

            if (write_commit) begin

                if ((awaddr_reg[1:0] != 2'b00) ||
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


    //================================================
    // 5. READ ADDRESS CHANNEL (AR)
    //================================================

    reg [AXIL_AW-1:0] araddr_reg;
    reg rd_pending;

    wire ar_handshake;

    assign s_axil_arready = !rd_pending && !s_axil_rvalid;

    assign ar_handshake =
        s_axil_arvalid && s_axil_arready;


    //================================================
    // 6. READ ADDRESS CAPTURE
    //================================================

    always @(posedge clk) begin

        if (!rst_n) begin

            araddr_reg  <= {AXIL_AW{1'b0}};
            reg_rd_addr <= {AXIL_AW{1'b0}};

            reg_rd_en   <= 1'b0;
            rd_pending  <= 1'b0;

        end
        else begin

            // Default: one-cycle read enable

            reg_rd_en <= 1'b0;

            // Capture read address on handshake

            if (ar_handshake) begin

                araddr_reg  <= s_axil_araddr;
                reg_rd_addr <= s_axil_araddr;

                reg_rd_en  <= 1'b1;
                rd_pending <= 1'b1;

            end

            // Read data will be captured next cycle

            else if (rd_pending) begin

                rd_pending <= 1'b0;

            end

        end
    end


    //================================================
    // 7. READ DATA AND RESPONSE CHANNEL (R)
    //================================================

    always @(posedge clk) begin

        if (!rst_n) begin

            s_axil_rdata  <= {AXIL_DW{1'b0}};
            s_axil_rresp  <= RESP_OKAY;
            s_axil_rvalid <= 1'b0;

        end
        else begin

            // Capture combinational Register File output

            if (rd_pending && !s_axil_rvalid) begin

                // Check alignment and register error

                if ((araddr_reg[1:0] != 2'b00) ||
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

endmodule
