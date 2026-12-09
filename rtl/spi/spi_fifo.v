module spi_fifo #(
    parameter DATA_W = 8,
    parameter DEPTH  = 8,
    parameter PTR_W  = $clog2(DEPTH)
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              flush,
    input  wire              wr_en,
    input  wire [DATA_W-1:0] wr_data,
    input  wire              rd_en,
    output wire [DATA_W-1:0] rd_data,
    output wire              full,
    output wire              empty,
    output reg  [PTR_W:0]    count
);

    // Width-matched constants (Verilator -Wall lint-clean)
    localparam integer     LAST_PTR_INT = DEPTH - 1;
    localparam [PTR_W-1:0] LAST_PTR     = LAST_PTR_INT[PTR_W-1:0];
    localparam [PTR_W-1:0] ZERO_PTR     = {PTR_W{1'b0}};
    localparam [PTR_W-1:0] ONE_PTR      = {{(PTR_W-1){1'b0}}, 1'b1};

    localparam [PTR_W:0]   DEPTH_CNT    = DEPTH[PTR_W:0];
    localparam [PTR_W:0]   ZERO_CNT     = {(PTR_W+1){1'b0}};
    localparam [PTR_W:0]   ONE_CNT      = {{PTR_W{1'b0}}, 1'b1};

    // Circular register storage & pointers
    reg [DATA_W-1:0] mem [0:DEPTH-1];
    reg [PTR_W-1:0]  wr_ptr;
    reg [PTR_W-1:0]  rd_ptr;

    // Status flags & combinational FWFT head readout
    assign full    = (count == DEPTH_CNT);
    assign empty   = (count == ZERO_CNT);
    assign rd_data = mem[rd_ptr];

    // Overflow / Underflow guarded strobes (supports simultaneous push + pop)
    wire do_pop  = rd_en && !empty;
    wire do_push = wr_en && (!full || do_pop);

    wire [PTR_W-1:0] wr_ptr_next = (wr_ptr == LAST_PTR) ? ZERO_PTR : (wr_ptr + ONE_PTR);
    wire [PTR_W-1:0] rd_ptr_next = (rd_ptr == LAST_PTR) ? ZERO_PTR : (rd_ptr + ONE_PTR);

    integer i;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr <= ZERO_PTR;
            rd_ptr <= ZERO_PTR;
            count  <= ZERO_CNT;
            for (i = 0; i < DEPTH; i = i + 1) begin
                mem[i] <= {DATA_W{1'b0}};
            end
        end else if (flush) begin
            wr_ptr <= ZERO_PTR;
            rd_ptr <= ZERO_PTR;
            count  <= ZERO_CNT;
        end else begin
            if (do_push) begin
                mem[wr_ptr] <= wr_data;
                wr_ptr      <= wr_ptr_next;
            end

            if (do_pop) begin
                rd_ptr <= rd_ptr_next;
            end

            case ({do_push, do_pop})
                2'b10:   count <= count + ONE_CNT;
                2'b01:   count <= count - ONE_CNT;
                default: count <= count;
            endcase
        end
    end
endmodule
