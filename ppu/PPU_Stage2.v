module PPU_Stage2 #(
    parameter DATA_W  = 8,
    parameter ACC_W   = 32,
    parameter M0_W    = 16,
    parameter SHIFT_W = 5
)(
    // Clock and Control
    input  wire clk,
    input  wire rst_n,
    input  wire datapath_en,

    // Input Control
    input  wire valid_in,
    input  wire tlast_in,

    // Input Data
    input  wire signed [ACC_W+M0_W-1:0] int32_A_Mul,

    // Quantization Parameters
    input  wire signed [DATA_W-1:0] out_zp,
    input  wire [SHIFT_W-1:0] quant_shift,

    // Output Control
    output reg valid_out,
    output reg tlast_out,

    // Output Data
    output reg signed [DATA_W-1:0] dout_vec_1
);

    // =========================================
    // Parameters
    // =========================================

    localparam MUL_W = ACC_W + M0_W;

    // Maximum and Minimum values according to DATA_W
    localparam [DATA_W-1:0] MAX_BITS =
        {1'b0, {(DATA_W-1){1'b1}}};

    localparam [DATA_W-1:0] MIN_BITS =
        {1'b1, {(DATA_W-1){1'b0}}};

    // Sign-extended clamping limits
    wire signed [MUL_W-1:0] max_value;
    wire signed [MUL_W-1:0] min_value;

    assign max_value =
        {{(MUL_W-DATA_W){1'b0}}, MAX_BITS};

    assign min_value =
        {{(MUL_W-DATA_W){1'b1}}, MIN_BITS};


    // =========================================
    // Intermediate Signals
    // =========================================

    wire signed [MUL_W-1:0] round_value;
    wire signed [MUL_W-1:0] rounded_value;
    wire signed [MUL_W-1:0] shifted_value;

    wire signed [MUL_W-1:0] zero_point_value;
    wire signed [MUL_W-1:0] shifted_zp_value;


    // =========================================
    // 1. Round-Half-Up
    // =========================================

    assign round_value =
        (quant_shift > 0) ?
        ({{(MUL_W-1){1'b0}}, 1'b1} << (quant_shift - 1)) :
        {MUL_W{1'b0}};

    assign rounded_value = int32_A_Mul + round_value;


    // =========================================
    // 2. Arithmetic Right Shift
    // =========================================

    assign shifted_value = rounded_value >>> quant_shift;


    // =========================================
    // 3. Sign Extension of Zero Point
    // =========================================

    assign zero_point_value =
        {{(MUL_W-DATA_W){out_zp[DATA_W-1]}}, out_zp};


    // Zero Point Addition
    assign shifted_zp_value = shifted_value + zero_point_value;


    // =========================================
    // 4. Saturation + Sequential Logic
    // =========================================

    always @(posedge clk) begin

        if (!rst_n) begin
            dout_vec_1 <= 0;
            valid_out  <= 0;
            tlast_out  <= 0;
        end

        else if (datapath_en) begin

            // Clamping
            if (shifted_zp_value > max_value)
                dout_vec_1 <= MAX_BITS;

            else if (shifted_zp_value < min_value)
                dout_vec_1 <= MIN_BITS;

            else
                dout_vec_1 <= shifted_zp_value[DATA_W-1:0];

            // Control Signals
            valid_out <= valid_in;
            tlast_out <= tlast_in;

        end

    end

endmodule