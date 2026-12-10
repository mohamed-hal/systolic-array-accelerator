
module PPU_Stage1 #(
    parameter N       = 4,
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
    input  wire signed [ACC_W-1:0] din_vec_1,

    // Activation Control
    input  wire [1:0] act_mode,

    input  wire [M0_W-1:0] quant_m0,
    // Output Control
    output reg valid_out,
    output reg tlast_out,

    // Output Data
    output reg signed [M0_W+ACC_W-1:0] int32_A_Mul
   
);
    wire signed [M0_W+ACC_W-1:0] out_next;
    reg signed [ACC_W-1:0] passed; 

    wire signed [M0_W:0] m0_extended;
    assign m0_extended = $signed({1'b0, quant_m0});

    // =========================================
    // Stage 1: Activation + Multiplication
    // =========================================

    // Your Stage 1 implementation goes here
    always @(posedge clk) begin
        if (!rst_n) begin
            int32_A_Mul <= 0;
            valid_out <=0;
            tlast_out<=0;
        end else if (datapath_en) begin
            int32_A_Mul <= out_next;
            valid_out <= valid_in;
            tlast_out <= tlast_in;
        end
    end
    // passing logic
    always @(*) begin
        passed = din_vec_1;
        if (act_mode== 2'b00 || act_mode == 2'b11) begin
            passed = din_vec_1; 
        end else if ( act_mode == 2'b01) begin
            if (din_vec_1[ACC_W-1]) begin
                passed=0;
            end else begin
                passed = din_vec_1;
            end
        end else if (act_mode == 2'b10) begin
            if (din_vec_1[ACC_W-1]) begin
                passed= din_vec_1>>>3;
            end else begin
                passed = din_vec_1;
            end
        end

    end

    // multiplication 

      assign out_next = passed * m0_extended ;


endmodule
