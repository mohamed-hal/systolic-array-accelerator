
module ppu_vector #(
    parameter N       = 4,
    parameter DATA_W  = 8,
    parameter ACC_W   = 32,
    parameter M0_W    = 16,
    parameter SHIFT_W = 5
)(
    input wire clk,
    input wire rst_n,
    input wire datapath_en,

    input wire valid_in,
    input wire tlast_in,

    input wire [N*ACC_W-1:0] din_vec,

    input wire [1:0] act_mode,

    input wire signed [DATA_W-1:0] out_zp,
    input wire [M0_W-1:0] quant_m0,
    input wire [SHIFT_W-1:0] quant_shift,

    output wire valid_out,
    output wire tlast_out,

    output wire [N*DATA_W-1:0] dout_vec
);

    // Intermediate Signals
    wire [N-1:0] valid_stage1;
    wire [N-1:0] tlast_stage1;

    wire [N-1:0] valid_stage2;
    wire [N-1:0] tlast_stage2;

    wire signed [ACC_W+M0_W-1:0]
         stage1_data [0:N-1];

    wire signed [DATA_W-1:0]
         stage2_data [0:N-1];


    // Generate N Parallel Channels
    genvar i;
    generate
        for (i = 0; i < N; i = i + 1) begin : PPU_CHANNEL

            // Stage 1 Instance
            PPU_Stage1 #(
                .N(N),
                .DATA_W(DATA_W),
                .ACC_W(ACC_W),
                .M0_W(M0_W),
                .SHIFT_W(SHIFT_W)
            ) stage1_inst (
                .clk(clk),
                .rst_n(rst_n),
                .datapath_en(datapath_en),

                .valid_in(valid_in),
                .tlast_in(tlast_in),

                .din_vec_1(din_vec[i*ACC_W +: ACC_W]),

                .act_mode(act_mode),
                .quant_m0(quant_m0),

                .valid_out(valid_stage1[i]),
                .tlast_out(tlast_stage1[i]),

                .int32_A_Mul(stage1_data[i])
            );


            // Stage 2 Instance
            PPU_Stage2 #(
                .DATA_W(DATA_W),
                .ACC_W(ACC_W),
                .M0_W(M0_W),
                .SHIFT_W(SHIFT_W)
            ) stage2_inst (
                .clk(clk),
                .rst_n(rst_n),
                .datapath_en(datapath_en),

                .valid_in(valid_stage1[i]),
                .tlast_in(tlast_stage1[i]),

                .int32_A_Mul(stage1_data[i]),

                .out_zp(out_zp),
                .quant_shift(quant_shift),

                .valid_out(valid_stage2[i]),
                .tlast_out(tlast_stage2[i]),

                .dout_vec_1(stage2_data[i])
            );

            // Pack Outputs
            assign dout_vec[i*DATA_W +: DATA_W] =
                   stage2_data[i];

        end
    endgenerate


    // Common Control Outputs
    assign valid_out = valid_stage2[0];
    assign tlast_out = tlast_stage2[0];

endmodule
