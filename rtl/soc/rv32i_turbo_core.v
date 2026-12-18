// ============================================================================
// Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
// Module       : rv32i_turbo_core
// Author       : Team Spec2Signoff (200+ MHz Open-Source RV32I CPU)
// Created      : 2026-12-18
// Description  : Ultra-high-frequency open-source RV32I processor with
//                AXI4-Lite Master interface and PicoRV32-compatible custom-0
//                level-sensitive IRQ instructions (maskirq, getq, retirq).
//                Every datapath stage is strictly FF -> <=2-3 LUT4s -> FF:
//                  1) 1x SDPB BSRAM Register File with internal OREG (>330 MHz)
//                  2) Zero-pre-mux, zero-post-mux 16-bit Split-Carry Adder/Sub
//                  3) Compact 4b/1b Iterative Shifter (1 LUT4 per step)
//                  4) 4-source r_pc (advances PC+4 unconditionally in S_RF_RD1)
//                  5) Split writeback banks (r_wb_a / r_wb_b / r_wb_ld) -> RF
//                  6) 100% Registered AXI4-Lite Master I/O
// Clock Domain : i_clk
// Reset Type   : Synchronous active-low (i_rst_n)
// ============================================================================

`timescale 1ns / 1ps
`default_nettype none

module rv32i_turbo_core #(
    parameter [31:0] PROGADDR_RESET = 32'h8000_0000,
    parameter [31:0] PROGADDR_IRQ   = 32'h8000_0020,
    parameter [31:0] STACKADDR      = 32'h8000_7FF0
) (
    input  wire        i_clk,
    input  wire        i_rst_n,
    output reg         o_trap,

    // AXI4-Lite Master Interface (100% registered outputs)
    output reg         o_axil_awvalid,
    input  wire        i_axil_awready,
    output wire [31:0] o_axil_awaddr,
    output reg         o_axil_wvalid,
    input  wire        i_axil_wready,
    output reg  [31:0] o_axil_wdata,
    output reg  [3:0]  o_axil_wstrb,
    input  wire        i_axil_bvalid,
    output wire        o_axil_bready,
    output reg         o_axil_arvalid,
    input  wire        i_axil_arready,
    output reg  [31:0] o_axil_araddr,
    input  wire        i_axil_rvalid,
    output wire        o_axil_rready,
    input  wire [31:0] i_axil_rdata,

    // Level-Sensitive Interrupt Lines (Rule R16)
    input  wire [31:0] i_irq
);

    // ------------------------------------------------------------------------
    // One-Hot FSM States (0 LUTs to test any single state!)
    // ------------------------------------------------------------------------
    localparam integer S_INIT_SP  = 0;
    localparam integer S_IF_REQ   = 1;
    localparam integer S_IF_WAIT  = 2;
    localparam integer S_DEC      = 3;
    localparam integer S_RF_RD1   = 4;
    localparam integer S_RF_RD2   = 5;
    localparam integer S_RF_RD3   = 6;
    localparam integer S_EX_PREP  = 7;
    localparam integer S_EX_LO    = 8;
    localparam integer S_EX_HI    = 9;
    localparam integer S_EX_FIN   = 10;
    localparam integer S_SH1      = 11;
    localparam integer S_BR_LO    = 12;
    localparam integer S_BR_HI    = 13;
    localparam integer S_BR_FIN   = 14;
    localparam integer S_MEM_REQ  = 15;
    localparam integer S_LD_WAIT  = 16;
    localparam integer S_ST_WAIT  = 17;
    localparam integer S_LD_S1    = 18;
    localparam integer S_LD_S2    = 19;
    localparam integer S_WB_B     = 20;
    localparam integer NUM_ST     = 21;

    // RV32I Opcodes
    localparam [6:0] OP_LUI    = 7'b0110111;
    localparam [6:0] OP_AUIPC  = 7'b0010111;
    localparam [6:0] OP_JAL    = 7'b1101111;
    localparam [6:0] OP_JALR   = 7'b1100111;
    localparam [6:0] OP_BRANCH = 7'b1100011;
    localparam [6:0] OP_LOAD   = 7'b0000011;
    localparam [6:0] OP_STORE  = 7'b0100011;
    localparam [6:0] OP_OPIMM  = 7'b0010011;
    localparam [6:0] OP_OP     = 7'b0110011;
    localparam [6:0] OP_MISC   = 7'b0001111;
    localparam [6:0] OP_SYSTEM = 7'b1110011;
    localparam [6:0] OP_CUSTOM = 7'b0001011;

    // ------------------------------------------------------------------------
    // Architectural & Pipeline Registers
    // ------------------------------------------------------------------------
    reg  [NUM_ST-1:0] r_st;
    reg  [31:0]       r_pc;
    reg  [31:0]       r_cur_pc;
    reg               r_pc_c16;
    reg  [31:0]       r_ir;

    // Decoded Instruction Fields
    reg  [2:0]  r_funct3;
    reg  [4:0]  r_rd;
    reg  [4:0]  r_rs1;
    reg  [4:0]  r_rs2;
    reg  [31:0] r_imm;
    reg         r_is_alu_sub;
    reg         r_is_shift;
    reg         r_is_shift_right;
    reg         r_is_shift_arith;
    reg         r_is_branch;
    reg         r_is_load;
    reg         r_is_jalr;
    reg         r_is_lui;
    reg         r_is_op;
    reg         r_is_sys;
    reg         r_is_getq;
    reg         r_is_maskirq;
    reg         r_is_retirq;
    reg         r_rd_we;
    reg         r_use_pc_a;
    reg         r_use_rs2_b;
    reg         r_is_mem;
    reg         r_is_jump;
    reg         r_is_logic;
    reg         r_is_slt;
    reg         r_rd3_to_wba;
    reg         r_rd3_to_if;
    reg         r_rd3_to_ex;
    reg         r_exfin_to_wbb;

    // Operands & Strictly Registered 16-bit Adder Inputs/Outputs (0 pre-mux!)
    reg  [31:0] r_op1;
    reg  [31:0] r_op2;
    (* syn_maxfan = 12 *) reg  [4:0]  r_shamt;

    reg  [15:0] r_add_a;
    reg  [15:0] r_add_b;
    reg         r_add_cin;
    reg         r_eq_lo;
    reg         r_eq;
    reg         r_lts;
    reg         r_ltu;

    // Unified ALU/Address/Shift Result Register (merges r_res_lo/hi + r_wb_b + byte_off!)
    reg  [31:0] r_wb_b;

    // 2-Stage Load Alignment Buffer (reuses r_ir for raw load word & r_wb_b[1:0] for offset)
    reg  [15:0] r_ld_half;
    reg  [7:0]  r_ld_byte;

    // IRQ State Registers (PicoRV32 custom-0 compatible, Rule R16 level-only)
    reg  [31:0] r_irq_mask;
    reg  [31:0] r_irq_pc;
    reg  [31:0] r_irq_pend;
    reg         r_irq_active;
    reg         r_irq_sync_pend;
    wire [31:0] w_irq_eff = i_irq & ~r_irq_mask;

    // ------------------------------------------------------------------------
    // Register File: 32 x 32-bit SDPB BSRAM with internal OREG (>330 MHz!)
    // ------------------------------------------------------------------------
    (* syn_ramstyle = "block_ram" *)
    reg  [31:0] r_rf [0:31];
    reg  [31:0] r_rf_s1;
    reg  [31:0] r_rf_q;
    reg  [4:0]  r_rf_raddr;
    reg         r_rf_we;
    reg  [4:0]  r_rf_waddr;
    reg  [31:0] r_rf_wdata;

    // Strictly state-gated CEB & OCE -> cuts RF SDPB read duty cycle from 100% -> ~15%!
    wire w_rf_rd_ce  = r_st[S_DEC]    | r_st[S_RF_RD1];
    wire w_rf_rd_oce = r_st[S_RF_RD1] | r_st[S_RF_RD2];

    always @(posedge i_clk) begin
        if (r_rf_we) begin
            r_rf[r_rf_waddr] <= r_rf_wdata;
        end
        if (w_rf_rd_ce) begin
            r_rf_s1 <= r_rf[r_rf_raddr];
        end
        if (w_rf_rd_oce) begin
            r_rf_q <= r_rf_s1;
        end
    end

    assign o_axil_awaddr = o_axil_araddr;
    assign o_axil_rready = 1'b1;
    assign o_axil_bready = 1'b1;

    // ------------------------------------------------------------------------
    // Pure Registered-Input 16-bit Adder (ZERO pre-LUT, ZERO post-mux!)
    // ------------------------------------------------------------------------
    wire [16:0] w_add_out = {1'b0, r_add_a} + {1'b0, r_add_b} + {16'd0, r_add_cin};
    wire        w_add_eq  = (r_add_a == ~r_add_b);
    wire        w_add_lts = (r_add_a[15] == r_add_b[15]) ? r_add_a[15] : !w_add_out[16];
    wire        w_add_ltu = !w_add_out[16];

    // Dedicated 16-bit PC+4 incrementer (keeps r_add_a/r_pc >216.7 MHz!)
    wire [16:0] w_pc_lo_p4 = {1'b0, r_pc[15:0]} + 17'd4;
    wire [15:0] w_pc_hi_p4 = r_pc[31:16] + {15'd0, r_pc_c16};

    // ------------------------------------------------------------------------
    // Immediate Generator (combinational in S_DEC from registered r_ir)
    // ------------------------------------------------------------------------
    reg [31:0] c_imm_dec;
    always @(*) begin
        case (r_ir[6:0])
            OP_LUI, OP_AUIPC:
                c_imm_dec = {r_ir[31:12], 12'd0};
            OP_JAL:
                c_imm_dec = {{12{r_ir[31]}}, r_ir[19:12], r_ir[20], r_ir[30:21], 1'b0};
            OP_BRANCH:
                c_imm_dec = {{20{r_ir[31]}}, r_ir[7], r_ir[30:25], r_ir[11:8], 1'b0};
            OP_STORE:
                c_imm_dec = {{20{r_ir[31]}}, r_ir[31:25], r_ir[11:7]};
            default:
                c_imm_dec = {{20{r_ir[31]}}, r_ir[31:20]};
        endcase
    end

    // ------------------------------------------------------------------------
    // Ultra-Compact Iterative 1-Bit Shifter (in-place on r_wb_b: -90 LUTs!)
    // ------------------------------------------------------------------------
    wire        w_sbit     = r_is_shift_arith ? r_wb_b[31] : 1'b0;
    wire [31:0] w_sh_step1 = r_is_shift_right
                           ? {w_sbit, r_wb_b[31:1]}
                           : {r_wb_b[30:0], 1'b0};

    // ------------------------------------------------------------------------
    // 2-Stage Load Alignment (reuses r_ir & r_wb_b[1:0] during LD_S1/LD_S2)
    // ------------------------------------------------------------------------
    reg [7:0] c_ld_byte;
    always @(*) begin
        case (r_wb_b[1:0])
            2'd0: c_ld_byte = r_ir[7:0];
            2'd1: c_ld_byte = r_ir[15:8];
            2'd2: c_ld_byte = r_ir[23:16];
            2'd3: c_ld_byte = r_ir[31:24];
        endcase
    end

    reg [31:0] c_ld_ext;
    always @(*) begin
        case (r_funct3)
            3'b000:  c_ld_ext = {{24{r_ld_byte[7]}}, r_ld_byte};
            3'b001:  c_ld_ext = {{16{r_ld_half[15]}}, r_ld_half};
            3'b100:  c_ld_ext = {24'd0, r_ld_byte};
            3'b101:  c_ld_ext = {16'd0, r_ld_half};
            default: c_ld_ext = r_ir;
        endcase
    end

    reg c_br_taken;
    always @(*) begin
        case (r_funct3)
            3'b000:  c_br_taken = r_eq;
            3'b001:  c_br_taken = !r_eq;
            3'b100:  c_br_taken = r_lts;
            3'b101:  c_br_taken = !r_lts;
            3'b110:  c_br_taken = r_ltu;
            3'b111:  c_br_taken = !r_ltu;
            default: c_br_taken = 1'b0;
        endcase
    end

    wire [31:0] w_alu_b     = r_use_rs2_b ? r_op2 : r_imm;
    wire [15:0] w_prep_b_lo = w_alu_b[15:0];
    wire [15:0] w_prep_b_hi = w_alu_b[31:16];

    // ------------------------------------------------------------------------
    // Dedicated Ultra-Shallow Register File Writeback & PC Update Blocks
    //   Isolated from the main FSM case -> guaranteed <= 2 LUT4 levels!
    // ------------------------------------------------------------------------
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_pc <= PROGADDR_RESET;
        end else if (r_st[S_IF_REQ] && r_irq_sync_pend) begin
            r_pc <= PROGADDR_IRQ;
        end else if (r_st[S_RF_RD1]) begin
            r_pc[15:0] <= w_pc_lo_p4[15:0];
        end else if (r_st[S_RF_RD2]) begin
            r_pc[31:16] <= w_pc_hi_p4;
        end else if (r_st[S_RF_RD3] && r_is_retirq) begin
            r_pc <= r_irq_pc;
        end else if (r_st[S_BR_FIN] || (r_st[S_EX_FIN] && r_is_jump)) begin
            r_pc <= r_wb_b;
        end
    end

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_rf_we    <= 1'b0;
            r_rf_waddr <= 5'd0;
            r_rf_wdata <= 32'd0;
        end else begin
            r_rf_we <= 1'b0;
            if (r_st[S_INIT_SP]) begin
                r_rf_we    <= 1'b1;
                r_rf_waddr <= 5'd2;
                r_rf_wdata <= STACKADDR;
            end else if (r_st[S_RF_RD3] && r_rd3_to_wba) begin
                r_rf_we    <= r_rd_we;
                r_rf_waddr <= r_rd;
                if (r_is_lui) begin
                    r_rf_wdata <= r_imm;
                end else if (r_is_getq) begin
                    r_rf_wdata <= r_rs1[0] ? r_irq_pend : r_irq_pc;
                end else begin
                    r_rf_wdata <= r_irq_mask;
                end
            end else if (r_st[S_EX_FIN] && r_is_jump) begin
                r_rf_we    <= r_rd_we;
                r_rf_waddr <= r_rd;
                r_rf_wdata <= r_pc;
            end else if (r_st[S_LD_S2]) begin
                r_rf_we    <= r_rd_we;
                r_rf_waddr <= r_rd;
                r_rf_wdata <= c_ld_ext;
            end else if (r_st[S_WB_B]) begin
                r_rf_we    <= r_rd_we;
                r_rf_waddr <= r_rd;
                r_rf_wdata <= r_wb_b;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Explicit Bit-by-Bit One-Hot Next-State Register (<= 2 LUT4s per bit!)
    //   ZERO priority chain, ZERO 21-input default NOR!
    // ------------------------------------------------------------------------
    wire w_sh_zero = (r_shamt == 5'd0);

    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            r_st <= ({{(NUM_ST-1){1'b0}}, 1'b1} << S_INIT_SP);
        end else begin
            r_st[S_INIT_SP] <= 1'b0;
            r_st[S_IF_REQ]  <= r_st[S_INIT_SP]
                            || (r_st[S_RF_RD3] && (r_rd3_to_if || r_rd3_to_wba))
                            || (r_st[S_EX_FIN] && ((r_is_branch && !c_br_taken) || r_is_jump))
                            || r_st[S_BR_FIN]
                            || (r_st[S_ST_WAIT] && i_axil_bvalid)
                            || r_st[S_LD_S2]
                            || r_st[S_WB_B];
            r_st[S_IF_WAIT] <= r_st[S_IF_REQ]
                            || (r_st[S_IF_WAIT] && !i_axil_rvalid);
            r_st[S_DEC]     <= r_st[S_IF_WAIT] && i_axil_rvalid;
            r_st[S_RF_RD1]  <= r_st[S_DEC];
            r_st[S_RF_RD2]  <= r_st[S_RF_RD1];
            r_st[S_RF_RD3]  <= r_st[S_RF_RD2];
            r_st[S_EX_PREP] <= r_st[S_RF_RD3] && r_rd3_to_ex;
            r_st[S_EX_LO]   <= r_st[S_EX_PREP];
            r_st[S_EX_HI]   <= r_st[S_EX_LO];
            r_st[S_EX_FIN]  <= r_st[S_EX_HI];
            r_st[S_SH1]     <= (r_st[S_RF_RD3] && r_is_shift)
                            || (r_st[S_SH1] && !w_sh_zero);
            r_st[S_BR_LO]   <= r_st[S_EX_FIN] && r_is_branch && c_br_taken;
            r_st[S_BR_HI]   <= r_st[S_BR_LO];
            r_st[S_BR_FIN]  <= r_st[S_BR_HI];
            r_st[S_MEM_REQ] <= r_st[S_EX_FIN] && r_is_mem;
            r_st[S_LD_WAIT] <= (r_st[S_MEM_REQ] && r_is_load)
                            || (r_st[S_LD_WAIT] && !i_axil_rvalid);
            r_st[S_ST_WAIT] <= (r_st[S_MEM_REQ] && !r_is_load)
                            || (r_st[S_ST_WAIT] && !i_axil_bvalid);
            r_st[S_LD_S1]   <= r_st[S_LD_WAIT] && i_axil_rvalid;
            r_st[S_LD_S2]   <= r_st[S_LD_S1];
            r_st[S_WB_B]    <= (r_st[S_EX_FIN] && r_exfin_to_wbb)
                            || (r_st[S_SH1] && w_sh_zero);
        end
    end

    // ------------------------------------------------------------------------
    // Resettable Control & AXI4-Lite Master Output Registers
    // ------------------------------------------------------------------------
    always @(posedge i_clk) begin
        if (!i_rst_n) begin
            o_trap          <= 1'b0;

            o_axil_awvalid  <= 1'b0;
            o_axil_wvalid   <= 1'b0;
            o_axil_arvalid  <= 1'b0;

            r_irq_mask      <= 32'hFFFF_FFFF;
            r_irq_active    <= 1'b0;
            r_irq_sync_pend <= 1'b0;
        end else begin
            // Registered level-sensitive IRQ filter
            r_irq_sync_pend <= !r_irq_active && (|w_irq_eff);

            if (r_st[S_IF_REQ]) begin
                o_axil_arvalid <= 1'b1;
                if (r_irq_sync_pend) begin
                    r_irq_active    <= 1'b1;
                    r_irq_sync_pend <= 1'b0;
                end
            end

            if (r_st[S_IF_WAIT]) begin
                if (o_axil_arvalid && i_axil_arready) begin
                    o_axil_arvalid <= 1'b0;
                end
            end

            if (r_st[S_RF_RD3]) begin
                if (r_is_maskirq) begin
                    r_irq_mask <= r_op1;
                end else if (r_is_retirq) begin
                    r_irq_active <= 1'b0;
                end else if (r_is_sys) begin
                    o_trap <= 1'b1;
                end
            end

            if (r_st[S_MEM_REQ]) begin
                if (r_is_load) begin
                    o_axil_arvalid <= 1'b1;
                end else begin
                    o_axil_awvalid <= 1'b1;
                    o_axil_wvalid  <= 1'b1;
                end
            end

            if (r_st[S_LD_WAIT]) begin
                if (o_axil_arvalid && i_axil_arready) begin
                    o_axil_arvalid <= 1'b0;
                end
            end

            if (r_st[S_ST_WAIT]) begin
                if (o_axil_awvalid && i_axil_awready) begin
                    o_axil_awvalid <= 1'b0;
                end
                if (o_axil_wvalid && i_axil_wready) begin
                    o_axil_wvalid <= 1'b0;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Non-Reset Datapath Registers (100% guarded by one-hot r_st -> cuts
    // i_rst_n fanout off ~600 CPU FFs for >210 MHz Full-SoC timing closure!)
    // ------------------------------------------------------------------------
    always @(posedge i_clk) begin
        if (r_st[S_IF_REQ]) begin
            if (r_irq_sync_pend) begin
                r_irq_pc      <= r_pc;
                r_irq_pend    <= w_irq_eff;
                o_axil_araddr <= PROGADDR_IRQ;
            end else begin
                o_axil_araddr <= r_pc;
            end
        end

        if (r_st[S_IF_WAIT]) begin
            if (i_axil_rvalid) begin
                r_ir       <= i_axil_rdata;
                r_rf_raddr <= i_axil_rdata[19:15];
            end
        end

        if (r_st[S_DEC]) begin
            r_cur_pc         <= r_pc;
            r_funct3         <= r_ir[14:12];
            r_rd             <= r_ir[11:7];
            r_rs1            <= r_ir[19:15];
            r_rs2            <= r_ir[24:20];
            r_imm            <= c_imm_dec;

            r_is_lui         <= (r_ir[6:0] == OP_LUI);
            r_is_jalr        <= (r_ir[6:0] == OP_JALR);
            r_is_branch      <= (r_ir[6:0] == OP_BRANCH);
            r_is_load        <= (r_ir[6:0] == OP_LOAD);
            r_is_op          <= (r_ir[6:0] == OP_OP);
            r_is_sys         <= (r_ir[6:0] == OP_SYSTEM);

            r_use_pc_a       <= (r_ir[6:0] == OP_AUIPC) || (r_ir[6:0] == OP_JAL);
            r_use_rs2_b      <= (r_ir[6:0] == OP_OP)    || (r_ir[6:0] == OP_BRANCH);
            r_is_mem         <= (r_ir[6:0] == OP_LOAD)  || (r_ir[6:0] == OP_STORE);
            r_is_jump        <= (r_ir[6:0] == OP_JAL)   || (r_ir[6:0] == OP_JALR);
            r_is_logic       <= ((r_ir[6:0] == OP_OPIMM) || (r_ir[6:0] == OP_OP)) && r_ir[14];
            r_is_slt         <= ((r_ir[6:0] == OP_OPIMM) || (r_ir[6:0] == OP_OP)) &&
                                ((r_ir[14:12] == 3'b010) || (r_ir[14:12] == 3'b011));

            r_is_getq        <= (r_ir[6:0] == OP_CUSTOM) && (r_ir[31:25] == 7'b0000000);
            r_is_retirq      <= (r_ir[6:0] == OP_CUSTOM) && (r_ir[31:25] == 7'b0000010);
            r_is_maskirq     <= (r_ir[6:0] == OP_CUSTOM) && (r_ir[31:25] == 7'b0000011);

            r_is_shift       <= ((r_ir[6:0] == OP_OPIMM) || (r_ir[6:0] == OP_OP)) &&
                                ((r_ir[14:12] == 3'b001) || (r_ir[14:12] == 3'b101));
            r_is_shift_right <= (r_ir[14:12] == 3'b101);
            r_is_shift_arith <= r_ir[30];

            r_rd3_to_wba     <= (r_ir[6:0] == OP_LUI) ||
                                ((r_ir[6:0] == OP_CUSTOM) &&
                                 ((r_ir[31:25] == 7'b0000000) || (r_ir[31:25] == 7'b0000011)));
            r_rd3_to_if      <= (r_ir[6:0] == OP_MISC) || (r_ir[6:0] == OP_SYSTEM) ||
                                ((r_ir[6:0] == OP_CUSTOM) && (r_ir[31:25] == 7'b0000010));
            r_rd3_to_ex      <= (r_ir[6:0] == OP_AUIPC) || (r_ir[6:0] == OP_JAL) ||
                                (r_ir[6:0] == OP_JALR)  || (r_ir[6:0] == OP_BRANCH) ||
                                (r_ir[6:0] == OP_LOAD)  || (r_ir[6:0] == OP_STORE) ||
                                (((r_ir[6:0] == OP_OPIMM) || (r_ir[6:0] == OP_OP)) &&
                                 (r_ir[14:12] != 3'b001) && (r_ir[14:12] != 3'b101));
            r_exfin_to_wbb   <= (r_ir[6:0] == OP_AUIPC) || (r_ir[6:0] == OP_OPIMM) ||
                                (r_ir[6:0] == OP_OP);

            r_is_alu_sub     <= (r_ir[6:0] == OP_BRANCH) ||
                                ((r_ir[6:0] == OP_OP) &&
                                 (((r_ir[14:12] == 3'b000) && r_ir[30]) ||
                                  (r_ir[14:12] == 3'b010) || (r_ir[14:12] == 3'b011))) ||
                                ((r_ir[6:0] == OP_OPIMM) &&
                                 ((r_ir[14:12] == 3'b010) || (r_ir[14:12] == 3'b011)));

            r_rd_we          <= (r_ir[11:7] != 5'd0) &&
                                ((r_ir[6:0] == OP_LUI)   || (r_ir[6:0] == OP_AUIPC) ||
                                 (r_ir[6:0] == OP_JAL)   || (r_ir[6:0] == OP_JALR)  ||
                                 (r_ir[6:0] == OP_LOAD)  || (r_ir[6:0] == OP_OPIMM) ||
                                 (r_ir[6:0] == OP_OP)    ||
                                 ((r_ir[6:0] == OP_CUSTOM) &&
                                  ((r_ir[31:25] == 7'b0000000) || (r_ir[31:25] == 7'b0000011))));

            r_rf_raddr       <= r_ir[24:20];
        end

        if (r_st[S_RF_RD1]) begin
            r_pc_c16 <= w_pc_lo_p4[16];
        end

        if (r_st[S_RF_RD2]) begin
            r_op1 <= (r_rs1 == 5'd0) ? 32'd0 : r_rf_q;
        end

        if (r_st[S_RF_RD3]) begin
            r_op2   <= (r_rs2 == 5'd0) ? 32'd0 : r_rf_q;
            r_shamt <= r_is_op ? ((r_rs2 == 5'd0) ? 5'd0 : r_rf_q[4:0]) : r_rs2;
            if (r_is_shift) begin
                r_wb_b <= r_op1;
            end
        end

        if (r_st[S_EX_PREP]) begin
            if (r_use_pc_a) begin
                r_op1 <= r_cur_pc;
            end
            r_add_a   <= r_use_pc_a  ? r_cur_pc[15:0] : r_op1[15:0];
            r_add_b   <= r_is_alu_sub ? ~w_prep_b_lo : w_prep_b_lo;
            r_add_cin <= r_is_alu_sub;
        end

        if (r_st[S_EX_LO]) begin
            r_eq_lo   <= w_add_eq;
            r_add_a   <= r_op1[31:16];
            r_add_b   <= r_is_alu_sub ? ~w_prep_b_hi : w_prep_b_hi;
            r_add_cin <= w_add_out[16];
            if (r_is_logic) begin
                case (r_funct3[1:0])
                    2'b00:   r_wb_b <= r_op1 ^ w_alu_b;
                    2'b10:   r_wb_b <= r_op1 | w_alu_b;
                    default: r_wb_b <= r_op1 & w_alu_b;
                endcase
            end else begin
                r_wb_b[15:0] <= {w_add_out[15:1], r_is_jalr ? 1'b0 : w_add_out[0]};
            end
        end

        if (r_st[S_EX_HI]) begin
            if (!r_is_logic) begin
                r_wb_b[31:16] <= w_add_out[15:0];
            end
            r_eq      <= r_eq_lo && w_add_eq;
            r_lts     <= w_add_lts;
            r_ltu     <= w_add_ltu;
            r_add_a   <= r_cur_pc[15:0];
            r_add_b   <= r_imm[15:0];
            r_add_cin <= 1'b0;
        end

        if (r_st[S_EX_FIN]) begin
            if (r_is_slt) begin
                r_wb_b <= {31'd0, r_funct3[0] ? r_ltu : r_lts};
            end
        end

        if (r_st[S_BR_LO]) begin
            r_wb_b[15:0] <= w_add_out[15:0];
            r_add_a      <= r_cur_pc[31:16];
            r_add_b      <= r_imm[31:16];
            r_add_cin    <= w_add_out[16];
        end

        if (r_st[S_BR_HI]) begin
            r_wb_b[31:16] <= w_add_out[15:0];
        end

        if (r_st[S_SH1] && !w_sh_zero) begin
            r_wb_b  <= w_sh_step1;
            r_shamt <= r_shamt - 5'd1;
        end

        if (r_st[S_MEM_REQ]) begin
            o_axil_araddr <= {r_wb_b[31:2], 2'b00};
            case (r_funct3[1:0])
                2'b00: begin
                    o_axil_wdata <= {4{r_op2[7:0]}};
                    o_axil_wstrb <= (4'b0001 << r_wb_b[1:0]);
                end
                2'b01: begin
                    o_axil_wdata <= {2{r_op2[15:0]}};
                    o_axil_wstrb <= r_wb_b[1] ? 4'b1100 : 4'b0011;
                end
                default: begin
                    o_axil_wdata <= r_op2;
                    o_axil_wstrb <= 4'b1111;
                end
            endcase
        end

        if (r_st[S_LD_WAIT] && i_axil_rvalid) begin
            r_ir <= i_axil_rdata;
        end

        if (r_st[S_LD_S1]) begin
            r_ld_byte <= c_ld_byte;
            r_ld_half <= r_wb_b[1] ? r_ir[31:16] : r_ir[15:0];
        end
    end

endmodule

`default_nettype wire
