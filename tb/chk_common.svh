// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// File         : chk_common.svh
// Description  : Unified procedural protocol checkers (Gate 2) compatible with
//                ModelSim Intel FPGA Starter Edition (no concurrent SVA needed).
// ============================================================================
`ifndef CHK_COMMON_SVH
`define CHK_COMMON_SVH

// AXI4-Stream ARM IHI0051 stability checker macro
`define CHK_AXIS_STABILITY(NAME, CLK, RST_N, TVALID, TREADY, TDATA, TLAST, ERR_CNT) \
    reg                        NAME``_prev_v;                                        \
    reg                        NAME``_prev_r;                                        \
    reg                        NAME``_prev_l;                                        \
    reg [$bits(TDATA)-1:0]     NAME``_prev_d;                                        \
    always @(posedge CLK) begin                                                      \
        if (!RST_N) begin                                                            \
            NAME``_prev_v <= 1'b0;                                                   \
            NAME``_prev_r <= 1'b0;                                                   \
            NAME``_prev_l <= 1'b0;                                                   \
            NAME``_prev_d <= '0;                                                     \
        end else begin                                                               \
            if ($isunknown({TVALID, TREADY})) begin                                  \
                $display("[CHK FAIL] %s @%0t: X/Z on TVALID/TREADY", `"NAME`", $time); \
                ERR_CNT = ERR_CNT + 1;                                               \
            end                                                                      \
            if (TVALID && $isunknown({TDATA, TLAST})) begin                          \
                $display("[CHK FAIL] %s @%0t: X/Z on TDATA/TLAST while TVALID", `"NAME`", $time); \
                ERR_CNT = ERR_CNT + 1;                                               \
            end                                                                      \
            if (NAME``_prev_v && !NAME``_prev_r) begin                               \
                if (!TVALID) begin                                                   \
                    $display("[CHK FAIL] %s @%0t: TVALID dropped while !TREADY", `"NAME`", $time); \
                    ERR_CNT = ERR_CNT + 1;                                           \
                end                                                                  \
                if ((TDATA !== NAME``_prev_d) || (TLAST !== NAME``_prev_l)) begin    \
                    $display("[CHK FAIL] %s @%0t: TDATA/TLAST mutated while !TREADY", `"NAME`", $time); \
                    ERR_CNT = ERR_CNT + 1;                                           \
                end                                                                  \
            end                                                                      \
            NAME``_prev_v <= TVALID;                                                 \
            NAME``_prev_r <= TREADY;                                                 \
            NAME``_prev_l <= TLAST;                                                  \
            NAME``_prev_d <= TDATA;                                                  \
        end                                                                          \
    end

// AXI4-Lite B/R channel stability checker macro
`define CHK_AXIL_RESP(NAME, CLK, RST_N, BVALID, BREADY, BRESP, RVALID, RREADY, RDATA, RRESP, ERR_CNT) \
    reg                    NAME``_pbv, NAME``_pbr, NAME``_prv, NAME``_prr;           \
    reg [1:0]              NAME``_pbrsp, NAME``_prrsp;                               \
    reg [$bits(RDATA)-1:0] NAME``_prd;                                               \
    always @(posedge CLK) begin                                                      \
        if (!RST_N) begin                                                            \
            NAME``_pbv   <= 1'b0; NAME``_pbr <= 1'b0; NAME``_pbrsp <= 2'b00;         \
            NAME``_prv   <= 1'b0; NAME``_prr <= 1'b0; NAME``_prrsp <= 2'b00;         \
            NAME``_prd   <= '0;                                                      \
        end else begin                                                               \
            if (NAME``_pbv && !NAME``_pbr && (!BVALID || BRESP !== NAME``_pbrsp)) begin \
                $display("[CHK FAIL] %s @%0t: BVALID/BRESP unstable", `"NAME`", $time); \
                ERR_CNT = ERR_CNT + 1;                                               \
            end                                                                      \
            if (NAME``_prv && !NAME``_prr && (!RVALID || RRESP !== NAME``_prrsp || RDATA !== NAME``_prd)) begin \
                $display("[CHK FAIL] %s @%0t: RVALID/RDATA/RRESP unstable", `"NAME`", $time); \
                ERR_CNT = ERR_CNT + 1;                                               \
            end                                                                      \
            NAME``_pbv   <= BVALID; NAME``_pbr <= BREADY; NAME``_pbrsp <= BRESP;     \
            NAME``_prv   <= RVALID; NAME``_prr <= RREADY; NAME``_prrsp <= RRESP;     \
            NAME``_prd   <= RDATA;                                                   \
        end                                                                          \
    end

`endif
