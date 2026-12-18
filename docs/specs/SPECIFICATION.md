# 2D Systolic Array AI Accelerator & Open-Source RISC-V Turbo SoC
## Complete Consolidated Technical Specification & Module Reference Manual (Rev 2.0)

| Field | Value |
|---|---|
| **Competition / Track** | IEEE CASS Student Design Competition — Track 8 (AI-Driven Hardware) |
| **Team** | **Spec2Signoff** (10-Member Edition) |
| **Target Silicon** | Sipeed **Tang Primer 25K** (`GW5A-LV25MG121NES` / `GW5A-25A`, `0.90 V` Core) |
| **Scope** | Complete single-source-of-truth specification covering **all 31 verified Verilog RTL modules** (`M1–M12` AI Accelerator + `M13–M16` SPI Master + `S1–S11` Open-Source Stage 2/3 RISC-V Turbo SoC), with all Errata (`E1–E3`) and Normative Rules (`R1–R19`) merged directly in place |
| **Silicon Sign-Off** | **`217.253 MHz` `w_clk_soc` / `220.185 MHz` `w_clk_dp` (`0/0/0`)** · **`17.8%` Logic (`4,098`)** · **`16.8%` FF (`3,918`)** · **`6.933 GOPS` @ `24.61 GOPS/W`** (`281.8 mW` Peak / `81.6 mW` Mixed / `80.5 mW` Eco) |

## Table of Contents
1. [System Overview, Team Allocation & Stage Deliverables](#1-system-overview-team-allocation--stage-deliverables)
2. [Architectural Contracts, K-Tiling Schedule & Accelerator Register Map](#2-architectural-contracts-k-tiling-schedule--accelerator-register-map)
3. [AI Accelerator Module-by-Module RTL Specifications (`M1–M12`)](#3-ai-accelerator-module-by-module-rtl-specifications-m1m12)
4. [SPI Master IP Register Map & Module-by-Module Specifications (`M13–M16`)](#4-spi-master-ip-register-map--module-by-module-specifications-m13m16)
5. [Verification Plan, Golden Model & Test Matrix](#5-verification-plan-golden-model--test-matrix)
6. [Open-Source Stage 2 & Stage 3 RISC-V Turbo SoC Module Specifications (`S1–S11`)](#6-open-source-stage-2--stage-3-risc-v-turbo-soc-module-specifications-s1s11)
7. [Consolidated Normative Rules (`E1–E3`, `R1–R19`) & Silicon Sign-Off](#7-consolidated-normative-rules-e1e3-r1r19--silicon-sign-off)

---
## 1. System Overview, Team Allocation & Stage Deliverables

| Stage | Scope | Status |
|---|---|---|
| **Stage 1** | 16 RTL modules (`M1–M16` + sub-modules), bit-exact TFLite/gemmlowp Python golden model, `N=4` & `N=8` ModelSim regressions | ✅ **PASS (`35/35` lint, `15/15` sim)** |
| **Stage 1.5** | Standalone Tang Primer 25K hardware sequencer executing Golden `4×8×4` GEMM + `32×32` 4-Ch Conv2D with 4-page ST7735S LCD UI | ✅ **PASS (`62.57 MHz`, `0/0` @ `50 MHz`)** |
| **Stage 2** | 100% Open-Source `241.9 MHz` RV32I Turbo SoC (`rv32i_turbo_core` + optional `picorv32_axi`), 32 KB TDP BRAM, 1-to-8 AXI4-Lite decoder, R15 Trap, E3 Stream PIO, Dual SPI, Level IRQs (`R16`), GPIO + PMU (`DCS` + `DCE`) | ✅ **PASS (`217.253 MHz`, `0/0/0`)** |
| **Stage 3** | LUT-Only Descriptor Stream DMA (`0x4003_0000`, `0` DSPs) + End-to-End 2-Layer Neural Network (`32×32` 4-Ch Conv2D → SPP Pool → `4×16` FC Digit Classifier) bare-metal C firmware (`SW0–SW3` live controls) | ✅ **PASS (`52K FPS` + 4-Digit FC)** |

---
## 2. Architectural Contracts, K-Tiling Schedule & Accelerator Register Map

![Accelerator Top-Level Architecture](../img/01_system_overview.svg)

![2D Systolic Grid & DSP Mapping](../img/02_systolic_grid.svg)

![Control FSM](../img/03_control_fsm.svg)

![K-Tiling Schedule](../img/04_k_tiling_schedule.svg)

### 2.1 Accelerator AXI4-Lite Register Map (`Base = 0x4000_0000`)

| Offset | Name | Access | Reset | Bit Fields & Normative Semantics |
|---|---|---|---|---|
| `0x00` | `CTRL` | W | `0x0` | `[0]` `start` · `[1]` `soft_rst` (`R17.1`) · `[2]` `done_clear` *(W1P; `SLVERR` on read)* |
| `0x04` | `STATUS` | R | `0x0` | `[0]` `busy` · `[1]` `done` *(sticky level → `o_done_irq`)* · `[2]` `stall_flag` · `[3]` `tile_done` *(COR)* |
| `0x08` | `TILE_CFG` | R/W | `0x0401` | `[7:0]` `cfg_tk` (`1–255`) · `[15:8]` `cfg_m_rows` (`N–16`); write-locked while `busy` (`SLVERR`) |
| `0x0C` | `PPU_CFG` | R/W | `0x0` | `[1:0]` `act_mode` (`0`:Bypass, `1`:ReLU, `2`:Leaky `x>>>3`) · `[2]` `bias_en` · `[15:8]` `out_zp` (INT8) |
| `0x10` | `QUANT_CFG` | R/W | `0x1` | `[15:0]` `quant_m0` (`0–65535`) · `[20:16]` `quant_shift` (`0–31`) |
| `0x14` | `CYCLE_CNT` | R | `0x0` | `[31:0]` Total cycles from `start_pulse` to final `m_axis_out_tlast` handshake |
| `0x18` | `ACTIVE_CYC_CNT` | R | `0x0` | `[31:0]` Active compute cycles (`datapath_en && ST_COMPUTE`) |
| `0x1C` | `TILE_CNT` | R/W | `0x0101` | `[7:0]` `cfg_tp` (`1–255`) · `[15:8]` `cfg_tm` (`1–255`) |

---
## 3. AI Accelerator Module-by-Module RTL Specifications (`M1–M12`)

### M1 — `mac_pe` (`rtl/accel/core/mac_pe.v`)
**Title:** Weight-Stationary Processing Element (mac_pe) · **Owner/Stage:** Member 1 (Core)  
**Normative Rules:** R1 (unified stall), R4 (load_w shadow shift), R5 (swap_w atomic transfer), E1/R8 (co-propagating control).

Fundamental weight-stationary MAC cell for parameterized array synthesis (N=8 and behavioral N=4 simulation). Holds a stationary active weight (w_active) and a 1-deep shadow weight (w_shadow) so the next K-tile's weights shift in concurrently without introducing pipeline bubbles. All internal registers advance strictly on i_en (datapath_en, Rule R1). On i_load_w=1, i_w_in is latched into w_shadow and propagated Southward; on i_swap_w=1, w_shadow transfers atomically to w_active while i_act flows West-to-East and partial sums accumulate North-to-South: o_psum_out <= i_psum_in + (i_act * w_active).

**Parameters:**

| Parameter | Default |
|---|---|
| `DATA_W` | `8` |
| `ACC_W` | `32` |
| `USE_OP_ISOL` | `0` |
| `USE_DSP_MULT` | `1` |

**Input / Output Ports (10 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_swap_w` | In | `1` | 1-cycle pulse atomically copying w_shadow -> w_active register (R5) |
| `i_load_w` | In | `1` | 1-cycle pulse shifting incoming weight into w_shadow register (R4) |
| `i_act` | In | `[DATA_W-1:0]` | Signed INT8 activation input entering from West neighbor / act_skew |
| `i_w_col` | In | `[DATA_W-1:0]` | Signed INT8 column weight input broadcast into column shadow register |
| `i_psum` | In | `[ACC_W-1:0]` | Signed partial-sum input entering PE from North neighbor |
| `o_act` | Out | `[DATA_W-1:0]` | Registered signed INT8 activation propagated Eastward to next column |
| `o_psum` | Out | `[ACC_W-1:0]` | Registered signed partial-sum output (i_act * w_active + i_psum) |

### M2 — `systolic_array_grid` (`rtl/accel/core/systolic_array_grid.v`)
**Title:** Parameterized 2D Systolic Mesh & GW5A Dual-MAC DSP Grid · **Owner/Stage:** Member 1 (Core)  
**Normative Rules:** R1 (all DSP CE0 gated by r_dp_en_grid_d1), R4/R5, R8, Gate 3 (parameterized N=4 & N=8).

Instantiates an N x N weight-stationary systolic array. For N=4 on Tang Primer 25K (USE_GW5A_DSP=1), each vertical pair of PEs (rows 0+1 and rows 2+3 per column) is packed onto a single hard GW5A MULTADDALU12X12 primitive (8 DSPs total, 0 fabric multipliers) with hard silicon CASO->CASI vertical cascade and ALL internal DSP pipeline registers enabled (IREG + PREG + OREG -> >333 MHz silicon ceiling). Internal partial sums use the exact lossless width GRID_PSUM_W = 2*DATA_W + clog2(N) = 18 bits for N=4 (zero overflow, 14 fewer bits/column). For N=8 (or behavioral simulation), automatically generates N x N instances of mac_pe (M1) with identical cycle-accurate 2N-1 latency.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `DATA_W` | `8` |
| `ACC_W` | `32` |
| `USE_OP_ISOL` | `0` |
| `USE_GW5A_DSP` | `0` |

**Input / Output Ports (9 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_swap_w_vec` | In | `[N-1:0]` | N-bit per-row weight-swap control vector from act_skew (R5) |
| `i_load_w_vec` | In | `[N-1:0]` | N-bit per-row weight-load control vector from act_skew (R4) |
| `i_act_vec` | In | `[N*DATA_W-1:0]` | Packed N-lane activation + control vector from act_skew ({load_w, swap_w, act}) |
| `i_w_col_vec` | In | `[N*DATA_W-1:0]` | Packed N-column signed INT8 weight vector from w_skew |
| `i_psum_top_vec` | In | `[N*ACC_W-1:0]` | Top-row initial partial sums across all N columns (tied to 0) |
| `o_psum_bot_vec` | Out | `[N*ACC_W-1:0]` | Bottom-row packed N-column signed partial sums feeding deskew_unit |

### M3 — `skew_unit` (`rtl/accel/core/skew_unit.v`)
**Title:** Parameterized Triangular Skew Unit (act_skew & w_skew) · **Owner/Stage:** Member 2 (Ingress)  
**Normative Rules:** R1 (stall hold), E1/R8 (10-bit packed activation + control lane).

Triangular register shift-delay bank instantiated twice in M12: (1) u_act_skew with LANE_W = DATA_W+2 = 10 bits carrying {load_w, swap_w, act[7:0]} per row r delayed by r cycles (Errata E1 / Rule R8), and (2) u_w_skew with LANE_W = DATA_W = 8 bits delaying column c by c cycles so W_next[r][c] reaches PE[r][c] at exact cycle t = r + c. Lane 0 is a direct combinational wire (0 cycles). All delay registers hold their state cleanly whenever i_en == 0 (Rule R1).

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `LANE_W` | `10` |

**Input / Output Ports (5 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_din_vec` | In | `[N*LANE_W-1:0]` | Packed input lane vector (N lanes of LANE_W bits each) |
| `o_dout_vec` | Out | `[N*LANE_W-1:0]` | Triangularly skewed/deskewed output lane vector (N lanes of LANE_W bits) |

### M4 — `deskew_unit` (`rtl/accel/core/deskew_unit.v`)
**Title:** Output Partial-Sum Deskew Unit (deskew_unit) · **Owner/Stage:** Member 2 (Ingress)  
**Normative Rules:** R1 (stall hold), R9 (LATENCY == 2N-1 matches control_fsm.META_DEPTH).

Complementary triangular delay bank re-aligning bottom-row systolic partial sums so all N columns of output row i arrive at accum_bank on the exact same clock cycle. Column c is delayed by (N - 1 - c) active cycles (column N-1 is a direct wire). Exposes localparam LATENCY = 2*N - 1 (7 cycles for N=4), statically verified at elaboration against control_fsm.META_DEPTH (Rule R9). Operates on lossless 18-bit signed partial sums in N=4 silicon mode, saving 14 bits x 6 delay registers = 84 FFs.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `ACC_W` | `32` |

**Input / Output Ports (5 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_din_vec` | In | `[N*ACC_W-1:0]` | Packed input lane vector (N lanes of LANE_W bits each) |
| `o_dout_vec` | Out | `[N*ACC_W-1:0]` | Triangularly skewed/deskewed output lane vector (N lanes of LANE_W bits) |

### M5 — `accum_bank` (`rtl/accel/core/accum_bank.v`)
**Title:** K-Tiling Accumulator Bank & Bias Adder (accum_bank) · **Owner/Stage:** Member 3 (K-Tiling)  
**Normative Rules:** R1 (stall hold), R9 (aligned metadata), R18 (Mtile rows independent of TK).

Accumulates partial sums across all TK K-tiles in full signed INT32 precision for up to MAX_TILE_ROWS=16 rows per output tile. Uses 8x GW5A SDPB BSRAM blocks with internal OREG enabled (339.8 MHz silicon ceiling) driven by a 2-cycle read-address lookahead (i_row_idx_pre2) and 1-cycle first_k lookahead (i_first_k_pre1) from control_fsm, placing 0 LUTs before the 32-bit adder. Four accumulation modes: (1) first_k & bias_en -> bias[c] + psum[c]; (2) first_k & !bias_en -> psum[c]; (3) middle K-tile -> mem[row][c] + psum[c]; (4) last_k -> forwards final INT32 sum directly to ppu_vector without extra write stall. 100% CE-gated by r_dp_en_acc_d1 and located inside the DCE-gated w_clk_dp clock tree.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `ACC_W` | `32` |
| `MAX_TILE_ROWS` | `16` |
| `ROW_ADDR_W` | `$clog2(MAX_TILE_ROWS)` |
| `PIPE_DEEP` | `0` |

**Input / Output Ports (18 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_pipe_en` | In | `1` | Downstream pipeline enable from egress skid FIFO (R6, internal M8->M9 only) |
| `i_valid_in` | In | `1` | Input beat valid flag aligned with metadata pipe |
| `i_tlast_in` | In | `1` | Input tile-last marker from metadata pipe (counter-derived, R10) |
| `i_is_first_k` | In | `1` | Asserted on K-tile 0: initializes accumulator from bias or 0 |
| `i_is_first_k_pre1` | In | `1` | 1-cycle lookahead of is_first_k for SDPB OREG pre-muxing |
| `i_is_last_k` | In | `1` | Asserted on final K-tile (k == TK-1): forwards INT32 sum to PPU |
| `i_bias_en` | In | `1` | Config bit: 1 = add INT32 bias_vec on first K-tile; 0 = start from 0 |
| `o_ppu_valid_out` | Out | `1` | Valid flag qualifying final accumulated INT32 vector to PPU |
| `o_ppu_tlast_out` | Out | `1` | Tile-last flag accompanying final row of output tile to PPU |
| `i_row_idx` | In | `[ROW_ADDR_W-1:0]` | Current tile row index (0..Mtile-1) addressing accumulator bank |
| `i_row_idx_pre2` | In | `[ROW_ADDR_W-1:0]` | 2-cycle lookahead row index for SDPB BSRAM read address + OREG latency |
| `i_deskew_in` | In | `[N*ACC_W-1:0]` | Packed N-column deskewed partial sums from deskew_unit (M4) |
| `i_bias_in` | In | `[N*ACC_W-1:0]` | Packed N x 32-bit signed INT32 bias vector from bias_collector |
| `o_ppu_data_out` | Out | `[N*ACC_W-1:0]` | Packed N x 32-bit signed INT32 final accumulated row feeding ppu_vector |

### M6a — `PPU_Stage1` (`rtl/accel/ppu/PPU_Stage1.v`)
**Title:** PPU Stage 1 — Activation, Hard MULT27X36 & ReLU Sparsity Gate · **Owner/Stage:** Member 4 (PPU)  
**Normative Rules:** R1 (stall hold), TFLite/gemmlowp bit-exact INT32 x UINT16 product.

Per-lane Stage 1 post-processing unit. Computes Bypass (mode 0), ReLU (mode 1: clamp negative to 0), or LeakyReLU (mode 2: x >>> 3 for x < 0) in 1 LUT4 level feeding directly into the internal BREG of a hard GW5A MULT27X36 DSP multiplying by unsigned 16-bit i_quant_m0 (AREG + BREG + PREG + OREG enabled -> >333 MHz). Features Dual DSP Power Gating + ReLU Sparsity Zero-Skipping: freezes MULT27X36 CE0 = 0 whenever Stage 1 is empty (i_s1_busy == 0) OR 3 consecutive ReLU-clamped zero beats occupy BREG/PREG/OREG (0 extra LUTs on DOUT, 100% bit-exact), cutting PPU DSP CE0 switching from 99.89% down to 0.033% (-99.97%) in tb_soc_full.

**Parameters:**

| Parameter | Default |
|---|---|
| `ACC_W` | `32` |
| `M0_W` | `16` |
| `PIPE_DEEP` | `0` |

**Input / Output Ports (10 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_valid_in` | In | `1` | Input beat valid flag aligned with metadata pipe |
| `i_s1_busy` | In | `1` | Stage-1 activity flag gating MULT27X36 CE0 during idle cycles |
| `i_act_mode` | In | `[1:0]` | Activation mode: 0=Bypass, 1=ReLU, 2=LeakyReLU (x>>>3 for x<0) |
| `i_din` | In | `[ACC_W-1:0]` | Signed INT32 single-lane accumulator input to PPU Stage 1 |
| `i_quant_m0` | In | `[M0_W-1:0]` | Unsigned 16-bit fixed-point requantization multiplier M0 |
| `o_mul_out` | Out | `[ACC_W+M0_W-1:0]` | Registered signed (ACC_W+M0_W)-bit product from hard MULT27X36 |

### M6b — `PPU_Stage2` (`rtl/accel/ppu/PPU_Stage2.v`)
**Title:** PPU Stage 2 — Split Shifter, Algebraic Round-Half-Up & INT8 Clamp · **Owner/Stage:** Member 4 (PPU)  
**Normative Rules:** R1 (stall hold), 100% bit-exact Round-Half-Up and INT8 saturation.

Per-lane Stage 2 requantization unit converting the 48-bit signed product from PPU_Stage1 to signed INT8. Splits the 5-bit arithmetic right shift into a 4-bit-step coarse stage (Stage 2a) and 2-bit fine stage (Stage 2b) to maintain 220+ MHz Fmax, uses 3-bit LUT4 overflow nibbles with shared w_ovf_mask, performs algebraic Round-Half-Up (scaled = (prod >>> s) + prod[s-1] when s > 0), adds signed i_out_zp, and clamps symmetrically to [-128, +127]. Cross-verified against 10,000 random TFLite/gemmlowp vectors with 0 mismatches.

**Parameters:**

| Parameter | Default |
|---|---|
| `DATA_W` | `8` |
| `ACC_W` | `32` |
| `M0_W` | `16` |
| `SHIFT_W` | `5` |
| `PIPE_DEEP` | `0` |

**Input / Output Ports (9 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_mul_in` | In | `[ACC_W+M0_W-1:0]` | Signed product input from PPU_Stage1 feeding Stage-2 shifter/rounder |
| `i_ovf_mask` | In | `[ACC_W+M0_W-DATA_W-2:0]` | Pre-computed shared overflow bitmask for Stage-2 INT8 saturation |
| `i_out_zp` | In | `[DATA_W-1:0]` | Signed INT8 output zero-point offset added before INT8 clamp |
| `i_quant_shift` | In | `[SHIFT_W-1:0]` | 5-bit arithmetic right-shift amount s (0..31) with Round-Half-Up |
| `o_dout` | Out | `[DATA_W-1:0]` | Requantized & clamped signed INT8 output lane [-128, +127] |

### M6 — `ppu_vector` (`rtl/accel/ppu/ppu_vector.v`)
**Title:** Vector Post-Processing Unit Wrapper (ppu_vector) · **Owner/Stage:** Member 4 (PPU)  
**Normative Rules:** R1, R10 (propagates counter-derived tlast cleanly to M8).

Instantiates N parallel lanes of PPU_Stage1 (M6a) and PPU_Stage2 (M6b) together with a matched valid/tlast shift pipeline (total 6 stages in deep-pipe GW5A DSP mode) and generates the shared Stage-1 occupancy flag i_s1_busy = i_valid_in || |r_valid_pipe[1:0] that gates all 4 MULT27X36 DSPs during idle cycles. Clocked by DCE-gated w_clk_dp and enabled by r_pipe_en_d1.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `DATA_W` | `8` |
| `ACC_W` | `32` |
| `M0_W` | `16` |
| `SHIFT_W` | `5` |
| `PIPE_DEEP` | `0` |

**Input / Output Ports (14 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_valid_in` | In | `1` | Input beat valid flag aligned with metadata pipe |
| `i_tlast_in` | In | `1` | Input tile-last marker from metadata pipe (counter-derived, R10) |
| `o_valid_out` | Out | `1` | Output beat valid flag advancing into downstream stage |
| `o_tlast_out` | Out | `1` | Output tile-last marker aligned with final requantized beat |
| `i_din_vec` | In | `[N*ACC_W-1:0]` | Packed input lane vector (N lanes of LANE_W bits each) |
| `i_act_mode` | In | `[1:0]` | Activation mode: 0=Bypass, 1=ReLU, 2=LeakyReLU (x>>>3 for x<0) |
| `i_out_zp` | In | `[DATA_W-1:0]` | Signed INT8 output zero-point offset added before INT8 clamp |
| `i_quant_m0` | In | `[M0_W-1:0]` | Unsigned 16-bit fixed-point requantization multiplier M0 |
| `i_quant_shift` | In | `[SHIFT_W-1:0]` | 5-bit arithmetic right-shift amount s (0..31) with Round-Half-Up |
| `o_dout_vec` | Out | `[N*DATA_W-1:0]` | Triangularly skewed/deskewed output lane vector (N lanes of LANE_W bits) |

### M7a — `sync_fifo` (`rtl/accel/axi_stream_slave_if/sync_fifo.v`)
**Title:** Parameterized Synchronous FWFT Skid FIFO (sync_fifo) · **Owner/Stage:** Member 2 (Ingress)  
**Normative Rules:** R17.1 (cleared on soft_rst), ARM IHI0051 valid/ready stability.

Compact First-Word-Fall-Through (FWFT) synchronous FIFO used inside M7 for both activation ingress (DEPTH=1 skid buffer) and weight/bias ingress (DEPTH=2 buffer matching the 1-K-tile lead invariant). Supports simultaneous push+pop at full rate without bubble loss and synchronous clear on soft_rst (Rule R17.1).

**Parameters:**

| Parameter | Default |
|---|---|
| `DATA_W` | `32` |
| `DEPTH` | `2` |

**Input / Output Ports (9 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_flush` | In | `1` | Synchronous FIFO flush control |
| `i_wr_en` | In | `1` | FIFO write push strobe |
| `i_rd_en` | In | `1` | FIFO read pop strobe (FWFT head advances on next cycle) |
| `o_full` | Out | `1` | FIFO full flag (blocks upstream TREADY when asserted) |
| `o_empty` | Out | `1` | FIFO empty flag (deasserts downstream valid when asserted) |
| `i_wr_data` | In | `[DATA_W-1:0]` | Input data word to enqueue into FIFO |
| `o_rd_data` | Out | `[DATA_W-1:0]` | First-Word-Fall-Through (FWFT) head data output |

### M7b — `bias_collector` (`rtl/accel/axi_stream_slave_if/bias_collector.v`)
**Title:** N-Beat INT32 Bias Collector (bias_collector) · **Owner/Stage:** Member 2 (Ingress)  
**Normative Rules:** R3 (ST_LOAD_BIAS pop not gated by datapath_en), R17.1 (cleared on soft_rst/start).

Collects N consecutive 32-bit signed INT32 bias words from the weight AXI4-Stream channel (qualified by tuser=1) during ST_LOAD_BIAS into an N x 32-bit holding register bank (128 bits for N=4). Asserts o_bias_done once all N beats are captured and holds o_bias_vec constant across all TK K-tiles of the current output tile.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `DATA_W` | `8` |
| `ACC_W` | `32` |

**Input / Output Ports (11 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_bias_en` | In | `1` | Config bit: 1 = add INT32 bias_vec on first K-tile; 0 = start from 0 |
| `i_load_bias_en` | In | `1` | Asserted by control_fsm during ST_LOAD_BIAS to capture N INT32 bias beats |
| `i_w_valid` | In | `1` | Indicates weight/bias skid FIFO holds a valid beat |
| `i_w_pop` | In | `1` | Weight/bias pop strobe from control_fsm (R3: ungated in ST_LOAD_BIAS) |
| `i_w_tuser` | In | `1` | Weight channel user bit (1 = INT32 bias beat, 0 = packed weights) |
| `o_bias_done` | Out | `1` | 1-cycle / level completion flag once all N INT32 bias words are captured |
| `i_w_data` | In | `[N*DATA_W-1:0]` | Packed N x INT8 weight / 32-bit INT32 bias data entering bias_collector |
| `o_bias_vec` | Out | `[N*ACC_W-1:0]` | Captured N x 32-bit bias vector held stable across all TK K-tiles |

### M7 — `axi_stream_slave_if` (`rtl/accel/axi_stream_slave_if/axi_stream_slave_if.v`)
**Title:** Dual-Channel AXI4-Stream Ingress Interface (axi_stream_slave_if) · **Owner/Stage:** Member 2 (Ingress)  
**Normative Rules:** E2 (ignore w_tlast), R2/R3 (pop strobes), R17.1 (soft_rst clears FIFOs & collector).

Clean structural wrapper uniting two sync_fifo (M7a) instances (activation & weight/bias) and bias_collector (M7b). Presents independent AXI4-Stream slave ports s_axis_act and s_axis_w with zero combinational paths from downstream datapath_en to TREADY. Weight channel carries tuser (1 = INT32 bias word, 0 = packed N x INT8 weights); weight tlast is ignored by FSM per Errata E2.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `DATA_W` | `8` |
| `ACC_W` | `32` |

**Input / Output Ports (24 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_bias_en` | In | `1` | Config bit: 1 = add INT32 bias_vec on first K-tile; 0 = start from 0 |
| `i_s_axis_act_tvalid` | In | `1` | AXI4-Stream activation valid |
| `i_s_axis_act_tlast` | In | `1` | AXI4-Stream activation tile-last flag |
| `o_s_axis_act_tready` | Out | `1` | AXI4-Stream activation ready (backpressure) |
| `i_s_axis_w_tvalid` | In | `1` | AXI4-Stream weight/bias valid |
| `i_s_axis_w_tlast` | In | `1` | AXI4-Stream weight channel tlast (producer convention, ignored per E2) |
| `i_s_axis_w_tuser` | In | `1` | AXI4-Stream weight channel user bit (1=INT32 bias, 0=weight) |
| `o_s_axis_w_tready` | Out | `1` | AXI4-Stream weight/bias ready |
| `i_fsm_act_pop` | In | `1` | Activation FIFO pop strobe from control_fsm (R2) |
| `i_fsm_w_pop` | In | `1` | Weight/bias FIFO pop strobe from control_fsm (R3) |
| `i_load_bias_en` | In | `1` | Asserted by control_fsm during ST_LOAD_BIAS to capture N INT32 bias beats |
| `o_act_valid` | Out | `1` | Indicates activation skid FIFO has valid beat ready |
| `o_act_last` | Out | `1` | Head tlast bit of activation channel |
| `o_w_valid` | Out | `1` | Indicates weight skid FIFO has valid beat ready |
| `o_w_last` | Out | `1` | Head tlast bit of weight channel (ignored by FSM per Errata E2) |
| `o_bias_done` | Out | `1` | 1-cycle / level completion flag once all N INT32 bias words are captured |
| `i_s_axis_act_tdata` | In | `[N*DATA_W-1:0]` | AXI4-Stream activation beat data (N x INT8) |
| `i_s_axis_w_tdata` | In | `[N*DATA_W-1:0]` | AXI4-Stream weight/bias beat data (N x INT8 or 32b bias) |
| `o_act_vec` | Out | `[N*DATA_W-1:0]` | Head activation beat feeding act_skew |
| `o_w_vec` | Out | `[N*DATA_W-1:0]` | Head weight beat feeding w_skew |
| `o_bias_vec` | Out | `[N*ACC_W-1:0]` | Captured N x 32-bit bias vector held stable across all TK K-tiles |

### M8 — `axi_stream_master_if` (`rtl/accel/axi_stream_master_if/axi_stream_master_if.v`)
**Title:** Standalone AXI4-Stream Egress Skid FIFO (axi_stream_master_if) · **Owner/Stage:** Member 5 (Egress)  
**Normative Rules:** R6 (pipe_en strictly M8->M9), R7 (egress_ack handshake), ARM IHI0051 TVALID stability.

Standalone AXI4-Stream master egress buffer residing in the always-on i_clk domain (never frozen by DCE) so downstream consumers (CPU PIO or Stage 3 DMA) can drain results anytime. Uses a depth-4 skid FIFO (EFF_EGRESS_D=4 in deep-pipe mode) with registered o_pipe_en <= (next_occ <= 1), reserving headroom for in-flight beats so overflow is mathematically impossible under arbitrary backpressure. FIFO pop is strictly controlled by m_axis_out_tvalid && m_axis_out_tready (never gated by pipe_en). Signals o_egress_pending to M9 until the final output beat completes handshake and M9 pulses i_egress_ack (Rule R7).

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `DATA_W` | `8` |
| `EGRESS_FIFO_D` | `3` |

**Input / Output Ports (13 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_datapath_en` | In | `1` | Unified datapath advance enable (R1); holds all internal registers when 0 |
| `i_ppu_valid_in` | In | `1` | Valid strobe for requantized beat entering M8 skid FIFO |
| `i_ppu_tlast_in` | In | `1` | Counter-derived tile-last marker entering M8 skid FIFO (R10) |
| `i_m_axis_tready` | In | `1` | AXI4-Stream downstream ready (never gated by pipe_en) |
| `i_egress_ack` | In | `1` | 1-cycle acknowledge from control_fsm clearing egress_pending after drain (R7) |
| `o_m_axis_tvalid` | Out | `1` | AXI4-Stream egress output valid (held stable until TREADY) |
| `o_m_axis_tlast` | Out | `1` | AXI4-Stream egress tile-last flag (counter-derived, R10) |
| `o_egress_pending` | Out | `1` | Asserted while egress skid FIFO holds un-drained output beats |
| `i_ppu_data_in` | In | `[N*DATA_W-1:0]` | Packed N x 8-bit requantized output beat entering M8 skid FIFO |
| `o_m_axis_tdata` | Out | `[N*DATA_W-1:0]` | AXI4-Stream egress packed N x INT8 requantized output data |

### M9 — `control_fsm` (`rtl/accel/fsm/control_fsm.v`)
**Title:** Multi-Tile & Zero-Bubble K-Tiling Sequencer (control_fsm) · **Owner/Stage:** Member 6 (FSM)  
**Normative Rules:** R1–R7, R9–R10, R17.1, R18, R19.

Master hardware sequencer implementing explicit 1-hot state transitions: ST_IDLE -> ST_LOAD_BIAS (optional) -> ST_PRELOAD_W0 -> ST_COMPUTE -> ST_DRAIN. Enforces Rule R18 tile loop order (tile_j outer -> tile_i inner -> k_cnt innermost), dedicated preload_cnt (Rule R19 freezes row_cnt outside ST_COMPUTE), 1-cycle N-bit load_w_ctrl / swap_w_ctrl pulses (Rules R4/R5), unified stall o_datapath_en = !soft_rst && i_pipe_en && advance (Rule R1, with i_rst_n excluded from combinational datapath_en for 220 MHz closure), a 2N-1 depth metadata shift register with 2-cycle/1-cycle BSRAM lookahead taps (Rule R9), counter-derived tlast (Rule R10), and 32-bit total & active cycle performance counters.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `TK_W` | `8` |
| `TM_W` | `8` |
| `TP_W` | `8` |
| `MAX_TILE_ROWS` | `16` |
| `ROW_ADDR_W` | `$clog2(MAX_TILE_ROWS)` |
| `ROW_CNT_W` | `$clog2(MAX_TILE_ROWS + 1)` |
| `EXTRA_PIPE` | `0` |

**Input / Output Ports (36 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_soft_rst` | In | `1` | 1-cycle synchronous soft-reset pulse (R17.1: clears state/FIFOs, retains config) |
| `i_start_pulse` | In | `1` | 1-cycle start pulse from accel_reg_file CTRL[0] write |
| `i_bias_en` | In | `1` | Config bit: 1 = add INT32 bias_vec on first K-tile; 0 = start from 0 |
| `i_act_valid` | In | `1` | Indicates activation skid FIFO holds a valid beat |
| `i_act_last` | In | `1` | Activation beat TLAST flag from ingress skid FIFO |
| `i_w_valid` | In | `1` | Indicates weight/bias skid FIFO holds a valid beat |
| `i_bias_done` | In | `1` | Hardware status / handshake indicator |
| `i_pipe_en` | In | `1` | Downstream pipeline enable from egress skid FIFO (R6, internal M8->M9 only) |
| `i_egress_pending` | In | `1` | Asserted by M8 while un-drained output beats remain in egress FIFO |
| `o_fsm_act_pop` | Out | `1` | Activation FIFO pop strobe driven to axi_stream_slave_if (R2) |
| `o_fsm_w_pop` | Out | `1` | Weight/bias FIFO pop strobe driven to axi_stream_slave_if (R3) |
| `o_load_bias_en` | Out | `1` | Asserted during ST_LOAD_BIAS to route weight beats to bias_collector |
| `o_load_w_ctrl` | Out | `[N-1:0]` | N-bit 1-cycle weight-load pulse aligned to preload_cnt==0 (R4) |
| `o_swap_w_ctrl` | Out | `[N-1:0]` | N-bit 1-cycle weight-swap pulse aligned to row_cnt==0 (R5) |
| `o_load_w_raw` | Out | `1` | Un-replicated 1-bit weight-load pulse feeding pipeline cut |
| `o_swap_w_raw` | Out | `1` | Un-replicated 1-bit weight-swap pulse feeding pipeline cut |
| `o_acc_valid` | Out | `1` | Metadata pipe valid output aligned to accum_bank (2N-1 latency, R9) |
| `o_acc_first_k` | Out | `1` | Metadata pipe first_k flag aligned to accum_bank |
| `o_acc_first_k_pre1` | Out | `1` | 1-cycle early first_k lookahead for SDPB OREG pre-mux |
| `o_acc_last_k` | Out | `1` | Metadata pipe last_k flag triggering PPU on final K-tile |
| `o_acc_tlast` | Out | `1` | Counter-derived tile-last marker aligned to final output row (R10) |
| `o_egress_ack` | Out | `1` | 1-cycle pulse from M9 acknowledging completed egress drain (R7) |
| `i_cfg_tk` | In | `[TK_W-1:0]` | Configured K-tile count TK (1..255) |
| `i_cfg_m_rows` | In | `[ROW_CNT_W-1:0]` | Configured rows per output tile Mtile (N..16) |
| `i_cfg_tm` | In | `[TM_W-1:0]` | Configured M-dimension tile count TM (1..255) |
| `i_cfg_tp` | In | `[TP_W-1:0]` | Configured P-dimension tile count TP (1..255) |
| `o_acc_row_idx` | Out | `[ROW_ADDR_W-1:0]` | Metadata pipe row index (0..Mtile-1) for accum_bank write port |
| `o_acc_row_idx_pre2` | Out | `[ROW_ADDR_W-1:0]` | 2-cycle early row index for SDPB accumulator read port address |
| `o_busy` | Out | `1` | Accelerator busy flag (1 from start_pulse until final egress drain) |
| `o_done` | Out | `1` | Hardware status / handshake indicator |
| `o_tile_done_pulse` | Out | `1` | 1-cycle pulse setting clear-on-read STATUS[3] (tile_done) |
| `o_stall_flag` | Out | `1` | Live stall observability flag (busy && !datapath_en, R6) |
| `o_cycle_cnt` | Out | `[31:0]` | 32-bit total cycle counter (start_pulse to final m_axis_out_tlast) |
| `o_active_cyc_cnt` | Out | `[31:0]` | 32-bit active compute cycle counter (ST_COMPUTE && datapath_en) |

### M10 — `axi_lite_slave_if` (`rtl/accel/axi_lite_slave_if/axi_lite_slave_if.v`)
**Title:** Shared Reusable AXI4-Lite Slave Bridge (axi_lite_slave_if) · **Owner/Stage:** Member 4 (AXI-Lite)  
**Normative Rules:** ARM IHI0022E AXI4-Lite compliance, decoupled AW/W, SLVERR propagation.

Reusable ARM AMBA AXI4-Lite slave protocol bridge instantiated in both systolic_accelerator_top (M12) and axi_lite_spi_master (M16). Captures AW and W channels completely independently (handles AW-first, W-first, or simultaneous AW+W arrivals without deadlock), emits a single-cycle reg_wr_en or reg_rd_en strobe to the backing register file, and translates reg_wr_err / reg_rd_err into AXI4-Lite BRESP / RRESP = 2'b10 (SLVERR) or 2'b00 (OKAY).

**Parameters:**

| Parameter | Default |
|---|---|
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |

**Input / Output Ports (28 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |
| `o_reg_wr_en` | Out | `1` | Internal register write-enable pulse (1 cycle on AW+W commit) |
| `i_reg_wr_err` | In | `1` | Write error flag -> drives AXI4-Lite BRESP = SLVERR |
| `o_reg_rd_en` | Out | `1` | Internal register read-enable pulse (1 cycle on AR accept) |
| `i_reg_rd_err` | In | `1` | Read error flag -> drives AXI4-Lite RRESP = SLVERR |
| `i_s_axil_awaddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite write address channel |
| `i_s_axil_wdata` | In | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit write data channel |
| `i_s_axil_wstrb` | In | `[(AXIL_DW/8)-1:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_s_axil_araddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite read address channel |
| `i_reg_rd_data` | In | `[AXIL_DW-1:0]` | Combinational/registered 32-bit register readback data |
| `o_s_axil_rdata` | Out | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit read data channel |
| `o_reg_wr_addr` | Out | `[AXIL_AW-1:0]` | Internal word-aligned register write address |
| `o_reg_wr_data` | Out | `[AXIL_DW-1:0]` | Internal 32-bit register write data |
| `o_reg_wr_strb` | Out | `[(AXIL_DW/8)-1:0]` | Internal 4-bit register byte write strobe |
| `o_reg_rd_addr` | Out | `[AXIL_AW-1:0]` | Internal word-aligned register read address |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |

### M11 — `accel_reg_file` (`rtl/accel/accel_reg_file/accel_reg_file.v`)
**Title:** Accelerator Control, Config & Telemetry Register File (accel_reg_file) · **Owner/Stage:** Member 5 (Regs)  
**Normative Rules:** R16 (level-sensitive done_irq), R17.1 (config retained across soft_rst), SLVERR checks.

Implements the 8 memory-mapped 32-bit registers at offsets 0x00–0x1C. Locks TILE_CFG, PPU_CFG, QUANT_CFG, and TILE_CNT writes while i_busy == 1 (returning SLVERR), retains all configuration across start_pulse and soft_rst (Rule R17.1) for seamless back-to-back layers, manages sticky level-sensitive STATUS[1] (done -> o_done_irq, cleared only by CTRL[2] done_clear), and clears STATUS[3] (tile_done) on read.

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |
| `DATA_W` | `8` |
| `TK_W` | `8` |
| `TM_W` | `8` |
| `TP_W` | `8` |
| `MAX_TILE_ROWS` | `16` |
| `ROW_CNT_W` | `$clog2(MAX_TILE_ROWS + 1)` |
| `M0_W` | `16` |
| `SHIFT_W` | `5` |

**Input / Output Ports (28 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_reg_wr_en` | In | `1` | Internal register write-enable pulse (1 cycle on AW+W commit) |
| `i_reg_wr_strb` | In | `[AXIL_DW/8-1:0]` | Internal 4-bit register byte write strobe |
| `i_reg_rd_en` | In | `1` | Internal register read-enable pulse (1 cycle on AR accept) |
| `o_reg_wr_err` | Out | `1` | Write error flag -> drives AXI4-Lite BRESP = SLVERR |
| `o_reg_rd_err` | Out | `1` | Read error flag -> drives AXI4-Lite RRESP = SLVERR |
| `i_fsm_busy` | In | `1` | Hardware status / handshake indicator |
| `i_fsm_done` | In | `1` | Hardware status / handshake indicator |
| `i_fsm_tile_done_pulse` | In | `1` | Hardware status / handshake indicator |
| `i_stall_flag` | In | `1` | Hardware status / handshake indicator |
| `o_start_pulse` | Out | `1` | 1-cycle start pulse emitted on CTRL[0] write |
| `i_reg_wr_addr` | In | `[AXIL_AW-1:0]` | Internal word-aligned register write address |
| `i_reg_wr_data` | In | `[AXIL_DW-1:0]` | Internal 32-bit register write data |
| `i_reg_rd_addr` | In | `[AXIL_AW-1:0]` | Internal word-aligned register read address |
| `i_fsm_cycle_cnt` | In | `[31:0]` | Hardware counter / occupancy signal |
| `i_fsm_active_cyc_cnt` | In | `[31:0]` | Hardware counter / occupancy signal |
| `o_reg_rd_data` | Out | `[AXIL_DW-1:0]` | Combinational/registered 32-bit register readback data |
| `o_cfg_tk` | Out | `[TK_W-1:0]` | Quasi-static configuration field from register file |
| `o_cfg_m_rows` | Out | `[ROW_CNT_W-1:0]` | Quasi-static configuration field from register file |
| `o_cfg_tm` | Out | `[TM_W-1:0]` | Quasi-static configuration field from register file |
| `o_cfg_tp` | Out | `[TP_W-1:0]` | Quasi-static configuration field from register file |
| `o_act_mode` | Out | `[1:0]` | Configured PPU activation mode (0=Bypass, 1=ReLU, 2=LeakyReLU) |
| `o_bias_en` | Out | `1` | Configured bias enable bit (1=add INT32 bias, 0=skip ST_LOAD_BIAS) |
| `o_out_zp` | Out | `[DATA_W-1:0]` | Configured signed INT8 output zero-point offset |
| `o_quant_m0` | Out | `[M0_W-1:0]` | Configured unsigned 16-bit fixed-point multiplier M0 |
| `o_quant_shift` | Out | `[SHIFT_W-1:0]` | Configured 5-bit right-shift amount s (0..31) |
| `o_done_irq` | Out | `1` | Level-sensitive accelerator completion interrupt (R16, equals sticky STATUS[1]) |

### M12 — `systolic_accelerator_top` (`rtl/accel/systolic_accelerator_top.v`)
**Title:** AI Accelerator Top-Level Wrapper + Hard GW5A DCE Clock-Tree Gate · **Owner/Stage:** Member 3 (Top)  
**Normative Rules:** E1, E2, R1–R10, R17–R19; verified at both N=4 (silicon) and N=8 (simulation).

Integrates Modules M1–M11 into a single AXI4-Lite + triple AXI4-Stream IP core. Performs E1/R8 10-bit lane packing into u_act_skew, places registered pipeline cuts (r_dp_en_*_d1) inside the compute domain, and when USE_DCE_CG=1 (enabled in Full-SoC, 0 in single-clock Stage 1.5 demo) instantiates a hard GW5A DCE primitive (u_dp_dce) that dynamically freezes w_clk_dp to 0 MHz for 98.76% of mixed SoC time (with a local r_dp_rst_n synchronizer and 2-cycle drain tail), closing w_clk_dp = 220.185 MHz (0/0/0) post-PnR!

**Parameters:**

| Parameter | Default |
|---|---|
| `N` | `4` |
| `DATA_W` | `8` |
| `ACC_W` | `32` |
| `MAX_TILE_ROWS` | `16` |
| `ROW_ADDR_W` | `$clog2(MAX_TILE_ROWS)` |
| `ROW_CNT_W` | `$clog2(MAX_TILE_ROWS + 1)` |
| `TK_W` | `8` |
| `TM_W` | `8` |
| `TP_W` | `8` |
| `M0_W` | `16` |
| `SHIFT_W` | `5` |
| `EGRESS_FIFO_D` | `3` |
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |
| `USE_OP_ISOL` | `0` |
| `USE_DCE_CG` | `0` |

**Input / Output Ports (34 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |
| `i_s_axis_act_tvalid` | In | `1` | AXI4-Stream activation valid |
| `i_s_axis_act_tlast` | In | `1` | AXI4-Stream activation tile-last flag |
| `o_s_axis_act_tready` | Out | `1` | AXI4-Stream activation ready (backpressure) |
| `i_s_axis_w_tvalid` | In | `1` | AXI4-Stream weight/bias valid |
| `i_s_axis_w_tlast` | In | `1` | AXI4-Stream weight channel tlast (producer convention, ignored per E2) |
| `i_s_axis_w_tuser` | In | `1` | AXI4-Stream weight channel user bit (1=INT32 bias, 0=weight) |
| `o_s_axis_w_tready` | Out | `1` | AXI4-Stream weight/bias ready |
| `o_m_axis_out_tvalid` | Out | `1` | AXI4-Stream egress output valid |
| `o_m_axis_out_tlast` | Out | `1` | AXI4-Stream egress tile-last flag (counter-derived, R10) |
| `i_m_axis_out_tready` | In | `1` | AXI4-Stream egress output ready |
| `i_s_axil_awaddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite write address channel |
| `i_s_axil_wdata` | In | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit write data channel |
| `i_s_axil_wstrb` | In | `[(AXIL_DW/8)-1:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_s_axil_araddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite read address channel |
| `i_s_axis_act_tdata` | In | `[N*DATA_W-1:0]` | AXI4-Stream activation beat data (N x INT8) |
| `i_s_axis_w_tdata` | In | `[N*DATA_W-1:0]` | AXI4-Stream weight/bias beat data (N x INT8 or 32b bias) |
| `o_s_axil_rdata` | Out | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit read data channel |
| `o_m_axis_out_tdata` | Out | `[N*DATA_W-1:0]` | AXI4-Stream requantized output beat (N x INT8) |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |
| `o_done_irq` | Out | `1` | Level-sensitive accelerator completion interrupt (R16, equals sticky STATUS[1]) |
| `o_busy_flag` | Out | `1` | External busy status output (drives PMU auto-Turbo DFS & DCE control) |

---
## 4. SPI Master IP Register Map & Module-by-Module Specifications (`M13–M16`)

![SPI Master IP Architecture](../img/06_spi_master.svg)

| Offset | Name | Access | Reset | Bit Fields |
|---|---|---|---|---|
| `0x00` | `SPI_CTRL` | R/W | `0x01` | `[0]` `cs_n` · `[1]` `aux_dc` · `[2]` `aux_rst_n` · `[3]` `cpol` · `[4]` `cpha` · `[6:5]` `sample_delay` · `[7]` `spi_irq_en` |
| `0x04` | `SPI_STATUS` | R | `0x02` | `[0]` `rx_valid` · `[1]` `tx_empty` · `[2]` `rx_overrun` (COR) · `[3]` `tx_full` · `[4]` `busy` |
| `0x08` | `SPI_CLK_DIV` | R/W | `124` | `[15:0]` Divider (`1–65535`; `0` → `SLVERR`): `fSCLK = fclk / (2*(div+1))` (`div=1`@50M / `div=8`@216.7M for 12M LCD) |
| `0x0C` | `SPI_TX_DATA` | W | `—` | `[7:0]` Push byte to TX FIFO (`SLVERR` if full) |
| `0x10` | `SPI_RX_DATA` | R | `—` | `[7:0]` Pop byte from RX FIFO (`SLVERR` if empty) |

### M13 — `spi_master_core` (`rtl/spi/spi_master_core.v`)
**Title:** Full-Duplex SPI Master Shift Engine (spi_master_core) · **Owner/Stage:** Member 8 (SPI Core)  
**Normative Rules:** R11 (glitch-free SPI clock-edge equations), clk_div >= 1.

Full-duplex MSB-first SPI engine supporting all four CPOL/CPHA modes (Modes 0–3). Generates glitch-free SCLK edges per Rule R11 at f_SCLK = f_clk / (2 * (clk_div + 1)) with clk_div clamped >= 1. Includes a 2-bit programmable MISO sample_delay (0..3 system cycles) for compensating external PMOD/cable round-trip delay at high frequencies (216.67 MHz Turbo).

**Parameters:**

| Parameter | Default |
|---|---|
| `DIV_W` | `16` |
| `SPI_W` | `8` |

**Input / Output Ports (14 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_tx_start` | In | `1` | 1-cycle strobe launching an 8-bit full-duplex SPI byte transfer |
| `i_cpol` | In | `1` | SPI Clock Polarity (0 = idle low, 1 = idle high) |
| `i_cpha` | In | `1` | SPI Clock Phase (0 = sample leading edge, 1 = sample trailing edge) |
| `i_sample_delay` | In | `[1:0]` | 2-bit MISO sampling delay (0..3 system cycles) for high-speed PCB skew |
| `o_spi_sclk` | Out | `1` | SPI serial clock output pin (glitch-free edges per R11) |
| `o_spi_mosi` | Out | `1` | SPI Master-Out Slave-In serial data output pin |
| `o_rx_done` | Out | `1` | 1-cycle pulse signaling completion of 8-bit SPI transfer |
| `o_busy` | Out | `1` | Accelerator busy flag (1 from start_pulse until final egress drain) |
| `i_spi_miso` | In | `1` | SPI Master-In Slave-Out serial data input pin |
| `i_clk_div` | In | `[DIV_W-1:0]` | 16-bit SPI SCLK divider: fSCLK = fclk / (2 * (clk_div + 1)), clamped >= 1 |
| `i_tx_data` | In | `[SPI_W-1:0]` | 8-bit TX byte latched on i_tx_start (MSB shifted out first) |
| `o_rx_data` | Out | `[SPI_W-1:0]` | 8-bit received byte captured from MISO |

### M14 — `spi_fifo` (`rtl/spi/spi_fifo.v`)
**Title:** Parameterized Depth-8 FWFT SPI FIFO (spi_fifo) · **Owner/Stage:** Member 7 (SPI)  
**Normative Rules:** R12 (FWFT head enables zero-bubble auto-feed launch).

Standalone depth-8, 8-bit First-Word-Fall-Through synchronous FIFO instantiated twice inside M16 (one TX FIFO, one RX FIFO). Provides single-cycle synchronous flush and simultaneous push/pop support for uninterrupted 12.5 MHz LCD burst streaming.

**Parameters:**

| Parameter | Default |
|---|---|
| `DATA_W` | `8` |
| `DEPTH` | `8` |
| `PTR_W` | `$clog2(DEPTH)` |

**Input / Output Ports (10 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_flush` | In | `1` | Synchronous FIFO flush control |
| `i_wr_en` | In | `1` | FIFO write push strobe |
| `i_rd_en` | In | `1` | FIFO read pop strobe (FWFT head advances on next cycle) |
| `o_full` | Out | `1` | FIFO full flag (blocks upstream TREADY when asserted) |
| `o_empty` | Out | `1` | FIFO empty flag (deasserts downstream valid when asserted) |
| `i_wr_data` | In | `[DATA_W-1:0]` | Input data word to enqueue into FIFO |
| `o_rd_data` | Out | `[DATA_W-1:0]` | First-Word-Fall-Through (FWFT) head data output |
| `o_count` | Out | `[PTR_W:0]` | Hardware counter / occupancy signal |

### M15 — `spi_reg_file` (`rtl/spi/spi_reg_file.v`)
**Title:** SPI MMIO Register File & Interrupt Generator (spi_reg_file) · **Owner/Stage:** Member 7 (SPI)  
**Normative Rules:** R16 (level-sensitive spi_irq), sticky clear-on-read rx_overrun, SLVERR interlocks.

Implements the 5 memory-mapped SPI registers at offsets 0x00–0x10. Enforces SLVERR on writing clk_div == 0, pushing to a full TX FIFO, popping from an empty RX FIFO, or illegal R/W direction. Drives manual cs_n, aux_dc, aux_rst_n pins and level-sensitive o_spi_irq = spi_irq_en && rx_valid (Rule R16).

**Parameters:**

| Parameter | Default |
|---|---|
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |
| `DIV_W` | `16` |
| `SPI_W` | `8` |

**Input / Output Ports (30 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_reg_wr_en` | In | `1` | Internal register write-enable pulse (1 cycle on AW+W commit) |
| `i_reg_wr_strb` | In | `[(AXIL_DW/8)-1:0]` | Internal 4-bit register byte write strobe |
| `i_reg_rd_en` | In | `1` | Internal register read-enable pulse (1 cycle on AR accept) |
| `o_reg_wr_err` | Out | `1` | Write error flag -> drives AXI4-Lite BRESP = SLVERR |
| `o_reg_rd_err` | Out | `1` | Read error flag -> drives AXI4-Lite RRESP = SLVERR |
| `i_tx_full` | In | `1` | SPI TX FIFO full flag (triggers SLVERR on TX_DATA write) |
| `i_tx_empty` | In | `1` | SPI TX FIFO empty flag |
| `i_rx_full` | In | `1` | SPI RX FIFO full flag (sets sticky rx_overrun on new byte) |
| `i_rx_empty` | In | `1` | SPI RX FIFO empty flag (triggers SLVERR on RX_DATA read) |
| `i_core_busy` | In | `1` | Hardware status / handshake indicator |
| `i_core_rx_done` | In | `1` | Hardware status / handshake indicator |
| `o_tx_push` | Out | `1` | 1-cycle strobe pushing byte from SPI_TX_DATA write into TX FIFO |
| `o_rx_pop` | Out | `1` | 1-cycle strobe popping byte from RX FIFO on SPI_RX_DATA read |
| `i_reg_wr_addr` | In | `[AXIL_AW-1:0]` | Internal word-aligned register write address |
| `i_reg_wr_data` | In | `[AXIL_DW-1:0]` | Internal 32-bit register write data |
| `i_reg_rd_addr` | In | `[AXIL_AW-1:0]` | Internal word-aligned register read address |
| `i_rx_fifo_data` | In | `[SPI_W-1:0]` | SPI RX FIFO interface signal (i_rx_fifo_data) |
| `o_reg_rd_data` | Out | `[AXIL_DW-1:0]` | Combinational/registered 32-bit register readback data |
| `o_tx_push_data` | Out | `[SPI_W-1:0]` | 8-bit TX data byte routed from SPI_TX_DATA register to TX FIFO |
| `o_cfg_dly` | Out | `[1:0]` | Quasi-static configuration field from register file |
| `o_cfg_div` | Out | `[DIV_W-1:0]` | Quasi-static configuration field from register file |
| `o_cfg_cpol` | Out | `1` | Quasi-static configuration field from register file |
| `o_cfg_cpha` | Out | `1` | Quasi-static configuration field from register file |
| `o_spi_irq_en` | Out | `1` | SPI interrupt enable bit from SPI_CTRL[7] |
| `o_rx_overrun` | Out | `1` | Sticky clear-on-read RX FIFO overrun status flag |
| `o_spi_cs_n` | Out | `1` | Manual active-low SPI chip-select output pin (from SPI_CTRL[0]) |
| `o_aux_dc` | Out | `1` | Auxiliary Data/Command output pin (ST7735S LCD D/C, SPI_CTRL[1]) |
| `o_aux_rst_n` | Out | `1` | Auxiliary active-low peripheral reset pin (LCD RST_n, SPI_CTRL[2]) |

### M16 — `axi_lite_spi_master` (`rtl/spi/axi_lite_spi_master.v`)
**Title:** Standalone AXI4-Lite SPI Master IP Top (axi_lite_spi_master) · **Owner/Stage:** Member 7 (SPI Top)  
**Normative Rules:** R11, R12 (auto-feed + single-driver flush), R16 (level IRQ).

Complete standalone AXI4-Lite SPI Master peripheral integrating M10, M13, M14 (x2), and M15 plus the internal auto-feed state engine (Rule R12: launch = !tx_empty && !busy && !tx_start, registering tx_data into M13 for back-to-back byte bursts). Instantiated twice in the SoC: SPI0 (0x4001_0000) drives the 0.96" ST7735S IPS LCD; SPI1 (0x4005_0000) provides auxiliary / loopback self-test.

**Parameters:**

| Parameter | Default |
|---|---|
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |
| `DIV_W` | `16` |
| `SPI_W` | `8` |
| `SPI_FIFO_D` | `8` |

**Input / Output Ports (26 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |
| `i_s_axil_awaddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite write address channel |
| `i_s_axil_wdata` | In | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit write data channel |
| `i_s_axil_wstrb` | In | `[(AXIL_DW/8)-1:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_s_axil_araddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite read address channel |
| `i_spi_miso` | In | `1` | SPI Master-In Slave-Out serial data input pin |
| `o_s_axil_rdata` | Out | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit read data channel |
| `o_spi_sclk` | Out | `1` | SPI serial clock output pin (glitch-free edges per R11) |
| `o_spi_mosi` | Out | `1` | SPI Master-Out Slave-In serial data output pin |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |
| `o_spi_cs_n` | Out | `1` | Manual active-low SPI chip-select output pin (from SPI_CTRL[0]) |
| `o_aux_dc` | Out | `1` | Auxiliary Data/Command output pin (ST7735S LCD D/C, SPI_CTRL[1]) |
| `o_aux_rst_n` | Out | `1` | Auxiliary active-low peripheral reset pin (LCD RST_n, SPI_CTRL[2]) |
| `o_spi_irq` | Out | `1` | Level-sensitive SPI interrupt (R16: spi_irq_en && rx_valid) |

---
## 5. Verification Plan, Golden Model & Test Matrix

| Suite | Target Modules | Scenarios Covered | Status |
|---|---|---|---|
| `U1–U8` (`tb_mac_pe` .. `tb_control_fsm`) | `M1–M11` | MAC shadow swap, skew/deskew exact latency, 4×4 GEMM, 4 accum modes, PPU saturation/ties/ReLU/Leaky, AXI-S skid & backpressure, AXI-Lite decoupled AW/W + SLVERR, 1-hot FSM | ✅ **10/10 PASS** |
| `S1–S4` (`tb_spi_master`) | `M13–M16` | SPI Modes 0–3, `clk_div` clamp & `SLVERR`, depth-8 TX/RX FIFOs, sticky `rx_overrun`, manual `cs_n` & aux pins | ✅ **PASS** |
| `T1–T7` (`tb_systolic_top`, `N=4` & `N=8`) | `M12` | `4×4×4` (`TK=1`), `4×16×4` (`TK=4`), `12×16×8` multi-tile (`TM×TP`), `7×11×5` zero-padding, random backpressure, `R17.1` `soft_rst`, saturation/ties/LeakyReLU, back-to-back layers | ✅ **PASS (`N=4` & `N=8`, 0 err)** |
| `tb_stage15_rom_demo` | Stage 1.5 | Golden `4×8×4` GEMM + `32×32` 4-Ch Conv2D + ST7735S LCD SPI + 4-page buttons | ✅ **PASS** |
| `tb_soc_full` | Stage 2 + 3 | Full `217.25 MHz` Open-Source RV32I Turbo SoC executing compiled C firmware: R15 Trap, Stage 2 PIO+`IRQ0`, Stage 3 DMA single/multi-tile + 2-Layer CNN (`Conv2D + 4×16 FC`), Dual SPI+`IRQ1`, `SW1` ReLU/Leaky sparsity delta | ✅ **PASS (`554,662` cyc, 0 err)** |

---
## 6. Open-Source Stage 2 & Stage 3 RISC-V Turbo SoC Module Specifications (`S1–S11`)

![Stage 2 + Stage 3 RISC-V Turbo SoC](../img/05_soc_stage2.svg)

### 6.1 SoC Memory Map (`0x0000_0000` – `0x8000_7FFF`)

| Region | Base | Size | Module | Notes |
|---|---|---|---|---|
| Trap / Unmapped | `0x0000_0000` | Default | `soc_axil_default_slave` | Rule `R15`: decoupled AW/W, always `SLVERR` / `0xDEAD_BEEF` |
| AI Accelerator | `0x4000_0000` | 64 B | `systolic_accelerator_top` | Frozen Stage-1 `M12` (`N=4`, `6.933 GOPS`, `DCE` clock-gated) |
| SPI Master #0 | `0x4001_0000` | 64 B | `axi_lite_spi_master` | Drives ST7735S `0.96"` IPS LCD + `irq[1]` |
| Stream PIO (Stage 2) | `0x4002_0000` | 64 B | `soc_stream_pio` | `E3`/`R13`/`R14` atomic MMIO ↔ AXI4-Stream (`0x00–0x14`) |
| Stream DMA (Stage 3) | `0x4003_0000` | 64 B | `soc_stream_dma` | LUT-only (`0` DSP) 3-channel descriptor DMA (`0x00–0x20`) |
| GPIO + Timer + PMU | `0x4004_0000` | 64 B | `soc_gpio_axil` | LEDs, BTN 4+4, Timer, `PMU_CTRL(0x10)`, `SPARSITY(0x14)`, `TURBO(0x18)` |
| SPI Master #1 | `0x4005_0000` | 64 B | `axi_lite_spi_master` | Auxiliary SPI Master / Loopback self-test |
| Unified ITCM/DTCM | `0x8000_0000` | 32 KB | `soc_bram_axil` | `16× DPB` `OREG` TDP BSRAM (Port A=CPU, Port B=DMA; OOB → `SLVERR`) |

### S1 — `rv32i_turbo_core` (`rtl/soc/rv32i_turbo_core.v`)
**Title:** Custom 241.9 MHz Open-Source RV32I Processor (rv32i_turbo_core) · **Owner/Stage:** Stage 2 SoC  
**Normative Rules:** R16 (level-sensitive irq[31:0]), 0 DSPs, 100% open-source.

100% open-source RV32I processor engineered specifically to break PicoRV32's 164.6 MHz ceiling on GW5A-LV25MG121NES without using encrypted vendor soft cores. Features a 2x SDPB OREG Register File (100% state-gated CEB/OCE -> -88.3% RF switching), zero-pre-mux 16-bit split-carry adder/subtractor, 4b/1b iterative barrel shifter, explicit 1-hot FSM, 0 DSPs, and 100% registered AXI4-Lite I/O — reaching 241.875 MHz standalone (2 Logic Levels, 0/0 violations). 100% binary- and IRQ-compatible with picorv32_axi (PROGADDR_RESET = 0x8000_0000, PROGADDR_IRQ = 0x8000_0020, custom getq/setq/retirq/maskirq opcodes; selectable via USE_TURBO_CPU=0).

**Parameters:**

| Parameter | Default |
|---|---|
| `PROGADDR_RESET` | `32'h8000_0000` |
| `PROGADDR_IRQ` | `32'h8000_0020` |
| `STACKADDR` | `32'h8000_7FF0` |

**Input / Output Ports (19 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `o_trap` | Out | `1` | Asserted if CPU encounters an illegal instruction or bus fault (0 in passing runs) |
| `o_axil_awvalid` | Out | `1` | AXI4-Lite write address valid |
| `i_axil_awready` | In | `1` | AXI4-Lite write address ready |
| `o_axil_awaddr` | Out | `[31:0]` | AXI4-Lite write address channel |
| `o_axil_wvalid` | Out | `1` | AXI4-Lite write data valid |
| `i_axil_wready` | In | `1` | AXI4-Lite write data ready |
| `o_axil_wdata` | Out | `[31:0]` | AXI4-Lite 32-bit write data channel |
| `o_axil_wstrb` | Out | `[3:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_axil_bvalid` | In | `1` | AXI4-Lite write response valid |
| `o_axil_bready` | Out | `1` | AXI4-Lite write response ready |
| `o_axil_arvalid` | Out | `1` | AXI4-Lite read address valid |
| `i_axil_arready` | In | `1` | AXI4-Lite read address ready |
| `o_axil_araddr` | Out | `[31:0]` | AXI4-Lite read address channel |
| `i_axil_rvalid` | In | `1` | AXI4-Lite read data valid |
| `o_axil_rready` | Out | `1` | AXI4-Lite read data ready |
| `i_axil_rdata` | In | `[31:0]` | AXI4-Lite 32-bit read data channel |
| `i_irq` | In | `[31:0]` | 32-bit level-sensitive interrupt vector (R16: irq[0]=accel, irq[1]=spi0) |

### S2 — `soc_axil_decoder` (`rtl/soc/soc_axil_decoder.v`)
**Title:** 1-to-8 Full Forward+Reverse Registered AXI4-Lite Interconnect · **Owner/Stage:** Stage 2 SoC  
**Normative Rules:** Zero combinational slave->CPU timing paths, single-outstanding-transaction interlock.

Routes CPU AXI4-Lite transactions across 8 address regions (S0 Accel, S1 SPI0, S2 Stream PIO, S3 Stream DMA, S4 GPIO+PMU, S5 SPI1, S6 32 KB TCM BRAM, S7 Default Trap Slave) by decoding addr[31:16]. Inserts full registered forward (AW/W/AR) and reverse (B/R) slices, breaking all combinational slave-to-CPU paths and enabling 217.253 MHz SoC closure.

**Parameters:**

| Parameter | Default |
|---|---|
| `NUM_SLAVES` | `8` |

**Input / Output Ports (36 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_m_awaddr` | In | `[31:0]` | Master (CPU) AXI4-Lite 32-bit write address into decoder |
| `i_m_awvalid` | In | `1` | Master (CPU) AXI4-Lite write address valid |
| `o_m_awready` | Out | `1` | Decoder AXI4-Lite write address ready back to CPU |
| `i_m_wdata` | In | `[31:0]` | Master (CPU) AXI4-Lite 32-bit write data into decoder |
| `i_m_wstrb` | In | `[3:0]` | Master (CPU) AXI4-Lite 4-bit write byte strobes |
| `i_m_wvalid` | In | `1` | Master (CPU) AXI4-Lite write data valid |
| `o_m_wready` | Out | `1` | Decoder AXI4-Lite write data ready back to CPU |
| `o_m_bresp` | Out | `[1:0]` | Decoder muxed AXI4-Lite write response back to CPU (OKAY/SLVERR) |
| `o_m_bvalid` | Out | `1` | Decoder registered AXI4-Lite write response valid |
| `i_m_bready` | In | `1` | Master (CPU) AXI4-Lite write response ready |
| `i_m_araddr` | In | `[31:0]` | Master (CPU) AXI4-Lite 32-bit read address into decoder |
| `i_m_arvalid` | In | `1` | Master (CPU) AXI4-Lite read address valid |
| `o_m_arready` | Out | `1` | Decoder AXI4-Lite read address ready back to CPU |
| `o_m_rdata` | Out | `[31:0]` | Decoder registered AXI4-Lite 32-bit read data back to CPU |
| `o_m_rresp` | Out | `[1:0]` | Decoder muxed AXI4-Lite read response back to CPU (OKAY/SLVERR) |
| `o_m_rvalid` | Out | `1` | Decoder registered AXI4-Lite read response valid |
| `i_m_rready` | In | `1` | Master (CPU) AXI4-Lite read response ready |
| `o_s_awaddr` | Out | `[31:0]` | Registered forward AXI4-Lite write address broadcast to all 8 slaves |
| `o_s_wdata` | Out | `[31:0]` | Registered forward AXI4-Lite 32-bit write data broadcast to slaves |
| `o_s_wstrb` | Out | `[3:0]` | Registered forward AXI4-Lite 4-bit byte strobes broadcast to slaves |
| `o_s_araddr` | Out | `[31:0]` | Registered forward AXI4-Lite read address broadcast to all 8 slaves |
| `o_s_awvalid` | Out | `[NUM_SLAVES-1:0]` | One-hot decoded AXI4-Lite write address valid vector (1 bit/slave) |
| `i_s_awready` | In | `[NUM_SLAVES-1:0]` | Per-slave AXI4-Lite write address ready vector (NUM_SLAVES bits) |
| `o_s_wvalid` | Out | `[NUM_SLAVES-1:0]` | One-hot decoded AXI4-Lite write data valid vector (1 bit/slave) |
| `i_s_wready` | In | `[NUM_SLAVES-1:0]` | Per-slave AXI4-Lite write data ready vector (NUM_SLAVES bits) |
| `i_s_bvalid` | In | `[NUM_SLAVES-1:0]` | Per-slave AXI4-Lite write response valid vector |
| `i_s_bresp` | In | `[NUM_SLAVES*2-1:0]` | Concatenated 2-bit BRESP vector from all 8 slaves |
| `o_s_bready` | Out | `[NUM_SLAVES-1:0]` | One-hot AXI4-Lite write response ready vector to slaves |
| `o_s_arvalid` | Out | `[NUM_SLAVES-1:0]` | One-hot decoded AXI4-Lite read address valid vector (1 bit/slave) |
| `i_s_arready` | In | `[NUM_SLAVES-1:0]` | Per-slave AXI4-Lite read address ready vector (NUM_SLAVES bits) |
| `i_s_rvalid` | In | `[NUM_SLAVES-1:0]` | Per-slave AXI4-Lite read data valid vector |
| `i_s_rdata` | In | `[NUM_SLAVES*32-1:0]` | Concatenated 32-bit RDATA vector from all 8 slaves |
| `i_s_rresp` | In | `[NUM_SLAVES*2-1:0]` | Concatenated 2-bit RRESP vector from all 8 slaves |
| `o_s_rready` | Out | `[NUM_SLAVES-1:0]` | One-hot AXI4-Lite read response ready vector to slaves |

### S3 — `soc_axil_default_slave` (`rtl/soc/soc_axil_default_slave.v`)
**Title:** Rule R15 Unmapped Address Trap Slave (soc_axil_default_slave) · **Owner/Stage:** Stage 2 SoC  
**Normative Rules:** R15 (decoupled AW/W capture, unconditional SLVERR / 0xDEAD_BEEF).

Safety trap slave servicing all unmapped SoC addresses (including 0x0000_0000 NULL dereferences). Captures AW and W channels independently and responds immediately with BRESP = SLVERR (2'b10) on writes and RDATA = 0xDEAD_BEEF + RRESP = SLVERR on reads, guaranteeing the RV32I processor (which has no bus timeout) can never hang on an illegal access.

**Parameters:**

| Parameter | Default |
|---|---|
| `AXIL_DW` | `32` |

**Input / Output Ports (15 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rdata` | Out | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit read data channel |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |

### S4 — `soc_bram_axil` (`rtl/soc/soc_bram_axil.v`)
**Title:** 32 KB True Dual-Port OREG Unified ITCM/DTCM (soc_bram_axil) · **Owner/Stage:** Stage 2/3 SoC  
**Normative Rules:** OOB >= 32 KB returns SLVERR, 100% BSRAM CE/OCE power-gated.

32 KB (8,192 x 32-bit) unified instruction and data memory mapped at 0x8000_0000–0x8000_7FFF (offsets >= 32 KB return SLVERR / 0xDEADBEEF). Implemented with 16x GW5A DPB BSRAM blocks with hardware OREG enabled on both Port A (CPU AXI4-Lite byte-strobe reads/writes) and Port B (Stage 3 Stream DMA autonomous 32-bit access). Both CEA/OCEA and CEB/OCEB are 100% hardware-gated (Port B OCEB cut -99.94%). Initialized from firmware/fw_b0..b3.hex (board) or sim_b0..b3.hex (ModelSim).

**Parameters:**

| Parameter | Default |
|---|---|
| `MEM_WORDS` | `8192` |
| `ADDR_W` | `13` |
| `INIT_FILE_B0` | `""` |
| `INIT_FILE_B1` | `""` |
| `INIT_FILE_B2` | `""` |
| `INIT_FILE_B3` | `""` |

**Input / Output Ports (24 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awaddr` | In | `[15:0]` | AXI4-Lite write address channel |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wdata` | In | `[31:0]` | AXI4-Lite 32-bit write data channel |
| `i_s_axil_wstrb` | In | `[3:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_araddr` | In | `[15:0]` | AXI4-Lite read address channel |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rdata` | Out | `[31:0]` | AXI4-Lite 32-bit read data channel |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |
| `i_b_en` | In | `1` | DTCM Port B synchronous memory enable (100% CE-gated) |
| `i_b_we` | In | `1` | DTCM Port B write enable (1=store DMA output, 0=fetch W/Act) |
| `i_b_word_addr` | In | `[ADDR_W-1:0]` | DTCM Port B 32-bit word address (13 bits for 32 KB BRAM) |
| `i_b_wdata` | In | `[31:0]` | DTCM Port B 32-bit write data (captured accelerator output) |
| `o_b_rdata` | Out | `[31:0]` | DTCM Port B 32-bit OREG read data (weight/bias/activation) |

### S5 — `soc_stream_pio` (`rtl/soc/soc_stream_pio.v`)
**Title:** Stage-2 Atomic MMIO-to-AXI4-Stream Bridge (soc_stream_pio) · **Owner/Stage:** Stage 2 SoC  
**Normative Rules:** E3 (explicit 0x00–0x14 decode), R13 (write collector), R14 (data qualification).

Stage-2 programmed-I/O bridge at 0x4002_0000 enabling software to push weight/bias/activation beats and pop output beats atomically (1 beat per MMIO access, Errata E3 & Rules R13/R14). Registers: 0x00 STATUS ({r_last, r_valid, a_ready, w_ready}), 0x04 WDATA (tuser=0), 0x08 WDATA_BIAS (tuser=1), 0x0C ADATA (tlast=0), 0x10 ADATA_LAST (tlast=1), 0x14 RDATA (pop). Retained alongside Stage-3 DMA to run the live PIO-vs-DMA Cycle Race on LCD Page 2!

**Parameters:**

| Parameter | Default |
|---|---|
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |

**Input / Output Ports (32 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awaddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite write address channel |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wdata` | In | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit write data channel |
| `i_s_axil_wstrb` | In | `[3:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_araddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite read address channel |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rdata` | Out | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit read data channel |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |
| `o_m_axis_w_tdata` | Out | `[AXIL_DW-1:0]` | AXI4-Stream weight/bias beat data (N x INT8 or 32b bias) |
| `o_m_axis_w_tvalid` | Out | `1` | AXI4-Stream weight/bias valid |
| `o_m_axis_w_tuser` | Out | `1` | AXI4-Stream weight channel user bit (1=INT32 bias, 0=weight) |
| `o_m_axis_w_tlast` | Out | `1` | AXI4-Stream weight channel tlast (producer convention, ignored per E2) |
| `i_m_axis_w_tready` | In | `1` | AXI4-Stream weight/bias ready |
| `o_m_axis_act_tdata` | Out | `[AXIL_DW-1:0]` | AXI4-Stream activation beat data (N x INT8) |
| `o_m_axis_act_tvalid` | Out | `1` | AXI4-Stream activation valid |
| `o_m_axis_act_tlast` | Out | `1` | AXI4-Stream activation tile-last flag |
| `i_m_axis_act_tready` | In | `1` | AXI4-Stream activation ready (backpressure) |
| `i_s_axis_out_tdata` | In | `[AXIL_DW-1:0]` | AXI4-Stream requantized output beat (N x INT8) |
| `i_s_axis_out_tvalid` | In | `1` | AXI4-Stream egress output valid |
| `i_s_axis_out_tlast` | In | `1` | AXI4-Stream egress tile-last flag (counter-derived, R10) |
| `o_s_axis_out_tready` | Out | `1` | AXI4-Stream egress output ready |

### S6 — `soc_stream_dma` (`rtl/soc/soc_stream_dma.v`)
**Title:** Stage-3 LUT-Only Descriptor Stream DMA (soc_stream_dma) · **Owner/Stage:** Stage 3 SoC  
**Normative Rules:** 0 DSPs, simultaneous AW+W handshake, auto multi-tile tuser/tlast framing.

Autonomous 3-channel descriptor DMA engine at 0x4003_0000 using 0 DSPs and 100% registered DTCM Port B access. Simultaneously streams Weights/Biases (auto-generating tuser=1 for bias_pt beats per tile), Activations (auto-generating tlast per tile), and captures accelerator output beats back to DTCM at line rate while counting DMA_CYCLES (0x20). Delivers massive speedup over CPU PIO and drives both the 52K FPS Layer-1 32x32 Conv2D and Layer-2 4x16 FC Classifier.

**Parameters:**

| Parameter | Default |
|---|---|
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |
| `ADDR_W` | `13` |

**Input / Output Ports (39 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awaddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite write address channel |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wdata` | In | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit write data channel |
| `i_s_axil_wstrb` | In | `[3:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_araddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite read address channel |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rdata` | Out | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit read data channel |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |
| `o_mem_en` | Out | `1` | Stage-3 DMA DTCM Port B memory enable (100% CE-gated) |
| `o_mem_we` | Out | `1` | Stage-3 DMA DTCM Port B write enable (1=write output, 0=read W/Act) |
| `o_mem_word_addr` | Out | `[ADDR_W-1:0]` | Stage-3 DMA DTCM Port B 32-bit word address |
| `o_mem_wdata` | Out | `[31:0]` | Stage-3 DMA 32-bit output data written to DTCM Port B |
| `i_mem_rdata` | In | `[31:0]` | Stage-3 DMA 32-bit OREG read data returned from DTCM Port B |
| `o_m_axis_w_tdata` | Out | `[31:0]` | AXI4-Stream weight/bias beat data (N x INT8 or 32b bias) |
| `o_m_axis_w_tvalid` | Out | `1` | AXI4-Stream weight/bias valid |
| `o_m_axis_w_tuser` | Out | `1` | AXI4-Stream weight channel user bit (1=INT32 bias, 0=weight) |
| `o_m_axis_w_tlast` | Out | `1` | AXI4-Stream weight channel tlast (producer convention, ignored per E2) |
| `i_m_axis_w_tready` | In | `1` | AXI4-Stream weight/bias ready |
| `o_m_axis_act_tdata` | Out | `[31:0]` | AXI4-Stream activation beat data (N x INT8) |
| `o_m_axis_act_tvalid` | Out | `1` | AXI4-Stream activation valid |
| `o_m_axis_act_tlast` | Out | `1` | AXI4-Stream activation tile-last flag |
| `i_m_axis_act_tready` | In | `1` | AXI4-Stream activation ready (backpressure) |
| `i_s_axis_out_tdata` | In | `[31:0]` | AXI4-Stream requantized output beat (N x INT8) |
| `i_s_axis_out_tvalid` | In | `1` | AXI4-Stream egress output valid |
| `i_s_axis_out_tlast` | In | `1` | AXI4-Stream egress tile-last flag (counter-derived, R10) |
| `o_s_axis_out_tready` | Out | `1` | AXI4-Stream egress output ready |
| `o_dma_active` | Out | `1` | Stage-3 DMA active status (selects DMA on AXIS MUX & triggers Turbo DFS) |
| `o_dma_done` | Out | `1` | Hardware status / handshake indicator |

### S7 — `soc_gpio_axil` (`rtl/soc/soc_gpio_axil.v`)
**Title:** Board GPIO, Cycle Timer & Hardware PMU Telemetry (soc_gpio_axil) · **Owner/Stage:** Stage 2/3 PMU  
**Normative Rules:** 2-FF async button sync, 3-stage pipelined sparsity counter (217 MHz clean).

Memory-mapped board I/O & Hardware Power Management Unit at 0x4004_0000. Registers: 0x00 GPIO_LED, 0x04 GPIO_BTN (2-FF synchronized BTN0-3, SW0-3, Dock S2), 0x08 SYS_TIMER, 0x0C GPIO_SCRATCH, 0x10 PMU_CTRL (DFS mode Auto/Eco/Turbo + live status), 0x14 SPARSITY_CNT (3-stage pipelined observer counting real zero INT8 lanes on accelerator egress), and 0x18 TURBO_CYC_CNT. Generates registered o_turbo_req = (mode==2) || (mode==0 && (accel_busy || dma_active || SW0)) feeding hard DCS.

**Parameters:**

| Parameter | Default |
|---|---|
| `AXIL_AW` | `6` |
| `AXIL_DW` | `32` |

**Input / Output Ports (29 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_rst_n` | In | `1` | Synchronous active-low reset |
| `i_s_axil_awaddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite write address channel |
| `i_s_axil_awvalid` | In | `1` | AXI4-Lite write address valid |
| `o_s_axil_awready` | Out | `1` | AXI4-Lite write address ready |
| `i_s_axil_wdata` | In | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit write data channel |
| `i_s_axil_wstrb` | In | `[3:0]` | AXI4-Lite 4-bit byte-enable write strobes |
| `i_s_axil_wvalid` | In | `1` | AXI4-Lite write data valid |
| `o_s_axil_wready` | Out | `1` | AXI4-Lite write data ready |
| `o_s_axil_bresp` | Out | `[1:0]` | AXI4-Lite write response (00=OKAY, 10=SLVERR) |
| `o_s_axil_bvalid` | Out | `1` | AXI4-Lite write response valid |
| `i_s_axil_bready` | In | `1` | AXI4-Lite write response ready |
| `i_s_axil_araddr` | In | `[AXIL_AW-1:0]` | AXI4-Lite read address channel |
| `i_s_axil_arvalid` | In | `1` | AXI4-Lite read address valid |
| `o_s_axil_arready` | Out | `1` | AXI4-Lite read address ready |
| `o_s_axil_rdata` | Out | `[AXIL_DW-1:0]` | AXI4-Lite 32-bit read data channel |
| `o_s_axil_rresp` | Out | `[1:0]` | AXI4-Lite read response (00=OKAY, 10=SLVERR) |
| `o_s_axil_rvalid` | Out | `1` | AXI4-Lite read data valid |
| `i_s_axil_rready` | In | `1` | AXI4-Lite read data ready |
| `i_btn_raw` | In | `[8:0]` | Synchronized push-button / DIP switch input |
| `i_accel_busy` | In | `1` | Accelerator busy status (triggers PMU auto-Turbo DFS) |
| `i_dma_active` | In | `1` | Stage-3 DMA active status (selects DMA on AXIS MUX & triggers Turbo DFS) |
| `i_acc_out_hs` | In | `1` | Accelerator egress handshake strobe (m_axis_out_tvalid && tready) for PMU |
| `i_acc_out_tdata` | In | `[31:0]` | Accelerator egress 4 x INT8 data observed by PMU sparsity counter |
| `o_pmod_led` | Out | `[7:0]` | Board LED status output |
| `o_led_ready` | Out | `1` | Onboard Dock READY LED indicator |
| `o_led_done` | Out | `1` | Onboard Dock DONE LED indicator (asserted on full PASS) |
| `o_scratch` | Out | `[31:0]` | 32-bit GPIO_SCRATCH register output (firmware PASS signature 0xCAFE0001) |
| `o_turbo_req` | Out | `1` | PMU Turbo Boost DFS control/status signal |

### S8 — `soc_rst_sync` (`rtl/soc/soc_rst_sync.v`)
**Title:** 2-FF Reset Synchronizer & Balanced Reset Tree (soc_rst_sync) · **Owner/Stage:** Stage 2 SoC  
**Normative Rules:** Holds entire SoC in reset until PLLA VCO lock stabilizes.

Synchronizes external Dock S1 push-button reset combined with PLLA lock status into clean synchronous active-low release pulses (asynchronous assertion, 2-FF synchronous deassertion) for the SoC clock domain.

**Input / Output Ports (6 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_arst_n` | In | `1` | Asynchronous active-low reset input (button & PLLA lock) |
| `o_rst_cpu_n` | Out | `1` | Balanced fanout-isolated reset branch for CPU & decoder |
| `o_rst_accel_n` | Out | `1` | Balanced fanout-isolated reset branch for AI accelerator |
| `o_rst_bus_n` | Out | `1` | Balanced fanout-isolated synchronous reset branch for interconnect/BRAM |
| `o_rst_periph_n` | Out | `1` | Balanced fanout-isolated reset branch for SPI/PIO/DMA/GPIO peripherals |

### S9 — `soc_pll_gw5a` (`fpga/soc_pll_gw5a.v`)
**Title:** Dual-Output GW5A PLLA & Glitch-Free Hardware DFS (soc_pll_gw5a) · **Owner/Stage:** Silicon Clocking  
**Normative Rules:** Glitchless hardware DFS (SELFORCE=0), 99.0% of 218.8 MHz GW5A MPW ceiling.

On-chip GW5A PLLA (50 MHz * 26 = 1300 MHz VCO) generating two phase-locked clocks: CLKOUT0 = 216.667 MHz Turbo (ODIV0=6) and CLKOUT1 = 50.000 MHz Eco Standby (ODIV1=26). Both clocks feed a hard silicon GW5A DCS primitive (1/8, DCS_MODE="RISING", SELFORCE=0) performing glitch-free on-the-fly clock switching controlled by i_turbo_req (Auto AI/DMA burst or live SW0 override). Includes clean SIMULATION bypass for fast ModelSim regressions.

**Parameters:**

| Parameter | Default |
|---|---|
| `IDIV_SEL` | `1` |
| `MDIV_SEL` | `26` |
| `ODIV0_SEL` | `6` |
| `ODIV1_SEL` | `26` |

**Input / Output Ports (4 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk_50m` | In | `1` | External 50.000 MHz Tang Primer 25K crystal oscillator input |
| `i_turbo_req` | In | `1` | Hardware Turbo Boost request from PMU (accel_busy | dma_active | SW0) |
| `o_clk_soc` | Out | `1` | Glitch-free DFS SoC clock output from hard GW5A DCS (50.0M <-> 216.67M) |
| `o_pll_lock` | Out | `1` | GW5A PLLA lock status indicator (holds reset tree until VCO locks) |

### S10 — `soc_top` (`rtl/soc/soc_top.v`)
**Title:** Complete Open-Source Stage 2 + Stage 3 SoC Top (soc_top) · **Owner/Stage:** Stage 2/3 Top  
**Normative Rules:** R15 (trap), R16 (level irq[0]/irq[1]), 100% open-source, 0 encrypted cores.

Integrates the complete open-source RV32I SoC: selectable CPU (USE_TURBO_CPU=1 -> rv32i_turbo_core; 0 -> picorv32_axi), soc_axil_decoder, 32 KB soc_bram_axil, systolic_accelerator_top (with USE_DCE_CG=1), Stage-2 soc_stream_pio, Stage-3 soc_stream_dma (with priority AXI4-Stream MUX), Dual axi_lite_spi_master (SPI0/SPI1), soc_gpio_axil + PMU, soc_axil_default_slave, and a 2-level fanout-bounded reset tree. Exports o_turbo_req to soc_pll_gw5a.

**Parameters:**

| Parameter | Default |
|---|---|
| `INIT_FILE_B0` | `""` |
| `INIT_FILE_B1` | `""` |
| `INIT_FILE_B2` | `""` |
| `INIT_FILE_B3` | `""` |
| `USE_TURBO_CPU` | `1` |

**Input / Output Ports (21 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_arst_n` | In | `1` | Asynchronous active-low reset input (button & PLLA lock) |
| `o_spi0_sclk` | Out | `1` | SPI Master #0 (LCD) external pin signal |
| `o_spi0_mosi` | Out | `1` | SPI Master #0 (LCD) external pin signal |
| `i_spi0_miso` | In | `1` | SPI Master #0 (LCD) external pin signal |
| `o_spi0_cs_n` | Out | `1` | SPI Master #0 (LCD) external pin signal |
| `o_spi0_aux_dc` | Out | `1` | SPI Master #0 (LCD) external pin signal |
| `o_spi0_aux_rst_n` | Out | `1` | SPI Master #0 (LCD) external pin signal |
| `o_spi1_sclk` | Out | `1` | SPI Master #1 (Aux/Loopback) external pin signal |
| `o_spi1_mosi` | Out | `1` | SPI Master #1 (Aux/Loopback) external pin signal |
| `i_spi1_miso` | In | `1` | SPI Master #1 (Aux/Loopback) external pin signal |
| `o_spi1_cs_n` | Out | `1` | SPI Master #1 (Aux/Loopback) external pin signal |
| `o_spi1_aux_dc` | Out | `1` | SPI Master #1 (Aux/Loopback) external pin signal |
| `o_spi1_aux_rst_n` | Out | `1` | SPI Master #1 (Aux/Loopback) external pin signal |
| `i_btn_raw` | In | `[8:0]` | Synchronized push-button / DIP switch input |
| `o_pmod_led` | Out | `[7:0]` | Board LED status output |
| `o_led_ready` | Out | `1` | Onboard Dock READY LED indicator |
| `o_led_done` | Out | `1` | Onboard Dock DONE LED indicator (asserted on full PASS) |
| `o_cpu_trap` | Out | `1` | Top-level CPU trap status flag (0 across all valid runs) |
| `o_gpio_scratch` | Out | `[31:0]` | Top-level exported GPIO_SCRATCH register for testbench sign-off |
| `o_turbo_req` | Out | `1` | PMU Turbo Boost DFS control/status signal |

### S11 — `tang_primer_25k_soc_top` (`fpga/tang_primer_25k_soc_top.v`)
**Title:** Tang Primer 25K Physical Board Wrapper (tang_primer_25k_soc_top) · **Owner/Stage:** Board Top  
**Normative Rules:** 26/26 LVCMOS33 pins locked, 217.253 MHz w_clk_soc / 220.185 MHz w_clk_dp (0/0/0).

Physical FPGA top-level targeting Sipeed Tang Primer 25K (GW5A-LV25MG121NES). Connects the 50 MHz oscillator, Dock S1/S2 buttons, Dock READY/DONE LEDs, Top PMOD ST7735S IPS LCD (SPI0), Middle PMOD-LEDx8 (active-low), and Bottom PMOD-BTN 4+4 (active-low push-buttons and DIP switches SW0-SW3) with internal SPI1 loopback self-test. All 26 physical pins locked in tang_primer_25k_soc.cst.

**Parameters:**

| Parameter | Default |
|---|---|
| `INIT_FILE_B0` | `"../firmware/fw_b0.hex"` |
| `INIT_FILE_B1` | `"../firmware/fw_b1.hex"` |
| `INIT_FILE_B2` | `"../firmware/fw_b2.hex"` |
| `INIT_FILE_B3` | `"../firmware/fw_b3.hex"` |
| `PLL_IDIV_SEL` | `1` |
| `PLL_MDIV_SEL` | `26` |
| `PLL_ODIV0_SEL` | `6` |

**Input / Output Ports (13 ports):**

| Port Name | Dir | Width | Description |
|---|---|---|---|
| `i_clk` | In | `1` | Primary synchronous system clock (50 MHz Eco <-> 216.67 MHz Turbo in SoC) |
| `i_btn_rst` | In | `1` | Tang Primer 25K Dock S1 push-button (full system reset) |
| `i_btn_rerun` | In | `1` | Tang Primer 25K Dock S2 push-button (live benchmark re-run) |
| `o_led_ready` | Out | `1` | Onboard Dock READY LED indicator |
| `o_led_done` | Out | `1` | Onboard Dock DONE LED indicator (asserted on full PASS) |
| `i_pmod_btn_n` | In | `[3:0]` | Bottom PMOD push-buttons BTN0-BTN3 (active-low: LCD Pages 1-4) |
| `i_pmod_alt_n` | In | `[3:0]` | Bottom PMOD DIP switches SW0-SW3 (SW0:Turbo, SW1:Act, SW2-3:Digit) |
| `o_pmod_led_n` | Out | `[7:0]` | Middle PMOD-LEDx8 active-low status bar (LED[6] = Live Turbo 216.7M) |
| `o_lcd_cs_n` | Out | `1` | Top PMOD ST7735S IPS LCD chip select (active-low) |
| `o_lcd_mosi` | Out | `1` | Top PMOD ST7735S IPS LCD SPI MOSI data line |
| `o_lcd_dc` | Out | `1` | Top PMOD ST7735S IPS LCD Data/Command select |
| `o_lcd_sclk` | Out | `1` | Top PMOD ST7735S IPS LCD SPI SCLK (12.0-12.5 MHz DFS-aware) |
| `o_lcd_rst_n` | Out | `1` | Top PMOD ST7735S IPS LCD active-low hardware reset |

---
## 7. Consolidated Normative Rules (`E1–E3`, `R1–R19`) & Silicon Sign-Off

- **Errata Applied in Place:** `E1` (10-bit `act_skew` lane packing in `M12`), `E2` (weight `tlast` ignored by FSM), `E3` (explicit `0x00–0x14` `soc_stream_pio` register map).
- **Normative Rules (`R1–R19`):** All 19 rules enforced across RTL and verified in ModelSim (`35/35` lint clean, `15/15` PASS).
- **Silicon Sign-Off (`GW5A-LV25MG121NES`, Gowin EDA `V1.9.12.04`):** **`w_clk_soc = 217.253 MHz` (L5)** · **`w_clk_dp = 220.185 MHz` (L6)** · **`0/0/0` violations** · **`4,098` Logic (`17.8%`)** · **`3,918` FF (`16.8%`)** · **`26/56` BSRAM** · **`16/28` DSP** · **`1/6` PLLA · `1/8` DCS · `1/40` DCE** · **Peak `281.75 mW` (`24.61 GOPS/W`)** · **Mixed `81.58 mW` (`27.76 °C`)** · **Eco `80.45 mW` (`~72 mW` physical @ `50 MHz`)**.
