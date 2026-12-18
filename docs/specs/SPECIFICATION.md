# 2D Systolic Array AI Accelerator & Open-Source RISC-V Turbo SoC
## Consolidated Technical Specification & Reference Manual (Rev 2.0 — Final Sign-Off)

| Field | Value |
|---|---|
| **Project** | IEEE CASS Student Design Competition — Track 8 (AI-Driven Hardware) |
| **Team** | **Spec2Signoff** (10-Member Edition) |
| **Target Silicon** | Sipeed **Tang Primer 25K** (`GW5A-LV25MG121NES` / `GW5A-25A`, `0.90 V` Core) |
| **Toolchain** | Gowin EDA `V1.9.12.04` · ModelSim / QuestaSim · Verilator · Zig RV32I CC |
| **Document Scope** | Single-Source-of-Truth Specification merging Frozen Stage 1 (`M1–M16` + Errata `E1–E3` + Rules `R1–R19`), Stage 1.5 Hardware Prototype, Stage 2 Open-Source RISC-V Turbo SoC, Stage 3 LUT-Only DMA, and Hardware PMU (`DCS` + `DCE` + ReLU Sparsity) |
| **Status** | **Frozen & Silicon Verified (`217.253 MHz` `w_clk_soc` / `220.185 MHz` `w_clk_dp`, `0/0/0` Violations)** |

---

## Table of Contents

1. [System Overview & Deliverables](#1-system-overview--deliverables)
2. [AI Accelerator IP Specification (`M1–M12`)](#2-ai-accelerator-ip-specification-m1m12)
3. [Standalone AXI4-Lite SPI Master IP (`M13–M16`)](#3-standalone-axi4-lite-spi-master-ip-m13m16)
4. [Open-Source RISC-V Turbo SoC & Stage 3 DMA (`rtl/soc/`)](#4-open-source-risc-v-turbo-soc--stage-3-dma-rtlsoc)
5. [Hardware Power Management (`DCS`, `DCE`, Sparsity & PMU)](#5-hardware-power-management-dcs-dce-sparsity--pmu)
6. [Tang Primer 25K Board Interface & 2-Layer CNN Firmware](#6-tang-primer-25k-board-interface--2-layer-cnn-firmware)
7. [Consolidated Normative Rules (`R1–R19`)](#7-consolidated-normative-rules-r1r19)
8. [Verification & Silicon Sign-Off Summary](#8-verification--silicon-sign-off-summary)

---

## 1. System Overview & Deliverables

This document is the unified architectural and microarchitectural specification for the **Spec2Signoff** INT8 AI Accelerator SoC. All prior Stage 1 Errata (`E1–E3`) and code-free Normative Rules (`R1–R19`) are fully integrated in place.

| Stage | Deliverable | Status |
|---|---|---|
| **Stage 1** | Parameterized `N×N` Weight-Stationary INT8 Systolic AI Accelerator (`M1–M12`, `N=4` & `N=8` verified) + Standalone AXI4-Lite SPI Master IP (`M13–M16`) + Bit-Exact Python Golden Model (`model/golden_model.py`) | ✅ Complete (`35/35` lint, `15/15` sim) |
| **Stage 1.5** | Standalone Tang Primer 25K hardware sequencer executing Golden `4×8×4` GEMM + `32×32` 4-Ch `3×3` Conv2D on silicon (`62.565 MHz`, `0/0` @ `50 MHz`) with 4-page ST7735S LCD UI | ✅ Hardware Verified |
| **Stage 2** | 100% Open-Source RV32I SoC (`rv32i_turbo_core` @ `241.9 MHz` standalone, binary- & IRQ-compatible with `picorv32_axi`), 32 KB TDP BSRAM, 1-to-8 Full-Slice AXI4-Lite Decoder, R15 Trap Slave, E3/R13/R14 Stream PIO, Dual SPI, Level IRQs (`R16`), GPIO + PMU | ✅ Silicon Verified (`217.253 MHz`) |
| **Stage 3** | LUT-Only Descriptor Stream DMA (`0x4003_0000`, `0` DSPs) streaming Weights/Biases, Activations, and Output Drain autonomously via DTCM Port B + End-to-End 2-Layer CNN (`Conv2D → SPP Pool → FC Classifier`) C Firmware | ✅ Silicon Verified (`217.253 MHz`) |

---

## 2. AI Accelerator IP Specification (`M1–M12`)

![Accelerator Top-Level Architecture](../img/01_system_overview.svg)

### 2.1 Top-Level Parameters (`systolic_accelerator_top`)

| Parameter | Default | Description |
|---|---:|---|
| `N` | `4` | Systolic array dimension (`N×N` MACs; `N=4` on silicon, `N=8` verified in simulation) |
| `DATA_W` | `8` | Signed INT8 activation & weight width (`[-128, +127]`) |
| `ACC_W` | `32` | Signed INT32 accumulator & bias width |
| `MAX_TILE_ROWS` | `16` | Maximum rows per tile (`Mtile ∈ [N, 16]`) |
| `AXIL_AW / AXIL_DW` | `6 / 32` | AXI4-Lite control/status address and data widths (`0x00–0x1C`) |
| `USE_DCE_CG` | `0` (`1` in SoC) | Enables hard GW5A `DCE` dynamic clock-tree gate (`w_clk_dp`) for compute core |

### 2.2 Systolic Array Microarchitecture & GW5A Hard DSP Mapping (`M1–M4`)

![2D Systolic Grid & DSP Mapping](../img/02_systolic_grid.svg)

- **Dataflow:** Weight-stationary (`w_active` + 1-deep `w_shadow` for zero-bubble K-tile preloading). Activations propagate West → East; partial sums propagate North → South.
- **Packed Skew Lanes (`E1`/`R8`):** `act_skew` delays row `r` by `r` active cycles on a `(DATA_W+2)`-bit lane `{load_w, swap_w, act[7:0]}`. `w_skew` delays column `c` by `c` cycles. `deskew_unit` delays column `c` by `N-1-c` cycles.
- **Exact Latency Invariant (`R9`):** `skew + grid + deskew = 2N - 1` (`7` cycles for `N=4`), matched structurally by `control_fsm.META_DEPTH = 2N - 1`.
- **Lossless Partial Sum & Dual-MAC DSP Packing (`N=4`):** Internal systolic partial sums require `(2·DATA_W) + log2(N) = 18` signed bits (exact, zero overflow). Every pair of vertical PEs maps onto one hard **`GW5A MULTADDALU12X12`** DSP (`8` DSPs total for all `16` PEs, `0` fabric multipliers) using hard silicon **`CASO→CASI`** vertical cascade and all internal registers enabled (`IREG + PREG + OREG` → `>333 MHz` ceiling).

### 2.3 K-Tiling Accumulator (`M5`) & Fused 2-Stage PPU (`M6`)

![K-Tiling Schedule](../img/04_k_tiling_schedule.svg)

- **Loop Order (`R18`):** `tile_j` (outer, `0..TP-1`) → `tile_i` (inner, `0..TM-1`) → `k_cnt` (innermost, `0..TK-1`).
- **Lead Invariant:** `s_axis_w` leads `s_axis_act` by exactly 1 K-tile. When `bias_en = 1`, `N` INT32 bias beats (`tuser = 1`) precede K-tile 0 weights per output tile.
- **Accumulator Bank (`M5`):** `8× SDPB` BSRAMs with internal `OREG` driven by 3-cycle metadata lookahead (`r_meta_pipe[META_DEPTH-4]`). `first_k` initializes with `bias_en ? bias[c] + psum[c] : psum[c]`; subsequent K-tiles accumulate in INT32; `last_k` forwards to `ppu_vector`.
- **Fused PPU Math (`M6` — Bit-Exact TFLite / gemmlowp):**
  1. **Activation (`PPU_Stage1`):**
     - `act_mode == 0`: Bypass (`x`)
     - `act_mode == 1`: ReLU (`x < 0 ? 0 : x`)
     - `act_mode == 2`: LeakyReLU (`x < 0 ? (x >>> 3) : x`)
  2. **Requantization (`PPU_Stage1` → `PPU_Stage2`):**
     - Hard `MULT27X36` (`AREG+BREG+PREG+OREG`) computes `prod = act * quant_m0` (unsigned 16-bit `M0`).
     - Single-shifter Round-Half-Up: `scaled = (quant_shift == 0) ? prod : ((prod >>> s) + prod[s-1])`.
     - Offset & Clamp: `out_i8 = clamp_i8(scaled + signed'(out_zp)) ∈ [-128, +127]`.

### 2.4 Control FSM (`M9`) & Egress Skid FIFO (`M8`)

![Control FSM](../img/03_control_fsm.svg)

- **Unified Lossless Stall (`R1`):** `datapath_en = pipe_en && advance`. All compute registers (`M1–M6`) and metadata pipe hold cleanly when `datapath_en == 0`.
- **Egress Skid (`M8`):** Depth-4 skid FIFO (`EFF_EGRESS_D = 4` in deep-pipe mode) with registered `pipe_en <= (next_occ <= 1)`; FIFO pop is never gated by `pipe_en`.
- **Soft Reset (`R17.1`):** Pulsing `CTRL[1]` (`soft_rst`) from any state returns `control_fsm` to `ST_IDLE` in 1 cycle and clears FIFOs, metadata pipe, bias collector, and cycle counters while **retaining** all configuration registers (`TILE_CFG`, `PPU_CFG`, `QUANT_CFG`, `TILE_CNT`).

### 2.5 Accelerator AXI4-Lite Register Map (`Base = 0x4000_0000`)

| Offset | Name | Access | Reset | Bit Fields & Semantics |
|---|---|---|---|---|
| `0x00` | `CTRL` | W | `0x0` | `[0]` `start` · `[1]` `soft_rst` · `[2]` `done_clear` *(write-1-to-pulse; `SLVERR` on read)* |
| `0x04` | `STATUS` | R | `0x0` | `[0]` `busy` · `[1]` `done` *(sticky level → `o_done_irq`)* · `[2]` `stall_flag` · `[3]` `tile_done` *(clear on read)* |
| `0x08` | `TILE_CFG` | R/W | `0x0401` | `[7:0]` `cfg_tk` (`1–255`) · `[15:8]` `cfg_m_rows` (`N–16`); locked while `busy` (`SLVERR`) |
| `0x0C` | `PPU_CFG` | R/W | `0x0` | `[1:0]` `act_mode` (`0`:Bypass, `1`:ReLU, `2`:Leaky) · `[2]` `bias_en` · `[15:8]` `out_zp` (INT8) |
| `0x10` | `QUANT_CFG` | R/W | `0x1` | `[15:0]` `quant_m0` (`0–65535`) · `[20:16]` `quant_shift` (`0–31`) |
| `0x14` | `CYCLE_CNT` | R | `0x0` | `[31:0]` Total cycles from `start` to final `m_axis_out_tlast` handshake |
| `0x18` | `ACTIVE_CYC_CNT` | R | `0x0` | `[31:0]` Active compute cycles (`datapath_en && ST_COMPUTE`) |
| `0x1C` | `TILE_CNT` | R/W | `0x0101` | `[7:0]` `cfg_tp` (`1–255`) · `[15:8]` `cfg_tm` (`1–255`) |

---

## 3. Standalone AXI4-Lite SPI Master IP (`M13–M16`)

![SPI Master IP Architecture](../img/06_spi_master.svg)

- **Capabilities:** Full-duplex SPI Modes 0–3 (`CPOL`/`CPHA`), MSB-first, independent depth-8 FWFT TX/RX FIFOs (`M14`), internal auto-feed state machine (`M16`), zero-glitch `SCLK` edge logic (`R11`), configurable `sample_delay` (`0–3` cycles), manual `cs_n` + `aux_dc` + `aux_rst_n` pins for ST7735S LCD / SD Card control.
- **SCLK Equation:** $f_{\text{SCLK}} = \dfrac{f_{\text{clk}}}{2 \cdot (\text{clk\_div} + 1)}$ (`clk_div ≥ 1`; writing `0` returns `SLVERR`).
- **DFS-Aware LCD Divider:** `clk_div = 1` at `50.000 MHz` Eco (`12.50 MHz` SCLK) and `clk_div = 8` at `216.667 MHz` Turbo (`12.04 MHz` SCLK).

### SPI Master Register Map (`SPI0 = 0x4001_0000`, `SPI1 = 0x4005_0000`)

| Offset | Name | Access | Reset | Fields |
|---|---|---|---|---|
| `0x00` | `SPI_CTRL` | R/W | `0x01` | `[0]` `cs_n` · `[1]` `aux_dc` · `[2]` `aux_rst_n` · `[3]` `cpol` · `[4]` `cpha` · `[6:5]` `sample_delay` · `[7]` `spi_irq_en` |
| `0x04` | `SPI_STATUS` | R | `0x02` | `[0]` `rx_valid` · `[1]` `tx_empty` · `[2]` `rx_overrun` *(clear on read)* · `[3]` `tx_full` · `[4]` `busy` |
| `0x08` | `SPI_CLK_DIV` | R/W | `124` | `[15:0]` Clock divider (`1–65535`; `0` → `SLVERR`) |
| `0x0C` | `SPI_TX_DATA` | W | `—` | `[7:0]` Push byte to TX FIFO (`SLVERR` if full or on read) |
| `0x10` | `SPI_RX_DATA` | R | `—` | `[7:0]` Pop byte from RX FIFO (`SLVERR` if empty or on write) |

---

## 4. Open-Source RISC-V Turbo SoC & Stage 3 DMA (`rtl/soc/`)

![Stage 2 + Stage 3 RISC-V Turbo SoC](../img/05_soc_stage2.svg)

### 4.1 Open-Source RV32I Processor (`rv32i_turbo_core`)
- **Zero Encrypted Vendor Cores:** Custom 100% open-source RV32I processor achieving **`241.875 MHz` standalone** (`0` DSPs, `2× SDPB` `OREG` Register File, 16-bit split-carry ALU, 4b/1b iterative shifter, explicit 1-hot FSM, 100% registered AXI4-Lite master).
- **Binary & IRQ Compatibility:** 100% drop-in compatible with `picorv32_axi` (`USE_TURBO_CPU = 0` selects `picorv32_axi`): `PROGADDR_RESET = 0x8000_0000`, `PROGADDR_IRQ = 0x8000_0020`, `LATCHED_IRQ = 0` (strict level-sensitive per `R16`: `irq[0] = done_irq`, `irq[1] = spi0_irq`), `ENABLE_MUL = 0`, `ENABLE_DIV = 0`.

### 4.2 SoC Memory Map (`soc_axil_decoder`, Full Forward + Reverse Register Slices)

| Region | Base Address | Size | Module | Function |
|---|---|---|---|---|
| **Trap / Unmapped** | `0x0000_0000` | Default | `soc_axil_default_slave` | Rule `R15`: decoupled AW/W, always returns `SLVERR` / `0xDEAD_BEEF`, never hangs CPU |
| **AI Accelerator** | `0x4000_0000` | 64 B | `systolic_accelerator_top` | Frozen Stage-1 `M12` (`N=4`, `6.933 GOPS` @ `216.67 MHz`, `DCE` clock-gated) |
| **SPI Master #0** | `0x4001_0000` | 64 B | `axi_lite_spi_master` | Drives ST7735S `0.96"` IPS LCD (`12.0–12.5 MHz`) + `irq[1]` |
| **Stream PIO (Stage 2)** | `0x4002_0000` | 64 B | `soc_stream_pio` | Errata `E3`, Rules `R13`/`R14` atomic MMIO ↔ AXI4-Stream bridge |
| **Stream DMA (Stage 3)** | `0x4003_0000` | 64 B | `soc_stream_dma` | LUT-only (`0` DSP) autonomous 3-channel descriptor DMA on DTCM Port B |
| **GPIO + Timer + PMU** | `0x4004_0000` | 64 B | `soc_gpio_axil` | LEDs (`0x00`), Buttons/Switches (`0x04`), Sys Timer (`0x08`), Scratch (`0x0C`), `PMU_CTRL` (`0x10`), `SPARSITY_CNT` (`0x14`), `TURBO_CYC_CNT` (`0x18`) |
| **SPI Master #1** | `0x4005_0000` | 64 B | `axi_lite_spi_master` | Auxiliary SPI Master / Loopback self-test |
| **Unified ITCM / DTCM** | `0x8000_0000` | 32 KB | `soc_bram_axil` | `16× DPB` `OREG` True Dual-Port BSRAM (Port A = CPU byte-write, Port B = Stage 3 DMA); OOB ≥ 32 KB → `SLVERR` |

### 4.3 Stage 3 Stream DMA Register Map (`Base = 0x4003_0000`)

| Offset | Name | Access | Fields |
|---|---|---|---|
| `0x00` | `DMA_CTRL` | W | `[0]` `start` (1-cycle pulse) · `[1]` `abort` |
| `0x04` | `DMA_STATUS` | R | `[0]` `busy` · `[1]` `done` (sticky) · `[2]` `w_done` · `[3]` `a_done` · `[4]` `o_done` |
| `0x08` | `DMA_W_BASE` | R/W | DTCM byte address of weight/bias buffer |
| `0x0C` | `DMA_W_CFG` | R/W | `[15:0]` total beats · `[23:16]` bias beats/tile (`tuser=1`) · `[31:24]` weight beats/tile |
| `0x10` | `DMA_A_BASE` | R/W | DTCM byte address of activation buffer |
| `0x14` | `DMA_A_CFG` | R/W | `[15:0]` total beats · `[31:16]` beats/tile (auto-generates `tlast`) |
| `0x18` | `DMA_O_BASE` | R/W | DTCM byte address of output buffer |
| `0x1C` | `DMA_O_LEN` | R/W | `[15:0]` total output beats to capture |
| `0x20` | `DMA_CYCLES` | R | `[31:0]` DMA transfer cycle count |

---

## 5. Hardware Power Management (`DCS`, `DCE`, Sparsity & PMU)

Four coordinated silicon power layers eliminate every idle switching path across the entire chip (`0` stray `VCC` enables on all `26` BSRAMs & `12` DSPs):

| Layer | Hardware Mechanism | Silicon Primitive / Logic | Verified Impact (`tb_soc_full`) |
|---|---|---|---|
| **Layer 1: Glitchless Turbo DFS** | Dual-output `PLLA` (`f_VCO = 1300 MHz`) switches seamlessly between `50.000 MHz` Eco (`ODIV1=26`) and `216.667 MHz` Turbo (`ODIV0=6`) on AI/DMA activity or `SW0` | Hard `GW5A DCS` (`1/8`, `SELFORCE=0`, `DCS_MODE="RISING"`) | **`98.76%` Eco @ `50 MHz`** · `1.24%` Turbo @ `216.67 MHz` |
| **Layer 2: Clock-Tree Gating** | Freezes entire systolic compute clock tree (`w_clk_dp` across `u_w_skew`, `u_grid`, `u_deskew`, `u_accum`, `u_ppu`, `gen_dp_en_pipe`) when idle | Hard `GW5A DCE` (`1/40`, `u_dp_dce`) | **`98.76%` at `0 MHz`** (`w_clk_dp = 220.185 MHz`) |
| **Layer 3: Dual DSP Sparsity Gating** | Disables `4× MULT27X36` `CE0 = 0` on idle Stage 1 cycles **and** 3-beat ReLU zero runs (`0` LUT overhead on `DOUT`, 100% bit-exact) | `PPU_Stage1.v` + `ppu_vector.v` | PPU `CE0`: `99.89%` → **`0.033%` (`−99.97%`)** |
| **Layer 4: 100% BSRAM/RF `CE`/`OCE`** | Gated `OCEB(r_b_rd_d1)` on `16× DPB` BRAM + state-gated `CEB`/`OCE` on `2× SDPB` CPU Register File | `soc_bram_axil.v` + `rv32i_turbo_core.v` | BRAM `OCEB` **`−99.94%`** · RF `CEB` **`−88.27%`** |

### Hardware PMU Register Extensions (`soc_gpio_axil`, `Base = 0x4004_0000`)

| Offset | Name | Access | Fields |
|---|---|---|---|
| `0x10` | `PMU_CTRL` | R/W | `[1:0]` DFS Mode (`00` Auto, `01` Force Eco `50M`, `10` Force Turbo `216.7M`) · `[2]` `clr_cnt` (W1P) · `[16]` `stat_turbo_active` (RO) · `[17]` `stat_sw0_turbo` (RO) |
| `0x14` | `SPARSITY_CNT` | R | `[31:16]` Zero output INT8 lanes (`14b`) · `[15:0]` Total output INT8 lanes (`14b`) |
| `0x18` | `TURBO_CYC_CNT` | R | `[19:0]` Clock cycles spent in `216.667 MHz` Turbo mode |

---

## 6. Tang Primer 25K Board Interface & 2-Layer CNN Firmware

### 6.1 Physical Hardware Plug-In (`fpga/tang_primer_25k_soc.cst` — `26/26` Pins Locked)

| Slot / Button | Module | Live Functionality |
|---|---|---|
| **Top PMOD** *(next to USB-A)* | **0.96" ST7735S IPS LCD (`160×80`)** | 4-Page interactive telemetry, PIO-vs-DMA Race, 2-Layer CNN Inference & 4-Ch Feature Maps (`SPI0`, `12.0–12.5 MHz`) |
| **Middle PMOD** *(between caps)* | **PMOD-LEDx8** *(active-low)* | `[0]` PASS · `[1]` FAIL · `[2]` CONV_DONE · `[3]` LCD_RDY · `[5:4]` Active Page · **`[6]` Live `216.7 MHz` Turbo DFS Indicator** · `[7]` Heartbeat |
| **Bottom PMOD** *(next to USB-C)* | **PMOD-BTN 4+4** *(active-low)* | **`BTN0–BTN3`**: Switch LCD Pages 1–4 · **`SW0`**: Live Force `216.7 MHz` Turbo ↔ Auto DFS · **`SW1`**: Live `ReLU` ↔ `LeakyReLU` Sparsity Toggle · **`{SW3, SW2}`**: Select Input Digit (`'8'`, `'0'`, `'1'`, `'7'`) |
| **Dock `S1` (`H11`) / `S2` (`H10`)** | Onboard Push-Buttons | `S1` Full System Reset · `S2` Re-run complete Stage 2 + Stage 3 + 2-Layer CNN benchmark suite live |

### 6.2 End-to-End 2-Layer Neural Network Executed on Silicon (`firmware/main.c`)
1. **Input Generation (`{SW3, SW2}`):** Procedurally synthesizes `32×32` INT8 digits `'8'`, `'0'`, `'1'`, or `'7'` (`0 KB` extra ROM).
2. **Layer 1 (`32×32` 4-Channel `3×3` Conv2D via Stage 3 DMA):** Computes `ORIG`, `Sobel-X`, `Sobel-Y`, and `Laplacian Edge` in parallel (`36,864 MACs` in `4,048` cycles = **`0.019 ms` @ `216.67 MHz` → `52,000 FPS`**, `76%` array util). `SW1` switches `PPU_CFG` between `ReLU` (`~83%` sparsity) and `LeakyReLU` (`~72%` sparsity) live!
3. **Spatial Pyramid Pooling (4 Regions × 4 Channels → 16 INT8 Features):** Aggregates Top, Center, Flanks, and Bottom responses across all 4 Conv2D channels.
4. **Layer 2 (`4×16` Fully-Connected INT8 Classifier via Stage 3 DMA):** Executes `TK = 4, Mtile = 4, N = 4` with Bias + Bypass signed logits (`shift = 5`) on the **same Systolic Accelerator** (`+45` INT8 margin across all 4 classes under both `ReLU` and `LeakyReLU`), displaying live **`2L-AI IN:X -> PRED:X OK`** on LCD!

---

## 7. Consolidated Normative Rules (`R1–R19`)

| Rule | Normative Requirement (Enforced & Verified in RTL + Testbenches) |
|---|---|
| `R1` | Unified stall `datapath_en = pipe_en && advance`; all datapath registers (`M1–M6`) + metadata pipe freeze on `0`. |
| `R2–R3` | `act_pop` / `w_pop` strobes gated by `datapath_en`, except `ST_LOAD_BIAS` weight pop (prevents deadlock). |
| `R4–R5` | `load_w_ctrl` & `swap_w_ctrl` are 1-cycle `N`-bit all-ones pulses aligned to `preload_cnt == 0` / `row_cnt == 0`. |
| `R6` | `pipe_en` is strictly internal between `axi_stream_master_if` (`M8`) and `control_fsm` (`M9`). |
| `R7–R8` | `act_skew` packs `{load_w, swap_w, act[7:0]}` per row (`E1`); `w` channel carries `tuser` for bias (`E2`, no `tlast`). |
| `R9–R10` | Metadata pipe depth equals `2N-1` (`deskew_unit.LATENCY`); egress `tlast` is strictly counter-derived. |
| `R11–R12` | Glitch-free SPI SCLK edge generation across Modes 0–3; `clk_div == 0` triggers `SLVERR`. |
| `R13–R14` | Stage 2 `soc_stream_pio` (`E3`) enforces atomic 1-beat-per-MMIO-access AXI4-Stream framing (`WDATA_BIAS`, `ADATA_LAST`). |
| `R15` | `soc_axil_default_slave` captures AW/W independently and always responds `SLVERR` / `0xDEAD_BEEF` without hanging. |
| `R16` | Strictly level-sensitive interrupts (`LATCHED_IRQ = 0`); ISR clears hardware source before `retirq`. |
| `R17–R19` | `soft_rst` clears FSM/FIFOs/counters while preserving config (`R17.1`); loop order `j→i→k` (`R18`); `row_cnt`/`k_cnt` increment only in `ST_COMPUTE` (`R19`). |

---

## 8. Verification & Silicon Sign-Off Summary

| Sign-Off Metric | Verified Result | Tool / Corner |
|---|---|---|
| **RTL Lint (`Gate 0`)** | **`35 / 35` files, `0` errors, `0` warnings** | ModelSim `vlog -lint` |
| **Functional Regression (`Gates 1–4`)** | **`15 / 15` PASS (`0` errors)** — `U1–U8`, `S1–S4`, `T1–T7 (N=4 & N=8)`, Stage 1.5, Stage 2+3 SoC (`554,662` cyc incl. 2-Layer FC + Leaky Sparsity) | ModelSim + TFLite Golden Model |
| **Full-SoC Timing (`Gate 6`)** | **`w_clk_soc = 217.253 MHz` (L5)** · **`w_clk_dp = 220.185 MHz` (L6)** · **`0` Setup / `0` Hold / `0` MPW** (`TNS = 0.000 ns`) | Gowin EDA `V1.9.12.04` (`Slow 0.873V 0C ES` / `Fast 0.927V 85C ES`) |
| **Stage 1.5 Demo Timing** | **`62.565 MHz`** vs `50.000 MHz` (`0` Setup / `0` Hold) | Gowin EDA `V1.9.12.04` |
| **Silicon Utilization (`GW5A-25A`)** | **`4,098` Logic (`17.8%`)** · **`3,918` FF (`16.8%`, `0` Latch)** · **`3,667` CLS (`31.8%`)** · `26/56` BSRAM · `16/28` DSP · `1/6` PLLA · `1/8` DCS · `1/40` DCE · `26/26` Pins | Post-PnR Report |
| **Official Gowin GPA Power (`0.90 V`)** | **Peak `6.933 GOPS`: `281.75 mW` (`24.61 GOPS/W` / `30.37` dyn)** · **Mixed SoC: `81.58 mW` (`27.76 °C`)** · **Eco `50M`+`DCE=0Hz`: `80.45 mW` (`~72 mW` physical @ `50M`)** | Gowin GPA `V1.9.12.04` (4 Corners) |
