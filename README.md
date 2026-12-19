# Spec2Signoff — 2D Systolic Array AI Accelerator & SPI Master IP

![Verilog](https://img.shields.io/badge/RTL-Verilog--2001-blue)
![CPU](https://img.shields.io/badge/CPU-RV32I%20Turbo%20241.9MHz%20(Open--Source)-purple)
![FPGA](https://img.shields.io/badge/FPGA-Tang%20Primer%2025K%20(GW5A--LV25)-orange)
![Sim](https://img.shields.io/badge/ModelSim-15%2F15%20PASS%20(Stage%201%E2%80%933)-brightgreen)
![Timing](https://img.shields.io/badge/Full%20SoC%20Fmax-217.25%20MHz%20DCS%2BDCE%20(0%20Violations)-brightgreen)
![DFS](https://img.shields.io/badge/Hardware%20DFS-50MHz%20Eco%20%E2%86%94%20216.7MHz%20Turbo%20(DCS)-blueviolet)
![Area](https://img.shields.io/badge/Logic%20Area-4%2C098%20(17.8%25%20GW5A--25)-blue)
![Registers](https://img.shields.io/badge/Registers-3%2C918%20FF%20(16.8%25%20GW5A--25)-blue)
![Peak](https://img.shields.io/badge/Peak%20INT8-6.93%20GOPS%20%40%2024.61%20GOPS%2FW-success)
![Power](https://img.shields.io/badge/Gowin%20GPA%20Power-80.5mW%20Eco%20%7C%2081.6mW%20Mix%20%7C%20281.8mW%20Peak-brightgreen)
![Track](https://img.shields.io/badge/IEEE%20CASS-Track%208-blueviolet)

A complete, 100% open-source **216.67 MHz Hardware-DFS (`DCS`) + Clock-Tree-Gated (`DCE`) + Sparsity-Gated RISC-V AI Accelerator SoC** (reaching **`217.253 MHz` `w_clk_soc` / `220.185 MHz` `w_clk_dp`**, **`99.0%` of the `218.8 MHz` `GW5A-LV25MG121NES` silicon pulse-width limit** while occupying only **`17.8%` Logic (`4,098` LUT+ALU), `16.8%` Registers (`3,918` FF), and `31.8%` CLS (`3,667`)** and achieving **`24.61 GOPS/W` peak (`281.8 mW`, `30.37 GOPS/W` dynamic)**, **`81.6 mW` real mixed-workload SoC power (`27.76 °C` Tj)**, and **`80.5 mW` Eco Standby (`~72 mW` physical @ `50 MHz`)** in Official Gowin Power Analyzer!) built around a deep-pipelined, weight-stationary **N × N systolic-array INT8 AI accelerator** (`N = 4` live on silicon using **8 cascaded dual-MAC `MULTADDALU12X12` DSPs + 4 sparsity-gated `MULT27X36` PPU DSPs** with all internal `IREG + PREG + OREG` registers enabled, `N = 8` verified in simulation), hard silicon **`DCS` glitch-free Turbo Boost (`50.000 MHz` Eco ↔ `216.667 MHz` Turbo)**, hard silicon **`DCE` accelerator clock-tree gating (`0 MHz` for `98.76%` of mixed SoC time)**, dual **AXI4-Lite SPI Master IPs** (Modes 0–3, DFS-aware SPI divider), a **Stage-2 Stream PIO Bridge**, a **Stage-3 LUT-Only Descriptor Stream DMA** (with live PIO-vs-DMA cycle-race telemetry on LCD!), an on-chip dual-output **`PLLA`** (`f_VCO = 1300 MHz`), and our custom **241.9 MHz open-source `rv32i_turbo_core` RV32I CPU** (100% binary- & IRQ-compatible with `picorv32_axi`, selectable via `USE_TURBO_CPU = 0` — zero encrypted vendor soft cores), built by Team **Spec2Signoff** for the **IEEE CASS Student Design Competition — Track 8 (AI-Driven Hardware)**.

Both custom IPs are synthesized, placed-and-routed, and **verified live on hardware** on a **Sipeed Tang Primer 25K (`GW5A-LV25MG121NES`)** board executing bit-exact `4×8×4` GEMM verification, a live **Stage 2 PIO vs Stage 3 DMA Cycle Race**, an **End-to-End 2-Layer Quantized 10-Digit (`0–9`) Neural Network** (`32×32` 4-channel `3×3` Conv2D — `36,864 MACs` in **`0.019 ms` / `52,000 FPS` @ `216.67 MHz`**, **76% live measured array utilization** → `4×4×4` Spatial Avg-Pool → **`64→10` Hardware FC Digit Classifier** achieving **`99.2%` held-out accuracy** across all 10 digits `0–9`) rendered onto the `0.96"` ST7735S IPS LCD through our own SPI Master IP, **plus a real-time Interactive PC Silicon Studio (`app/run_studio.bat`)** over the onboard **BL616 USB-C UART bridge (`C3`/`B3`, 115,200 baud, DFS-locked, ZERO PMODs unplugged!)**.

> **Consolidated Specification (Rev 2.0):** All frozen Stage 1 requirements (`M1–M16`), Errata (`E1–E3`), Normative Rules (`R1–R19`), Stage 1.5/2/3 SoC architecture, Hardware PMU (`DCS` + `DCE` + Sparsity), and Silicon Sign-Off are unified cleanly in **[`docs/specs/SPECIFICATION.md`](docs/specs/SPECIFICATION.md)** and **[`docs/specs/Accelerator_Specs.pdf`](docs/specs/Accelerator_Specs.pdf)**, with full gate-by-gate sign-off in **[`docs/review/SIGN_OFF_REPORT.md`](docs/review/SIGN_OFF_REPORT.md)**.

---

## 1. System at a Glance

![System overview](docs/img/01_system_overview.svg)

| Category | Specification & Verified Silicon Result |
|---|---|
| **Compute Core** | INT8 × INT8 → INT32 Weight-Stationary MAC array (`M1–M4`), double-buffered shadow weights, zero bubbles between K-tiles |
| **Tiling Engine** | `Mtile × N` output tiles, `TK = ⌈K/N⌉` K-tiles accumulated in INT32, `TM × TP` tiles per single `start` (`M5`, `M9`) |
| **Fused 2-Stage PPU** | Bias add → Bypass / ReLU / LeakyReLU (`PPU_Stage1`) → `× M0` (16b) → single-shifter algebraic Round-Half-Up `(x >>> s) + x[s-1]` + `out_zp` → INT8 clamp `[−128, 127]` (`PPU_Stage2`) |
| **Standard Interfaces** | AXI4-Stream ingress (activations, weights + `tuser` bias), AXI4-Stream egress (depth-3 skid FIFO), AXI4-Lite control/status |
| **Lossless Stall** | Unified `datapath_en = pipe_en && advance`; `pipe_en` never leaves `control_fsm` / `axi_stream_master_if` |
| **Pipeline Latency** | skew + grid + deskew = `2N−1` · + accum = `2N` · + PPU = `2N+2` active cycles (first `tvalid` at `2N+3`) |
| **SPI Master IP** | Standalone AXI4-Lite SPI Master (`M13–M16`), full-duplex Modes 0–3, depth-8 TX/RX FIFOs, auto-feed — drives the ST7735S LCD at **12.5 MHz** on board |
| **Silicon Target** | Sipeed **Tang Primer 25K (`GW5A-LV25MG121NES`)** — **Live `PLLA` + `DCS` + `DCE` Full SoC: `217.253 MHz` `w_clk_soc` / `220.185 MHz` `w_clk_dp`**, **`0` Setup / `0` Hold / `0` MPW Violations (`TNS = 0.000 ns`)**, **`17.8%` Logic (`4,098`)**, **`16.8%` FF (`3,918`)**, **`31.8%` CLS (`3,667`)**, **`26/56` BSRAM (100% `CE`/`OCE`-gated)**, **`16/28` DSP (Sparsity `CE0`-gated)**, **`1/6` PLLA · `1/8` DCS (`50M↔216.7M`) · `1/40` DCE (`w_clk_dp`)** (`6.933 GOPS` INT8, **`24.61 GOPS/W` Peak** / **`81.6 mW` Mixed** / **`80.5 mW` Eco**) |

### Deliverables by Stage

| Stage | Scope | Status |
|---|---|---|
| **Stage 1** | 16 RTL modules (`M1–M16`), bit-exact Python golden model (`model/golden_model.py`), ModelSim unit + SPI + top regressions (`N=4` & `N=8`, 0 lint warnings) | ✅ **Done** |
| **Stage 1.5** | Gowin synthesis → P&R (0 violations) → bitstream → **live 4-page interactive hardware prototype** on Tang Primer 25K (GEMM scoreboard + 32×32 4-ch Conv2D + 3 PMODs) | ✅ **Done (Hardware Verified)** |
| **Stage 2** | **Open-Source `241.9 MHz` RV32I Turbo SoC + On-Chip `216.67 MHz` `PLLA`** (`rv32i_turbo_core` + optional `picorv32_axi`, 32 KB TDP `OREG` ITCM/DTCM, 1-to-8 AXI4-Lite decoder with full forward+reverse register slices, R15 SLVERR trap, E3/R13/R14 Stream PIO, Dual SPI Master, R16 Level IRQs, GPIO + C Firmware) | ✅ **Done (`216.692 MHz` Post-PnR, `17.2%` Logic, `16.0%` FF, `24.67 GOPS/W`)** |
| **Stage 3** | **LUT-Only Descriptor Stream DMA (`0x4003_0000`, 0 DSPs)** with 100% registered Port B & local output capture streaming Weights/Biases + Activations + Output Drain at line rate alongside compiled RV32I C firmware | ✅ **Done (ModelSim + Live `216.67 MHz` Gowin Verified)** |

---

## 2. Architecture & Critical-Path Optimizations

### 2.1 Systolic Grid, Skew and Deskew (`M1–M4`)

![Systolic grid](docs/img/02_systolic_grid.svg)

- Activations flow **west → east**, partial sums **north → south**, weights are **stationary** (`w_active`) with a one-deep `w_shadow` for the next K-tile.
- `act_skew` delays lane *r* by *r* active cycles. The 10-bit lane carries `{load_w, swap_w, act[7:0]}` so control pulses stay in lockstep with data (E1/R8: `act_vec[r]` = bits `[(r+1)*DATA_W−1 : r*DATA_W]`).
- `w_skew` delays column *c* by *c* cycles so `Wnext[r][c]` reaches `PE[r][c]` at `t = r + c`.
- `deskew_unit` delays column *c* by `N−1−c` cycles so a full row reaches `accum_bank` on the same cycle.

### 2.2 K-Tiling Schedule (`M5`)

![K-tiling schedule](docs/img/04_k_tiling_schedule.svg)

- Loop order is **j (outer) → i (inner) → k (innermost)** (R18), so all `i` tiles of one `j` reuse the same weight set and `acc_mem` never holds more than `Mtile` rows (`MAX_TILE_ROWS`, independent of `TK`).
- **Lead invariant:** `s_axis_w` leads `s_axis_act` by exactly one K-tile. Lead 0 stalls via `need_w_preload`; lead ≥ 2 cannot be buffered.
- With `bias_en = 1`, the producer sends `N` beats with `tuser = 1` per output tile; with `bias_en = 0`, the packet is omitted and `ST_LOAD_BIAS` is skipped.
- Per-tile fixed overhead: **`4 + N + (2N + 2)`** cycles.

### 2.3 Control FSM (`M9`)

![Control FSM](docs/img/03_control_fsm.svg)

| Rule | Normative Requirement |
|---|---|
| R1 | `datapath_en = pipe_en && advance`; all datapath registers in M1–M6 + metadata pipe hold on `0` |
| R2 / R3 | Activation / weight pop strobes (`ST_LOAD_BIAS` pop is **not** gated by `datapath_en`, avoiding deadlock) |
| R4 / R5 | `load_w_ctrl` / `swap_w_ctrl` one-cycle `N`-bit pulses at `preload_cnt == 0` / `row_cnt == 0` |
| R9 / R10 | Metadata word `{valid, first_k, last_k, row_idx, tlast_meta}`, depth `2N−1`; `tlast` is counter-derived |
| R17 / R19 | Soft-reset clear scopes; `row_cnt` / `k_cnt` advance only in `ST_COMPUTE` |

### 2.4 Egress Flow Control (`M8`)

Depth-3 skid FIFO with registered `pipe_en <= (next_occ <= 1)`, where FIFO pop is never gated by `pipe_en` / `datapath_en`:

| `occ` | Free | `tvalid` | Next `pipe_en` | State |
|---|---|---|---|---|
| 0 | 3 | 0 | 1 | Empty |
| 1 | 2 | 1 | 1 | Full-rate streaming |
| 2 | 1 | 1 | 0 | Threshold: last slot reserved for in-flight beat |
| 3 | 0 | 1 | 0 | Full, zero overflow guaranteed |

### 2.5 Full-Stack 200+ MHz RTL, DSP & Silicon Optimizations Applied

- **Dual-MAC Cascaded `MULTADDALU12X12` Systolic Grid (`rtl/accel/core/systolic_array_grid.v`):** Packs **2 INT8×INT8 MACs per `MULTADDALU12X12` DSP** (8 DSPs for all 16 PEs, `0` fabric multipliers/adders) with hard silicon **`CASO→CASI` cascade** and **ALL internal DSP pipeline registers enabled (`A0/B0/A1/B1 IREG + PREG0/PREG1 + OREG` → `>333 MHz` silicon ceiling)** while preserving exact `2N−1 = 7`-cycle column latency!
- **6-Stage Deep-Pipelined DSP PPU (`rtl/accel/ppu/PPU_Stage1.v`, `PPU_Stage2.v`, `ppu_vector.v`):** Registers ReLU/LeakyReLU before instantiating hard **`MULT27X36` with `AREG + BREG + PREG + OREG` (`>333 MHz`)**, splits the 5-bit right shifter into 4-bit-step coarse (`Stage 2a`) + 2-bit fine (`Stage 2b`), splits the 39-bit overflow OR tree into 4×10-bit pre-registered groups, and fuses the 10-bit rounding + `out_zp` adder + INT8 clamp.
- **241.9 MHz Open-Source `rv32i_turbo_core` RV32I CPU (`rtl/soc/rv32i_turbo_core.v`):** Benchmarked 4 open-source RV32I CPUs on `GW5A-LV25MG121NES` (`darkriscv` `84.8 MHz`, `SERV` `132–156 MHz`, `PicoRV32` ceiling `164.6 MHz`), then engineered a drop-in binary- & IRQ-compatible RV32I CPU featuring an **`OREG` `SDPB` BSRAM Register File**, **zero-pre-mux 16-bit split-carry adder/subtractor**, **4b/1b iterative shifter**, **explicit bit-by-bit one-hot FSM**, and **100% registered AXI4-Lite I/O** reaching **`241.875 MHz` (`0/0` violations @ `4.2 ns`)**! (`picorv32_axi` remains selectable via `USE_TURBO_CPU = 0`.)
- **3-Stage `OREG` BSRAM Accumulator + `r_dp_en_d1` Pipeline Cut (`accum_bank.v`, `control_fsm.v`, `systolic_accelerator_top.v`, `accel_reg_file.v`, `axi_stream_master_if.v`):** Adds 3-cycle lookahead (`r_meta_pipe[META_DEPTH-4]`) to infer `SDPB` BSRAMs with internal `OREG` + pre-registered `first_k`/bias buffer (`0` LUTs before 32b adder), decouples `u_ppu` & `u_axis_master` onto `r_pipe_en_d1`, isolates `u_grid`/`u_accum` onto registered `r_dp_en_d1`, converts `control_fsm` to explicit one-hot transitions with pre-registered countdown flags, and cuts `o_reg_wr_err` off `CTRL`/`PPU_CFG`/`QUANT_CFG` writes — pushing standalone `systolic_accelerator_top` to **`209.594 MHz` (`0/0` violations, 2 Logic Levels)**!
- **Full `OREG` 32 KB TCM + Full Forward/Reverse AXI4-Lite Register Slice + Balanced 2-Stage Reset Tree (`soc_bram_axil.v`, `soc_stream_dma.v`, `soc_stream_pio.v`, `soc_axil_decoder.v`, `soc_rst_sync.v`):** Enables hardware `DPB` `OREG` (`339.8 MHz`) on both CPU Port A and DMA Port B, adds registered forward AW/W/AR + reverse B/R slices in `soc_axil_decoder`, registers local write commit in `soc_stream_pio` & `soc_stream_dma`, decouples DMA `TREADY`/`CEB` from accelerator FIFOs, and builds a 2-level fanout-bounded reset tree.
- **Hardware Glitch-Free Turbo DFS (`DCS`), Silicon Clock-Tree Gating (`DCE`), Dual DSP ReLU Sparsity Zero-Skipping & Live PMU Telemetry (`soc_pll_gw5a.v`, `systolic_accelerator_top.v`, `PPU_Stage1.v`, `ppu_vector.v`, `soc_gpio_axil.v`, `firmware/main.c`):**
  - **Hard Silicon `DCS` (`1/8`, `DCS_MODE = "RISING"`, `SELFORCE = 0`):** Glitch-free on-the-fly clock switching between **`50.000 MHz` Eco Standby (`CLKOUT1`, `ODIV1 = 26`)** and **`216.667 MHz` Turbo Boost (`CLKOUT0`, `ODIV0 = 6`)**, triggered automatically on Accelerator/DMA activity (`1.24%` Turbo / `98.76%` Eco in `tb_soc_full`) or live via PMOD DIP switch `SW0` (`LED[6]` = live Turbo indicator) and `PMU_CTRL` (`0x10`)!
  - **Hard Silicon `DCE` (`1/40`, `u_dp_dce`, `USE_DCE_CG = 1`):** Dynamically freezes the entire systolic accelerator compute clock tree (`w_clk_dp` across `u_w_skew`, `u_grid`, `u_deskew`, `u_accum`, `u_ppu`, and `gen_dp_en_pipe`) to **`0 MHz` for `98.76%`** of mixed-SoC cycles, with a local `w_clk_dp` reset register and `220.185 MHz` (`0/0/0`) post-PnR closure!
  - **Dual DSP Power Gating & ReLU Sparsity Zero-Skipping (`PPU_Stage1.v`, `ppu_vector.v`):** Freezes all `4× MULT27X36` PPU DSPs (`CE0 = 0`) during idle Stage 1 cycles **and** 3-beat ReLU-clamped zero runs (`0` extra LUTs on `DOUT`, 100% bit-exact), cutting `MULT27X36` `CE0` activity from `99.89%` → `1.13%` (PR #23) → **`0.033%`** (`−99.97%` total, **`−97.1%` further cut** even inside active compute!).
  - **Hardware PMU Counters, Live Sparsity Toggle & End-to-End 2-Layer CNN Firmware (`soc_gpio_axil.v`, `firmware/main.c`):** Adds `SPARSITY_CNT` (`0x14`), `TURBO_CYC_CNT` (`0x18`), DFS-aware SPI divider (`12.5 MHz` @ `50M` / `12.04 MHz` @ `216.7M`), **`CNN:0.019MS 52K FPS!`**, live `IRQ0`/`IRQ1` counters, a live **Stage 2 PIO vs Stage 3 DMA Cycle Race** on Page 2, live **`SW1` `ReLU` (~83% sparsity) ↔ `LeakyReLU` (~72% sparsity)** activation toggle, and a complete **2-Layer Neural Network** (`32×32` 4-Ch Conv2D → Spatial Pyramid Pooling → Hardware `4×16` INT8 FC Classifier on the same systolic array) classifying 4 live **`{SW3, SW2}`**-selectable digits (`'8'`, `'0'`, `'1'`, `'7'`)!

---

## 3. Tang Primer 25K Live Silicon Prototype (`fpga/`)

The Stage 1.5 hardware demo (`fpga/stage15_rom_demo_top.v`) runs **both custom IPs together on one chip** — `systolic_accelerator_top` (`N=4`) and `axi_lite_spi_master` (`M16`) — executing two live workloads back-to-back on silicon without resetting the accelerator:

1. **Workload 1 — Golden `4×8×4` GEMM Verification (`TK=2`, Bias + ReLU):**
   - Hardware sequencer configures `systolic_accelerator_top` over AXI4-Lite, streams 4 INT32 biases + 8 weight beats + 8 activation beats, and checks every output beat + `TLAST` bit-exact against the TFLite-verified golden reference (`CYC = 28`, `ACT = 8`).
2. **Workload 2 — Real-Time `32×32` 4-Channel `3×3` CNN Convolution:**
   - Immediately reconfigures the accelerator over AXI4-Lite (`TM=64, TP=1, TK=3, Mtile=16, ReLU=ON, shift=1`) and streams all `1,024` `3×3` `im2col` patches of a `32×32` handwritten digit `'8'` from a 4-lane stall-free ROM (`fpga/img32x32_rom.v`).
   - All 4 systolic columns compute 4 distinct filters **in parallel in a single pass**:
     - **Col 0 (`ORIG`):** Identity filter
     - **Col 1 (`DX`):** Sobel-X vertical edge detector
     - **Col 2 (`DY`):** Sobel-Y horizontal edge detector
     - **Col 3 (`EDG`):** Isotropic Laplacian `[-1,-1,-1; -1,+8,-1; -1,-1,-1]` edge detector
   - **Performance:** `36,864 MACs` in **`~4,048` cycles (`0.08 ms` @ 50 MHz)** with **`76%` live hardware-measured array utilization** (`ACTIVE_CYC_CNT / CYCLE_CNT = 3,072 / 4,048`), written into an on-chip Dual-Port BSRAM framebuffer and drawn onto the ST7735S LCD through `axi_lite_spi_master` at **12.5 MHz**.

### 3.1 Physical Hardware Plug-In Map (`fpga/tang_primer_25k.cst`)

| Connector / Control | Module | Function |
|---|---|---|
| **Top PMOD Slot** *(next to USB-A)* | **Sipeed 0.96" ST7735S IPS LCD PMOD** (`160×80`) | Live 4-page status & CNN output display driven by `M16` SPI Master IP (`12.5 MHz`) |
| **Middle PMOD Slot** *(between caps)* | **Sipeed PMOD-LEDx8** *(active-low)* | `[0]` PASS · `[1]` FAIL · `[2]` CONV_DONE · `[3]` LCD_RDY · `[5:4]` Active Page · **`[6]` Live `216.7 MHz` Turbo Indicator** · `[7]` Heartbeat |
| **Bottom PMOD Slot** *(next to USB-C)* | **Sipeed PMOD-BTN 4+4** *(active-low)* | `BTN0–3` Pages 1–4 · **`SW0`** Force `216.7M` Turbo ↔ Auto DFS · **`SW1`** Live `ReLU` ↔ `LeakyReLU` Sparsity Toggle · **`{SW3,SW2}`** Live Digit (`'8','0','1','7'`) for 2-Layer CNN Classifier |
| **Dock `S1` (`H11`) / `S2` (`H10`)** | Onboard Push-Buttons | `S1` Full System Reset · `S2` Re-run both GEMM + 32×32 Conv2D live (`RUN#` increments) |
| **Onboard USB-C (`C3`/`B3`)** | Built-In BL616 USB-UART | DFS-locked **115,200 baud 8N1** live link to **Spec2Signoff PC Studio (`app/run_studio.bat`)** — all 3 PMODs stay plugged in! (`28/28` pins locked) |

### 3.2 Interactive 4-Page LCD Interface (`fpga/st7735_lcd_ctrl.v`)

| Page 1/4 (`BTN0`) — Live System Metrics & 76% Utilization | Page 2/4 (`BTN1`) — Bit-Exact Golden 4×8×4 GEMM (`PASS`) |
| :---: | :---: |
| ![Page 1 System Metrics](docs/img/prototype/page1_sys_metrics_hd.png) | ![Page 2 GEMM Pass](docs/img/prototype/page2_gemm_pass_hd.png) |
| **Page 3/4 (`BTN2`) — Live Systolic CNN (`INPUT → OUT:EDG`)** | **Page 4/4 (`BTN3`) — 4-Column Parallel Feature Maps** |
| ![Page 3 Systolic CNN Edge](docs/img/prototype/page3_cnn_edge_hd.png) | ![Page 4 4-Ch Feature Maps](docs/img/prototype/page4_4ch_maps_hd.png) |

- **Page 1/4 (`BTN0`) — System Metrics:** Live clock, core Fmax, DSP/LUT utilization, Conv2D total/active cycles, hardware-computed `ARRAY UTIL: 76 PCT`, `36K MACS / 0.08 MS`, and `RUN#` counter.
- **Page 2/4 (`BTN1`) — Golden GEMM Proof:** Displays all 4 packed INT8 output rows (`R0`–`R3`) with per-row `[OK]` / `[ERR]` flags, `PASS/FAIL` banner, and `CYC` / `ACT` counters.
- **Page 3/4 (`BTN2`) — Live Systolic CNN (`INPUT → OUT:EDG`):** Side-by-side `64×64` upscaled `32×32` input digit `'8'` and live hardware Laplacian edge map from the systolic array.
- **Page 4/4 (`BTN3`) — 4-Column Parallel Feature Maps:** All 4 columns rendered simultaneously (`ORIG`, `DX` Sobel-X, `DY` Sobel-Y, `EDG` Laplacian).

### 3.3 Post-PnR Silicon Resource & Timing Summary (Gowin EDA `V1.9.12.04`)

| Metric | Measured (`stage15_rom_demo_top`) | Budget / Status |
|---|---|---|
| **Logic (LUT4 + ALU)** | `4,172 / 23,040` (`3,508 LUT + 664 ALU`) | **19%** (81% free) |
| **Registers (FF / Latches)** | `1,987 / 23,280` (`1,974 Logic FF + 13 I/O FF`) | **9%** (**0 Latches**) |
| **BSRAM** | `15 / 56` | **27%** (Accum + 4-lane ROM + 4-ch FB) |
| **DSP Macros** | `16 / 28` | **58%** (Well below 24-DSP estimate) |
| **Setup / Hold Violations** | `0 / 0` (`TNS = 0.000 ns`) | **100% Timing Clean @ 50 MHz** |
| **System / Core Fmax** | `52.1–63.0 MHz` demo / **`85.7 MHz` accelerator core** | Critical path of demo is in LCD renderer, not accelerator |

---

## 4. Register Maps

### Accelerator (`0x00–0x1C`, AXI4-Lite, `SLVERR` on invalid access)

| Offset | Name | Acc | Fields |
|---|---|---|---|
| `0x00` | `CTRL` | W | `[0]` start · `[1]` soft_rst · `[2]` done_clear *(write-1-to-pulse)* |
| `0x04` | `STATUS` | R | `[0]` busy · `[1]` done *(sticky level, drives `done_irq`)* · `[2]` stall_flag · `[3]` tile_done *(clr on read)* |
| `0x08` | `TILE_CFG` | R/W | `[7:0]` `cfg_tk` (1–255) · `[15:8]` `cfg_m_rows` (`N`–16) |
| `0x0C` | `PPU_CFG` | R/W | `[1:0]` `act_mode` · `[2]` `bias_en` · `[15:8]` `out_zp` |
| `0x10` | `QUANT_CFG` | R/W | `[15:0]` `quant_m0` · `[20:16]` `quant_shift` |
| `0x14` | `CYCLE_CNT` | R | Cycles from `start` to last `m_axis_tlast` handshake |
| `0x18` | `ACTIVE_CYC_CNT` | R | `datapath_en && ST_COMPUTE` cycles |
| `0x1C` | `TILE_CNT` | R/W | `[7:0]` `cfg_tp` · `[15:8]` `cfg_tm` |

Configuration is locked while `busy`, and retained across `start_pulse` and `soft_rst`.

### SPI Master IP (`0x00–0x10`, Modules 13–16)

![SPI master](docs/img/06_spi_master.svg)

| Offset | Name | Acc | Notes |
|---|---|---|---|
| `0x00` | `SPI_CTRL` | R/W | `cs_n`, `aux_dc`, `aux_rst_n`, `cpol`, `cpha`, `sample_delay[1:0]`, `spi_irq_en` |
| `0x04` | `SPI_STATUS` | R | `rx_valid`, `tx_empty`, `rx_overrun` *(clr on read)*, `tx_full`, `busy` |
| `0x08` | `SPI_CLK_DIV` | R/W | `1–65535` (reset 124); `fSCLK = fclk / (2·(clk_div+1))`; `0` → `SLVERR` |
| `0x0C` | `SPI_TX_DATA` | W | Push to depth-8 TX FIFO; `SLVERR` if full |
| `0x10` | `SPI_RX_DATA` | R | Pop RX FIFO; `SLVERR` if empty |

Recommended `clk_div` @ 50 MHz: **`124`** (200 kHz, SD init) · **`4`** (5 MHz, normal) · **`1`** (12.5 MHz, ST7735S LCD bursts).

---

## 5. Verification & Sign-Off Status

All **35 RTL/FPGA/SoC Verilog files** pass `vlog -lint` with **0 errors and 0 warnings**, and all **15 ModelSim simulation runs** (`11` unit/SPI suites + `tb_systolic_top` for `N=4` & `N=8` + `tb_stage15_rom_demo` + **`tb_soc_full` Full Open-Source `216.67 MHz` Live PLLA RV32I Turbo Stage 2/3 SoC**) pass with **0 mismatches**:

| Suite | Scope | Result |
|---|---|---|
| `tb_mac_pe` .. `tb_control_fsm` | Unit verification for `M1–M11` (MAC, skew/deskew, grid, accum, PPU, AXI-S slave/master, AXI-Lite, regfile, FSM) | ✅ **10/10 PASS** |
| `tb_spi_master` (`S1–S4`) | SPI Modes 0–3, `clk_div` clamp, FIFOs, `rx_overrun`, manual `cs_n`, aux pins, busy interlock | ✅ **PASS** |
| `tb_systolic_top` (`T1–T7`, `N=4`) | Full top-level: `TK=1/4`, `TM×TP`, zero-padding, random backpressure, R17.1 `soft_rst`, saturation/ties/ReLU/LeakyReLU, back-to-back layers | ✅ **PASS (0 mismatches)** |
| `tb_systolic_top` (`T1–T7`, `N=8`) | Parameterized 64-bit `8×8` top-level without touching RTL | ✅ **PASS (0 mismatches)** |
| `tb_stage15_rom_demo` | End-to-end Stage 1.5 Tang Primer 25K top-level (GEMM scoreboard + 32×32 Conv2D + LCD SPI + button page switching) | ✅ **PASS** |
| **`tb_soc_full` (Stage 2 + 3)** | **Full `217.25 MHz` `DCS+DCE` Open-Source RV32I Turbo SoC executing compiled C firmware:** R15 trap (`0xDEAD_BEEF`), Stage 2 PIO + real `irq[0]` ISR (`0x8000_0020`), Stage 3 LUT-only DMA (single + multi-tile + 2-Layer Conv2D & FC Classifier), Dual SPI + `irq[1]` ISR, PMU DFS + `SW1` ReLU/Leaky Sparsity Delta, 0 CPU traps | ✅ **PASS (554,662 cyc, 0 errors)** |

| Gate | Topic | Owner | Status |
|---|---|---|---|
| 0 | Lint clean (`vlog -lint` / `verilator --lint-only -Wall`), 0 warnings | RTL Owners | ✅ **PASS (35/35)** |
| 1 | 100% bit-exact: Unit (`U1–U8`), SPI (`S1–S4`), Top (`T1–T7`), Full SoC (`tb_soc_full`) | M9, M10 | ✅ **PASS (15/15)** |
| 2 | Protocol checkers (`chk_common.svh`: ARM IHI0051 AXIS stability, `tlast`, latency) | M9, M10 | ✅ **PASS** |
| 3 | `N = 4` and `N = 8` without modifying RTL | M10 | ✅ **PASS** |
| 4 | Zero-bubble K-tiling + live utilization counter (`76%` measured on hardware Conv2D) | M3, M10 | ✅ **PASS** |
| 5 | Clean repository & sign-off | Team | ✅ **PASS** |
| 6 | Gowin synthesis/P&R (`0` Setup / `0` Hold / `0` MPW violations @ **Live `216.667 MHz` `PLLA` + `DCS` + `DCE`**) + **Stage 1.5 & Stage 2/3 SoC Bitstreams (`217.253 MHz` `w_clk_soc` / `220.185 MHz` `w_clk_dp`, `17.8%` Logic, `16.8%` FF, `6.933 GOPS` INT8, `24.61 GOPS/W` Peak / `81.6 mW` Mixed / `80.5 mW` Eco)** | M1 / Team | ✅ **PASS (Verified on Silicon)** |

---

## 6. Quick Start

### 6.1 Run Full ModelSim Regression & Lint (Windows PowerShell)

```powershell
powershell -ExecutionPolicy Bypass -File scripts/run_all_modelsim.ps1
```

This single script:
1. Regenerates golden vectors via `python model/golden_model.py` (`N=4` & `N=8`).
2. Compiles and lints all 33 RTL/FPGA/SoC Verilog files (`vlog -lint`, fails on any warning).
3. Runs all 11 unit + SPI testbenches, `tb_systolic_top` (`N=4` and `N=8`), `tb_stage15_rom_demo`, and **`tb_soc_full`** (full PicoRV32 Stage 2+3 SoC).

### 6.2 Rebuild Open-Source RV32I C Firmware (Optional — Pre-Built `.hex` Included)

```powershell
powershell -ExecutionPolicy Bypass -File firmware/build_fw.ps1
# Auto-detects riscv*-gcc or Zig CC; generates firmware/fw_b0..b3.hex (board) & sim_b0..b3.hex (ModelSim)
```

### 6.3 Build & Flash Tang Primer 25K Bitstreams (Gowin EDA `V1.9.12+`)

**Option A — Full Open-Source Live `216.67 MHz` (`PLLA`) Compact RISC-V SoC (Stage 2 + Stage 3 DMA, Recommended):**
```powershell
cd fpga
gw_sh.exe build_gowin_soc.tcl
# Area-Opt Syn(-opt_goal area -map_option 1) + Zero-Bloat PnR(-replicate_resources 0 -route_option 2) @ 216.667 MHz PLLA
# Output bitstream: fpga/impl/pnr/tang_primer_25k_soc.fs (216.692 MHz Fmax L3, 0/0/0 Violations, 17.2% Logic, 16.0% FF, 24.67 GOPS/W!)
```
Or run Official Gowin Power Analyzer (GPA) with ModelSim-verified `.gpa` profiles (`soc_peak_compute.gpa` / `soc_workload_vcd.gpa`) & VCD toggle analysis:
```powershell
cd fpga && gw_sh.exe run_gowin_gpa_power.tcl
powershell -ExecutionPolicy Bypass -File fpga/scripts/sweep_gowin_soc.ps1
```
Or open `fpga/tang_primer_25k_soc.gprj` in Gowin FPGA Designer GUI.

**Option B — Stage 1.5 Standalone Hardware Sequencer Demo:**
```powershell
cd fpga
gw_sh.exe build_gowin.tcl
# Output bitstream: fpga/impl/pnr/tang_primer_25k_demo.fs
```

**Flashing in Gowin Programmer:**
1. In **Project → Configuration → Place & Route → Dual-Purpose Pin**, ensure **`CPU`**, **`SSPI`**, **`READY`**, and **`DONE`** are checked as regular IO (automatically set by both `.tcl` scripts).
2. In Gowin Programmer, set **Operation** to **`External Flash Mode`** (`exFlash Erase,Program,Verify`, Generic Flash) and program `tang_primer_25k_soc.fs` (or `tang_primer_25k_demo.fs`) so the board boots standalone over USB-C using the **exact same 3-PMOD plug-in** (no rewiring needed!).

### 6.4 Launch the Live Interactive PC Silicon Studio (`app/`)

Draw any digit `0–9` (or upload an image), stream `1,024` bytes over the Tang Primer 25K's built-in **USB-C UART (`C3`/`B3`, 115,200 baud)** to real FPGA silicon with **all 3 PMODs still plugged in**, step cycle-by-cycle through the **9-stage Hardware Systolic Pipeline** (`Input & UART → Fill → Full 4×4 Array (8× MULTADDALU12X12) → Drain → PPU Finish → 4-Ch Conv2D Gallery → L2: 0–3 → L2: 4–9 → Result`), compare live `ReLU ↔ LeakyReLU` sparsity, and watch BOTH the PC Studio and the board's `0.96"` ST7735S LCD update simultaneously:

```powershell
# Double-click app/run_studio.bat (or run from terminal — zero pip installs required!):
python app/studio_server.py
```

- **Zero external Python dependencies:** Uses native Windows Win32 `ctypes` serial I/O (`115,200` baud 8N1) and automatically launches in a native Edge/Chrome desktop app window (with seamless bit-exact simulator fallback when the board is disconnected).
- **Live Silicon Specs (`tang_primer_25k_soc.fs` with Onboard UART):** `w_clk_soc = 216.749 MHz`, `w_clk_dp = 217.279 MHz`, **`0` Setup / `0` Hold / `0` MPW violations**, `4,538` Logic (`20%`), `3,909` FF (`17%`), `28/28` pins locked (`C3` TX, `B3` RX).

---

## 7. Stage 2 & Stage 3 — Complete Open-Source PicoRV32 RISC-V SoC (`rtl/soc/`, `firmware/`)

![SoC](docs/img/05_soc_stage2.svg)

We integrated the 100% open-source **PicoRV32 (`picorv32_axi`, ISC License)** RV32I processor — avoiding encrypted vendor soft cores — strictly obeying Spec §6.1–§6.7, Errata E3, and Normative Rules R13–R16, **plus** the Stage 3 LUT-only Descriptor Stream DMA (`0x4003_0000`, 0 DSPs):

| Region | Base | Size | Module | Notes |
|---|---|---|---|---|
| **Trap / Unmapped** | `0x0000_0000` | Default | `soc_axil_default_slave` | Rule R15: decoupled AW/W, always `SLVERR` / `0xDEAD_BEEF`, never hangs |
| **AI Accelerator** | `0x4000_0000` | 64 B | `systolic_accelerator_top` | Frozen Stage 1 `M12` (`N=4`, zero RTL changes) |
| **SPI Master #0** | `0x4001_0000` | 64 B | `axi_lite_spi_master` | Frozen Stage 1 `M16` driving 0.96" ST7735S IPS LCD @ 12.5 MHz |
| **Stream PIO (Stage 2)** | `0x4002_0000` | 64 B | `soc_stream_pio` | Errata E3, Rules R13/R14 atomic MMIO ↔ AXI4-Stream bridge |
| **Stream DMA (Stage 3)** | `0x4003_0000` | 64 B | `soc_stream_dma` | **LUT-only (0 DSP)** Descriptor DMA on DTCM Port B (auto `tuser`/`tlast` framing, line-rate streaming) |
| **Board GPIO + PMU + UART** | `0x4004_0000` | 64 B | `soc_gpio_axil` | PMOD-LEDx8 (`LED[6]` = live Turbo), PMOD-BTN 4+4 (`SW0–SW3`), Dock `S2`, Cycle Timer, `PMU_CTRL` (`0x10`), `SPARSITY_CNT` (`0x14`), `TURBO_CYC_CNT` (`0x18`), DFS-aware 115,200-baud UART (`0x1C–0x24`, `C3`/`B3`) |
| **SPI Master #1** | `0x4005_0000` | 64 B | `axi_lite_spi_master` | Frozen Stage 1 `M16` (2nd SPI for TF Card / Aux loopback self-test) |
| **Unified ITCM/DTCM** | `0x8000_0000` | 32 KB | `soc_bram_axil` | True Dual-Port BSRAM (`Port A` = CPU byte-write AXI-Lite, `Port B` = Stage 3 DMA); `SLVERR` for offsets ≥ 32 KB |

**Locked CPU & IRQ Contract:** `PROGADDR_RESET = 0x8000_0000`, `PROGADDR_IRQ = 0x8000_0020`, `ENABLE_IRQ = 1`, `LATCHED_IRQ = 0` (pure level-sensitive), `COMPRESSED_ISA = 0`, `BARREL_SHIFTER = 1`, `ENABLE_MUL = 0`, `ENABLE_DIV = 0` (**0 DSPs**). Level-only IRQs per Rule R16: `irq[0] = done_irq`, `irq[1] = spi0_irq`, `irq[31:2] = 0`.

### Full Stage 2 + Stage 3 SoC Post-PnR Results — 6-Stage Optimization Progression (Gowin EDA `V1.9.12.04`, `GW5A-LV25MG121NES`)

Combining **On-Chip `PLLA` (`50 MHz × 26 / 6 = 216.667 MHz`)**, **Dual-MAC Cascaded `MULTADDALU12X12` DSPs (`IREG+PREG+OREG`)**, **6-Stage Zero-FF `PPU_Stage1` + 3-Bit-Grouped LUT4 `PPU_Stage2`**, **`OREG` `DPB`/`SDPB` BSRAMs (`339.8 MHz`)**, our area-minimized **`rv32i_turbo_core` RV32I CPU (`604 FF`)**, **100% Registered DMA Port B + Narrowed AXI4-Lite Slices**, and **`-opt_goal area -map_option 1 -replicate_resources 0` Zero-Bloat Flow**:

| Metric | Stage A: Baseline | Stage B–C: PicoRV32 Opt (PR #18) | Stage D–E: Live 216.7M PLLA (PR #20) | Stage F–G: Sub-4K & CE-Gated (PR #23) | Stage H: **`DCS` DFS + `DCE` Gate + Sparsity `217.25 MHz` SoC (PR #24)** | Total Gain (A → H) |
|---|---|---|---|---|---|---|
| **Full-SoC Actual Fmax** | `80.515 MHz` | `114.706 MHz` | `217.074 MHz` | `216.692 MHz` | **`217.253 MHz` `w_clk_soc` / `220.185 MHz` `w_clk_dp`** *(Live `DCS`: `50.0M ↔ 216.67M`)* | **`+169.8%` (`2.70×`!)** |
| **Violations (Setup / Hold / MPW)** | `0 / 0 / 0` @ `50 MHz` | `0 / 0 / 0` @ `114.3 MHz` | `0 / 0 / 0` @ `216.67 MHz` | `0 / 0 / 0` @ `216.67 MHz` | **`0 / 0 / 0` @ `216.667 MHz` (`TNS = 0.000 ns`)** | **`4.33×` live board clock!** |
| **Peak INT8 Throughput** | `2.58 GOPS` | `3.67 GOPS` | `6.933 GOPS` | `6.933 GOPS` | **`6.933 GOPS`** *(52,000 FPS `32×32` 4-ch Conv2D live!)* | **`+169%` GOPS** |
| **Logic (LUT4 + ALU)** | `7,087 (31%)` | `8,179 (36%)` | `4,558 (19.8%)` | `3,951 (17.2%)` | **`4,098 / 23,040 (17.8% — 3,737 LUT + 361 ALU)`** | **`−42.2%` vs A (`−49.9%` vs C!)** |
| **Registers (FF / Latches)** | `4,462 (19%)` | `6,615 (29%)` | `4,451 (19.1%)` | `3,725 (16.0%)` | **`3,918 / 23,280 (16.8%, 0 Latches)`** | **`−12.2%` vs A (`−40.8%` vs C!)** |
| **CLS (Logic Slices)** | `~5,900 (51%)` | `~6,900 (60%)` | `4,030 (35.0%)` | `3,492 (30.3%)` | **`3,667 / 11,520 (31.8%)`** | **`−37.8%` vs A!** |
| **Silicon Clock / RAM / DSP** | `26 BSRAM / 16 DSP` | `18 BSRAM / 12 DSP` | `26 BSRAM / 16 DSP / 1 PLLA` | `26 BSRAM / 16 DSP / 1 PLLA` | **`26 BSRAM · 16 DSP · 1 PLLA · 1 DCS · 1 DCE`** | **Hardware DFS + Clock Gate!** |
| **PPU `4× MULT27X36` `CE0`** | `99.89%` | `99.89%` | `99.89%` | `1.15%` | **`0.033%`** *(Idle + ReLU 3-beat zero-skipping!)* | **`−99.97%` DSP switching!** |
| **Power — Gowin GPA Peak `6.93G`** | — | — | — | `281.08 mW` | **`281.75 mW`** (`53.5` stat + `228.3` dyn, `34.52 °C` Tj, **`24.61 GOPS/W`**) | **`30.37 GOPS/W` dynamic!** |
| **Power — Gowin GPA Mixed / Eco** | `122.0 mW` @ 50M | `99.9 mW` @ 50M | `390.8 mW` def | `81.32 mW` mix | **`81.58 mW` Mix (`27.76 °C`) · `80.45 mW` Eco (`~72 mW` @ 50M)** | **`98.76%` Eco + `DCE=0Hz`!** |

#### Official Gowin Power Analyzer (GPA) 4-Corner Sign-Off & Multi-Layer Power Proof (`fpga/power/vcd_activity_report.txt`)
Every single one of the `26 BSRAMs` (`16 DPB` + `10 SDPB`) and `12 DSPs` (`8 MULTADDALU12X12` + `4 MULT27X36`) is 100% `CE`/`OCE`-gated (`0` stray `VCC`), backed by hard silicon `DCS` DFS (`1/8`) and `DCE` clock-tree gating (`1/40`), verified cycle-by-cycle over all `483,552` cycles of `tb_soc_full`:
- **Layer 1 — Hardware `DCS` Turbo DFS (`50.000 MHz ↔ 216.667 MHz`):** `1.24%` (`5,990` cycles) in `216.67 MHz` Turbo, **`98.76%` in `50.000 MHz` Eco** (`SW0` forces Turbo live!).
- **Layer 2 — Hard Silicon `DCE` Clock-Tree Gate (`w_clk_dp`):** `1.24%` (`6,013` cycles) active — accelerator datapath clock tree is **`0 MHz` for `98.76%`** of SoC cycles!
- **Layer 3 — Dual DSP Power Gating + ReLU Sparsity Zero-Skipping (`4× MULT27X36` `CE0`):** `99.89% → 1.13%` (PR #23) → **`0.033%` (`160 / 483,552` cycles, `−99.97%`!)** with **`74%` live measured hardware sparsity (`238 / 320` zero lanes)**.
- **Layer 4 — `16× DPB` BRAM & `2× SDPB` RF `CE`/`OCE` Gating:** Port B `OCEB` `100% → 0.06%` (`−99.94%`), RF `CEB`/`OCE` `100% → 11.73%` (`−88.27%`).
- **4 Official Gowin GPA Corners (`V1.9.12.04`, `0.90V` Core):** `387.15 mW` (Default unannotated) · **`281.75 mW` (`24.61 GOPS/W`, `34.52 °C` Tj)** (`soc_peak_compute.gpa`) · **`81.58 mW` (`28.11 mW` dyn, `27.76 °C` Tj)** (`soc_workload_vcd.gpa`) · **`80.45 mW` (`27.72 °C` Tj, `~72 mW` physical @ `50 MHz`)** (`soc_eco_standby_50m.gpa`).

#### Open-Source RV32I CPU Benchmark on `GW5A-LV25MG121NES` (`Slow 0.873V 0C ES`)
| Open-Source RV32I CPU | Standalone Fmax | Logic / FF / BSRAM | Bottleneck on GW5A-25 ES |
|---|---|---|---|
| `darkriscv` | `84.8 MHz` | `~900 LUT / 2 BSRAM` | Unpipelined `SDPB/DO -> IFPC` (`11.8 ns`) |
| `SERV (W=4)` | `132.4 MHz` | `~650 LUT / 1 BSRAM` | Unpipelined `rf_ram/DO -> FSM` (`7.55 ns`) |
| `SERV (W=1)` | `156.4 MHz` | `~420 LUT / 1 BSRAM` | Unpipelined `rf_ram/DO -> rcnt/RESET` (`6.04 ns`) |
| `PicoRV32` (`TWO_CYCLE_ALU/CMP`) | `164.6 MHz` | `~1,850 LUT / 2 BSRAM` | Hard architectural ceiling (`cpuregs -> alu`) |
| **`rv32i_turbo_core` (Ours, Default)** | **`241.875 MHz` (`0/0` @ `4.2 ns`)** | **`1,224 LUT (6%) / 996 FF / 2 BSRAM`** | **`OREG` RF + 16b split-carry + explicit 1-hot FSM (`2` Logic Levels!)** |

---

## 8. Team & Ownership

| # | Role | Modules / Files |
|---|---|---|
| 1 | Systolic core + Gate 6 | `mac_pe`, `systolic_array_grid`, `fpga/*` |
| 2 | Ingress + skew/deskew | `skew_unit`, `deskew_unit`, `axi_stream_slave_if` (`sync_fifo`, `bias_collector`) |
| 3 | K-tiling + top | `accum_bank`, `systolic_accelerator_top` |
| 4 | PPU + AXI-Lite | `ppu_vector` (`PPU_Stage1`, `PPU_Stage2`), `axi_lite_slave_if` |
| 5 | Egress + regs | `axi_stream_master_if`, `accel_reg_file` |
| 6 | Control FSM | `control_fsm` |
| 7 | SPI FIFOs/regs/top | `spi_fifo`, `spi_reg_file`, `axi_lite_spi_master`, `spi_slave_bfm` |
| 8 | SPI core | `spi_master_core`, `tb_spi_master` |
| 9 | DV 1 | `golden_model.py`, `chk_common.svh`, `U1–U5` |
| 10 | DV 2 | `U6–U8`, `tb_systolic_top`, regression runner |

---

## 9. Repository Layout

```text
├── rtl/
│   ├── accel/
│   │   ├── systolic_accelerator_top.v       # M12 Top-level AI Accelerator (DCE clock-gated w_clk_dp @ 220.2 MHz)
│   │   ├── core/                            # M1–M5: mac_pe, systolic_array_grid (8x MULTADDALU12X12), skew/deskew, OREG accum_bank
│   │   ├── ppu/                             # M6: ppu_vector, PPU_Stage1 (Sparsity-gated 4x MULT27X36), PPU_Stage2
│   │   ├── axi_stream_slave_if/             # M7: axi_stream_slave_if, sync_fifo, bias_collector
│   │   ├── axi_stream_master_if/            # M8: axi_stream_master_if (depth-4 skid FIFO)
│   │   ├── fsm/                             # M9: control_fsm (1-hot zero-bubble K-tiling + R17.1 soft_rst)
│   │   ├── axi_lite_slave_if/               # M10: axi_lite_slave_if
│   │   └── accel_reg_file/                  # M11: accel_reg_file
│   ├── spi/                                 # M13–M16: spi_fifo, spi_reg_file, spi_master_core, axi_lite_spi_master
│   └── soc/                                 # Stage 2 & 3 Open-Source RV32I Turbo SoC (rv32i_turbo_core, picorv32, decoder, 32KB BRAM, PIO, DMA, GPIO+PMU, trap)
├── app/
│   ├── run_studio.bat                       # One-click Windows launcher for the Interactive Tang Primer 25K Silicon Studio
│   ├── studio_server.py                     # Zero-pip-dependency HTTP + Win32 ctypes 115,200-baud UART bridge + bit-exact sim fallback
│   ├── index.html                           # Dark interactive 9-stage Systolic Pipeline Visualizer + 0-9 Draw Pad + 4-Ch Edge Gallery
│   └── fc10_weights.json                    # Quantized INT8 64->10 FC weights (99.2% held-out accuracy, matched to firmware/fc10_weights.h)
├── firmware/
│   ├── start.S, link.ld, soc_regs.h, fc10_weights.h, main.c # Bare-metal RV32I C firmware (10-Digit 0-9 2-Layer CNN, USB-C UART server, DMA Race, LCD UI)
│   ├── build_fw.ps1                         # RV32I firmware build script (GCC or Zig CC, 0 warnings)
│   └── fw_b0..b3.hex, sim_b0..b3.hex        # Pre-built 32 KB byte-lane BRAM images (board & ModelSim)
├── fpga/
│   ├── tang_primer_25k_soc_top.v            # Stage 2/3 Full Open-Source 217.25 MHz DCS+DCE Turbo SoC board top
│   ├── soc_pll_gw5a.v                       # Dual-output GW5A PLLA (216.67M / 50.0M) + hard glitchless DCS DFS
│   ├── tang_primer_25k_soc.{cst,sdc,gprj}   # Full SoC Tang Primer 25K pinout, timing & Gowin IDE project
│   ├── build_gowin_soc.tcl                  # 217.25 MHz (0/0/0) DCS+DCE live silicon build script
│   ├── run_gowin_gpa_power.tcl              # Official Gowin GPA 4-corner power sign-off runner
│   ├── constraints/                         # syn_soc_relaxed.sdc, impl_soc_tight.sdc, pblock_soc.cst
│   ├── scripts/                             # sweep_gowin_soc.ps1, analyze_vcd_power.py
│   ├── power/                               # soc_peak_compute.gpa, soc_workload_vcd.gpa, soc_eco_standby_50m.gpa, vcd_activity_report.txt
│   ├── stage15_rom_demo_top.v               # Stage 1.5 live GEMM + 32x32 4-ch Conv2D demo top (62.57 MHz, 0/0)
│   ├── st7735_lcd_ctrl.v, img32x32_rom.v, font5x7_rom.v
│   └── tang_primer_25k.{cst,sdc,gprj}, build_gowin.tcl
├── model/
│   └── golden_model.py                      # Bit-exact INT8 TFLite/gemmlowp reference & vector generator (N=4 & N=8)
├── tb/                                      # 15 SystemVerilog testbenches (incl. tb_soc_full.sv) + chk_common.svh + spi_slave_bfm.sv
├── scripts/
│   ├── run_all_modelsim.ps1                 # Full Windows ModelSim 35-file lint + 15-suite regression runner
│   ├── lint.sh                              # Gate 0 Verilator -Wall lint script
│   └── rtl.f                                # Complete 35-file Stage 1–3 RTL + FPGA filelist
└── docs/
    ├── img/                                 # Publication-grade IEEE/ASIC SVG block diagrams (Figs. 1–6) & prototype/ hardware photos
    ├── specs/                               # Consolidated Rev 2.0 Specification (SPECIFICATION.md + Accelerator_Specs.pdf)
    ├── review/                              # Authoritative Gate 0–6 Verification & Silicon Sign-Off Report (SIGN_OFF_REPORT.md)
    └── standards/                           # RTL coding & formatting guidelines
```

---

**IEEE CASS Student Design Competition — Track 8 (AI-Driven Hardware)** · Team **Spec2Signoff**
License: *TBD by Team Leader*.
