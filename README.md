# Spec2Signoff — 2D Systolic Array AI Accelerator & SPI Master IP

![Verilog](https://img.shields.io/badge/RTL-Verilog--2001-blue)
![CPU](https://img.shields.io/badge/CPU-RV32I%20Turbo%20241.9MHz%20(Open--Source)-purple)
![FPGA](https://img.shields.io/badge/FPGA-Tang%20Primer%2025K%20(GW5A--LV25)-orange)
![Sim](https://img.shields.io/badge/ModelSim-15%2F15%20PASS%20(Stage%201%E2%80%933)-brightgreen)
![Timing](https://img.shields.io/badge/Full%20SoC%20Fmax-216.69%20MHz%20Live%20PLLA%20(0%20Violations)-brightgreen)
![Area](https://img.shields.io/badge/Logic%20Area-3%2C951%20(17.2%25%20GW5A--25)-blue)
![Registers](https://img.shields.io/badge/Registers-3%2C725%20FF%20(16.0%25%20GW5A--25)-blue)
![Peak](https://img.shields.io/badge/Peak%20INT8-6.93%20GOPS%20%40%2024.67%20GOPS%2FW-success)
![Power](https://img.shields.io/badge/Gowin%20GPA%20Power-81.3mW%20Mix%20%7C%20281.1mW%20Peak-brightgreen)
![Track](https://img.shields.io/badge/IEEE%20CASS-Track%208-blueviolet)

A complete, 100% open-source **216.67 MHz Live On-Chip PLLA Sub-4K-LUT & 100%-CE-Gated RISC-V AI Accelerator SoC** (reaching **`99.0%` of the `218.8 MHz` `GW5A-LV25MG121NES` silicon pulse-width limit** while occupying only **`17.2%` Logic (`3,951` LUT+ALU), `16.0%` Registers (`3,725` FF), and `30.3%` CLS (`3,492`)** and achieving **`24.67 GOPS/W` peak (`281.1 mW`, `30.46 GOPS/W` dynamic)** & **`81.3 mW` real mixed-workload SoC power (`27.75 °C` Tj)** in Official Gowin Power Analyzer!) built around a deep-pipelined, weight-stationary **N × N systolic-array INT8 AI accelerator** (`N = 4` live on silicon using **8 cascaded dual-MAC `MULTADDALU12X12` DSPs + 4 `MULT27X36` PPU DSPs** with all internal `IREG + PREG + OREG` registers enabled, `N = 8` verified in simulation), dual **AXI4-Lite SPI Master IPs** (Modes 0–3), a **Stage-2 Stream PIO Bridge**, a **Stage-3 LUT-Only Descriptor Stream DMA**, an on-chip **`PLLA`** (`50 MHz × 26 / 6 = 216.667 MHz`, `f_VCO = 1300 MHz`), and our custom **241.9 MHz open-source `rv32i_turbo_core` RV32I CPU** (100% binary- & IRQ-compatible with `picorv32_axi`, selectable via `USE_TURBO_CPU = 0` — zero encrypted vendor soft cores), built by Team **Spec2Signoff** for the **IEEE CASS Student Design Competition — Track 8 (AI-Driven Hardware)**.

Both custom IPs are synthesized, placed-and-routed, and **verified live on hardware** on a **Sipeed Tang Primer 25K (`GW5A-LV25MG121NES`)** board executing bit-exact `4×8×4` GEMM verification and real-time `32×32` 4-channel `3×3` CNN convolution (`36,864 MACs` in `0.08 ms`, **76% live measured array utilization**) rendered onto a `0.96"` ST7735S IPS LCD through our own SPI Master IP.

> **Rule of precedence.** The specification has two parts: Part I (frozen v1.1 body) and Part II (Errata **E1–E3** + Rules **R1–R19**). **If they conflict, Part II governs.** Verilog fragments in Part I are historical only — RTL follows Part II strictly.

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
| **Silicon Target** | Sipeed **Tang Primer 25K (`GW5A-LV25MG121NES`)** — **Live `PLLA` Full SoC: `216.667 MHz` (`216.692 MHz` Fmax, Level 3)**, **`0` Setup / `0` Hold / `0` MPW Violations (`+0.022 ns` MPW margin!)**, **`17.2%` Logic (`3,951`)**, **`16.0%` FF (`3,725`)**, **`30.3%` CLS (`3,492`)**, **`26/56` BSRAM (100% `CE`/`OCE`-gated `OREG`)**, **`16/28` DSP (100% `CE0`-gated)**, **`1/6` PLLA** (`6.933 GOPS` INT8, **`24.67 GOPS/W` Peak** / **`81.3 mW` Real Mixed SoC**) |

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
- **Sub-4K-Logic Area-Minimized & 100%-CE/OCE Power-Gated `216.67 MHz` Full-SoC Pass (`rv32i_turbo_core.v`, `soc_bram_axil.v`, `systolic_accelerator_top.v`, `PPU_Stage1.v`, `PPU_Stage2.v`, `ppu_vector.v`, `soc_axil_decoder.v`, `soc_stream_dma.v`, `soc_stream_pio.v`, `soc_gpio_axil.v`, `spi_master_core.v`, `axi_lite_slave_if.v`, `bias_collector.v`, `build_gowin_soc.tcl`):** Merges 11 mutually exclusive registers inside `rv32i_turbo_core` and eliminates 3 FSM states (`−324 FFs`, 1 cycle faster on LOAD/LUI/JAL/JALR!), feeds 1-LUT4-per-bit ReLU/LeakyReLU directly into hard `MULT27X36.BREG`, uses shared `w_ovf_mask` + 3-bit LUT4 overflow nibbles in `PPU_Stage2`, applies ARM IHI0022E §A3.3.1 simultaneous AW+W handshakes in `soc_stream_dma` & `soc_gpio_axil`, AND adds **100% hardware Clock-Enable Power Gating** eliminating every stray `VCC` enable across all `26 BSRAMs` & `12 DSPs`: `r_pipe_en_d1 <= w_pipe_en && w_fsm_busy` (`4× MULT27X36` + `264` egress FFs cut `99.89% → 1.15%`, `−98.85%`), `OCEB(r_b_rd_d1)` on `16× DPB` BRAMs (`100% → 0.06%`, `−99.94%`), and state-gated `CEB`/`OCE` on `2× SDPB` CPU Register File (`100% → 11.73%`, `−88.27%`) — closing **`3,951` Logic (`17.2%`)**, **`3,725` FF (`16.0%`)**, **`3,492` CLS (`30.3%`)** at **`216.692 MHz` (Level 3, `0/0/0`)** with **`281.08 mW` (`24.67 GOPS/W`)** peak sustained compute and **`81.32 mW` (`27.75 °C` Tj)** real mixed-workload SoC power in Official Gowin Power Analyzer!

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
| **Middle PMOD Slot** *(between caps)* | **Sipeed PMOD-LEDx8** *(active-low)* | `[0]` PASS · `[1]` FAIL · `[2]` CONV_DONE · `[3]` LCD_RDY · `[5:4]` Active Page · `[6]` RUN# bit0 · `[7]` 1.5 Hz Heartbeat |
| **Bottom PMOD Slot** *(next to USB-C)* | **Sipeed PMOD-BTN 4+4** *(active-low)* | `BTN0` Page 1 (Metrics) · `BTN1` Page 2 (GEMM) · `BTN2` Page 3 (Input→Edge) · `BTN3` Page 4 (4-Ch Maps) |
| **Dock `S1` (`H11`) / `S2` (`H10`)** | Onboard Push-Buttons | `S1` Full System Reset · `S2` Re-run both GEMM + 32×32 Conv2D live (`RUN#` increments) |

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
| **`tb_soc_full` (Stage 2 + 3)** | **Full `216.67 MHz` Open-Source RV32I Turbo SoC executing compiled C firmware:** R15 trap (`0xDEAD_BEEF`), Stage 2 PIO + real `irq[0]` ISR (`0x8000_0020`), Stage 3 LUT-only DMA (single + multi-tile + 4-ch Conv2D), Dual SPI + `irq[1]` ISR, 0 CPU traps | ✅ **PASS (474,852 cyc, 0 errors)** |

| Gate | Topic | Owner | Status |
|---|---|---|---|
| 0 | Lint clean (`vlog -lint` / `verilator --lint-only -Wall`), 0 warnings | RTL Owners | ✅ **PASS (35/35)** |
| 1 | 100% bit-exact: Unit (`U1–U8`), SPI (`S1–S4`), Top (`T1–T7`), Full SoC (`tb_soc_full`) | M9, M10 | ✅ **PASS (15/15)** |
| 2 | Protocol checkers (`chk_common.svh`: ARM IHI0051 AXIS stability, `tlast`, latency) | M9, M10 | ✅ **PASS** |
| 3 | `N = 4` and `N = 8` without modifying RTL | M10 | ✅ **PASS** |
| 4 | Zero-bubble K-tiling + live utilization counter (`76%` measured on hardware Conv2D) | M3, M10 | ✅ **PASS** |
| 5 | Clean repository & sign-off | Team | ✅ **PASS** |
| 6 | Gowin synthesis/P&R (`0` Setup / `0` Hold / `0` MPW violations @ **Live `216.667 MHz` `PLLA`**) + **Stage 1.5 & Stage 2/3 SoC Bitstreams (`216.692 MHz` Full-SoC Fmax, `17.2%` Logic, `16.0%` FF, `6.933 GOPS` INT8, `24.67 GOPS/W` Peak / `81.3 mW` Real Mixed SoC)** | M1 / Team | ✅ **PASS (Verified on Silicon)** |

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
| **Board GPIO + Timer** | `0x4004_0000` | 64 B | `soc_gpio_axil` | PMOD-LEDx8, PMOD-BTN 4+4, Dock `S2`, 50 MHz cycle counter, debug scratch |
| **SPI Master #1** | `0x4005_0000` | 64 B | `axi_lite_spi_master` | Frozen Stage 1 `M16` (2nd SPI for TF Card / Aux loopback self-test) |
| **Unified ITCM/DTCM** | `0x8000_0000` | 32 KB | `soc_bram_axil` | True Dual-Port BSRAM (`Port A` = CPU byte-write AXI-Lite, `Port B` = Stage 3 DMA); `SLVERR` for offsets ≥ 32 KB |

**Locked CPU & IRQ Contract:** `PROGADDR_RESET = 0x8000_0000`, `PROGADDR_IRQ = 0x8000_0020`, `ENABLE_IRQ = 1`, `LATCHED_IRQ = 0` (pure level-sensitive), `COMPRESSED_ISA = 0`, `BARREL_SHIFTER = 1`, `ENABLE_MUL = 0`, `ENABLE_DIV = 0` (**0 DSPs**). Level-only IRQs per Rule R16: `irq[0] = done_irq`, `irq[1] = spi0_irq`, `irq[31:2] = 0`.

### Full Stage 2 + Stage 3 SoC Post-PnR Results — 6-Stage Optimization Progression (Gowin EDA `V1.9.12.04`, `GW5A-LV25MG121NES`)

Combining **On-Chip `PLLA` (`50 MHz × 26 / 6 = 216.667 MHz`)**, **Dual-MAC Cascaded `MULTADDALU12X12` DSPs (`IREG+PREG+OREG`)**, **6-Stage Zero-FF `PPU_Stage1` + 3-Bit-Grouped LUT4 `PPU_Stage2`**, **`OREG` `DPB`/`SDPB` BSRAMs (`339.8 MHz`)**, our area-minimized **`rv32i_turbo_core` RV32I CPU (`604 FF`)**, **100% Registered DMA Port B + Narrowed AXI4-Lite Slices**, and **`-opt_goal area -map_option 1 -replicate_resources 0` Zero-Bloat Flow**:

| Metric | Stage A: Baseline | Stage B–C: PicoRV32 Opt (PR #18) | Stage D: 200 MHz SoC (PR #19) | Stage E: Live 216.7M PLLA (PR #20) | Stage F–G: **Sub-4K & 100%-Gated `216.67 MHz` SoC (PR #23)** | Total Gain (A → G) |
|---|---|---|---|---|---|---|
| **Full-SoC Actual Fmax** | `80.515 MHz` | `114.706 MHz` | `200.031 MHz` | `217.074 MHz` | **`216.692 MHz` (Level 3)** *(Live `PLLA`: `216.667 MHz`, `99.0%` of `218.8 MHz` MPW wall!)* | **`+169.1%` (`2.69×`!)** |
| **Violations (Setup / Hold / MPW)** | `0 / 0 / 0` @ `50 MHz` | `0 / 0 / 0` @ `114.3 MHz` | `0 / 0 / 0` @ `200.0 MHz` | `0 / 0 / 0` @ `216.67 MHz` | **`0 / 0 / 0` @ `216.667 MHz` (`TNS = 0.000 ns`, `+0.022 ns` MPW)** | **`4.33×` live board clock!** |
| **Peak INT8 Throughput** | `2.58 GOPS` | `3.67 GOPS` | `6.40 GOPS` | `6.933 GOPS` | **`6.933 GOPS`** *(live on Tang Primer 25K!)* | **`+169%` GOPS** |
| **Logic (LUT4 + ALU)** | `7,087 (31%)` | `8,179 (36%)` | `5,391 (24%)` | `4,558 (19.8%)` | **`3,951 / 23,040 (17.2% — 3,633 LUT + 318 ALU)`** | **`−44.3%` vs A (`−51.7%` vs C!)** |
| **Registers (FF / Latches)** | `4,462 (19%)` | `6,615 (29%)` | `4,229 (19%)` | `4,451 (19.1%)` | **`3,725 / 23,280 (16.0%, 0 Latches)`** | **`−16.5%` vs A (`−43.7%` vs C!)** |
| **CLS (Logic Slices)** | `~5,900 (51%)` | `~6,900 (60%)` | `4,580 (40%)` | `4,030 (35.0%)` | **`3,492 / 11,520 (30.3%)`** | **`−538` CLS vs E!** |
| **BSRAM (`18 Kb`) / PLLA** | `26 (47%) / 0` | `18 (33%) / 0` | `26 (47%) / 0` | `26 (47%) / 1` | **`26 / 56 (47%, 100% CE/OCE-gated OREG) · 1 / 6 PLLA`** | **`26/26` Board Pins Locked** |
| **DSP Macros (`MULT18` eq.)** | `16 / 28 (58%)` | `12 / 28 (43%)` | `16 / 28 (58%)` | `16 / 28 (58%)` | **`16 / 28 (58%, 100% CE0-gated)`** *(8 `MULTADDALU12X12` + 4 `MULT27X36`)* | **2 MACs/DSP + `CASO→CASI`** |
| **Power — Gowin Default (12.5%)** | `122.0 mW` @ 50M | `99.9 mW` @ 50M | `372.2 mW` @ 200M | `390.8 mW` @ 216.7M | **`386.47 mW`** (`53.5` stat + `333.0` dyn, `38.06 °C` Tj, `17.94 GOPS/W`) | **Unannotated worst-case baseline** |
| **Power — Gowin GPA Peak `6.93G`** | — | — | — | — | **`281.08 mW`** (`53.5` stat + `227.6` dyn, `34.50 °C` Tj, **`24.67 GOPS/W`**) | **`−27.3%` power · `+37.5%` GOPS/W (`30.46` dyn)!** |
| **Power — Gowin GPA Real Mixed SoC** | — | — | — | — | **`81.32 mW`** (`53.5` stat + **`27.84` dyn**, **`27.75 °C` Tj**) | **`−79.0%` total / `−91.6%` dynamic!** |

#### Official Gowin Power Analyzer (GPA) 3-Corner Sign-Off & RTL Clock-Enable Gating Proof (`fpga/power/vcd_activity_report.txt`)
Every single one of the `26 BSRAMs` (`16 DPB` + `10 SDPB`) and `12 DSPs` (`8 MULTADDALU12X12` + `4 MULT27X36`) is 100% `CE`/`OCE`-gated in the post-synthesis `.vg` netlist (`0` stray `VCC` enables), verified cycle-by-cycle over all `474,852` cycles of `tb_soc_full` (`+POWER_PROFILE` + VCD):
- **`4× MULT27X36` PPU DSPs + `264` Egress FFs (`r_pipe_en_d1 = w_pipe_en && w_fsm_busy`):** `99.89% → 1.15%` active (**`−98.85%`** idle switching)
- **`16× DPB` 32 KB BRAM Port B `OCEB` (`r_b_rd_d1`):** `100.00% → 0.06%` active (**`−99.94%`**) · Port A `CEA = 6.82%`, Port B `CEB = 0.08%`
- **`2× SDPB` RV32I Register File `CEB`/`OCE` (`w_rf_rd_ce`/`oce`):** `100.00% → 11.73%` active (**`−88.27%`**) · `CEA = 4.33%`
- **3 Official Gowin GPA Corners (`V1.9.12.04`, `0.90V` Core @ `216.667 MHz`):** `386.47 mW` (Default unannotated) · **`281.08 mW` (`24.67 GOPS/W`, `34.50 °C` Tj)** (`soc_peak_compute.gpa`, full `12.5%` DSP + `100%` Accum) · **`81.32 mW` (`27.84 mW` dyn, `27.75 °C` Tj)** (`soc_workload_vcd.gpa`, real mixed SoC VCD).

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
│   │   ├── systolic_accelerator_top.v       # M12 Top-level AI Accelerator
│   │   ├── core/                            # M1–M5: mac_pe, systolic_array_grid, skew_unit, deskew_unit, accum_bank
│   │   ├── ppu/                             # M6: ppu_vector, PPU_Stage1, PPU_Stage2 (85.7 MHz optimized)
│   │   ├── axi_stream_slave_if/             # M7: axi_stream_slave_if, sync_fifo, bias_collector
│   │   ├── axi_stream_master_if/            # M8: axi_stream_master_if (depth-3 skid FIFO)
│   │   ├── fsm/                             # M9: control_fsm (zero-bubble K-tiling + R17.1 soft_rst)
│   │   ├── axi_lite_slave_if/               # M10: axi_lite_slave_if
│   │   └── accel_reg_file/                  # M11: accel_reg_file
│   ├── spi/                                 # M13–M16: spi_fifo, spi_reg_file, spi_master_core, axi_lite_spi_master
│   └── soc/                                 # Stage 2 & 3 Open-Source PicoRV32 SoC (picorv32, decoder, 32KB BRAM, PIO, DMA, GPIO, trap)
├── firmware/
│   ├── start.S, link.ld, soc_regs.h, main.c # Bare-metal RV32I C firmware (Trap, PIO+IRQ, DMA, Multi-Tile, Dual-SPI, 32x32 CNN, LCD UI)
│   ├── build_fw.ps1                         # RV32I firmware build script (GCC or Zig CC)
│   └── fw_b0..b3.hex, sim_b0..b3.hex        # Pre-built 32 KB byte-lane BRAM images (board & ModelSim)
├── fpga/
│   ├── tang_primer_25k_soc_top.v            # Stage 2/3 Full PicoRV32 RISC-V SoC board top (114.7 MHz Post-PnR)
│   ├── tang_primer_25k_soc.{cst,sdc,gprj}   # Full SoC Tang Primer 25K constraints & Gowin IDE project
│   ├── build_gowin_soc.tcl                  # Area-opt 216.67 MHz live PLLA build (3,951 Logic, 3,725 FF, 0/0/0)
│   ├── run_gowin_gpa_power.tcl              # Official Gowin GPA power runner (Peak 281.1 mW / Real Mixed 81.3 mW)
│   ├── constraints/                         # syn_soc_relaxed.sdc, impl_soc_tight.sdc, pblock_soc.cst
│   ├── scripts/                             # sweep_gowin_soc.ps1, analyze_vcd_power.py
│   ├── power/                               # soc_peak_compute.gpa, soc_workload_vcd.gpa, vcd_activity_report.txt
│   ├── stage15_rom_demo_top.v               # Stage 1.5 live GEMM + 32x32 4-ch Conv2D demo top
│   ├── st7735_lcd_ctrl.v, img32x32_rom.v, font5x7_rom.v
│   └── tang_primer_25k.{cst,sdc,gprj}, build_gowin.tcl
├── model/
│   └── golden_model.py                      # Bit-exact INT8 TFLite/gemmlowp reference & vector generator
├── tb/                                      # 15 SystemVerilog testbenches (incl. tb_soc_full.sv) + chk_common.svh + spi_slave_bfm.sv
├── scripts/
│   ├── run_all_modelsim.ps1                 # Full Windows ModelSim 33-file lint + 15-suite regression runner
│   ├── lint.sh                              # Gate 0 Verilator -Wall lint script
│   └── rtl.f                                # Complete 33-file Stage 1–3 RTL + FPGA filelist
└── docs/
    ├── img/                                 # Hand-authored SVG architecture diagrams & prototype/ hardware photos
    ├── specs/                               # Frozen Stage 1 RTL Specification
    ├── standards/                           # RTL coding & formatting guidelines
    └── review/                              # Design & verification review reports
```

---

**IEEE CASS Student Design Competition — Track 8 (AI-Driven Hardware)** · Team **Spec2Signoff**
License: *TBD by Team Leader*.
