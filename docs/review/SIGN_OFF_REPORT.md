# Final Verification & Silicon Sign-Off Report — Team Spec2Signoff

**Project:** 2D Systolic Array AI Accelerator & Open-Source RISC-V Turbo SoC (IEEE CASS Track 8)  
**Target Silicon:** Sipeed Tang Primer 25K (`GW5A-LV25MG121NES` / `GW5A-25A`, `0.90 V` Core)  
**Tools:** Gowin EDA `V1.9.12.04` · ModelSim / QuestaSim · Python 3 Golden Reference (`model/golden_model.py`) · Zig RV32I CC  
**Sign-Off Revision:** `Rev 2.0` (Stages 1, 1.5, 2, 3 Complete — 0 Errors, 0 Warnings, 0 Timing Violations)

---

## 1. Gate-by-Gate Sign-Off Checklist (Gates 0–6)

| Gate | Requirement | Verification Artifact / Command | Result |
|---|---|---|---|
| **Gate 0** | Clean RTL lint across all accelerator, SPI, SoC, and FPGA modules | `scripts/run_all_modelsim.ps1` (`vlog -lint`) | ✅ **PASS — 35/35 files (`0` errors, `0` warnings)** |
| **Gate 1** | Bit-exact verification against TFLite/gemmlowp Python golden model (`U1–U8`, `S1–S4`, `T1–T7`) | `model/golden_model.py` + `15` SystemVerilog testbenches | ✅ **PASS — 15/15 PASS (`0` mismatches, `10,000` random PPU cross-check)** |
| **Gate 2** | ARM IHI0051 AXI4-Stream protocol stability, `tlast`, and exact `2N-1` latency checks | `tb/chk_common.svh` active in all top & unit suites | ✅ **PASS — `0` protocol violations** |
| **Gate 3** | Parameterized scalability (`N = 4` & `N = 8`) with zero RTL modification | `tb_systolic_top` (`N=4` & `N=8`) + `tb_axi_stream_slave_if` | ✅ **PASS — `0` mismatches for both `N=4` and `N=8`** |
| **Gate 4** | Zero-bubble K-tiling & live hardware utilization counters | `CYCLE_CNT` / `ACTIVE_CYC_CNT` on `32×32` 4-Ch Conv2D | ✅ **PASS — `76%` measured live utilization (`3,072 / 4,048` cyc)** |
| **Gate 5** | Full Stage 2 + Stage 3 Open-Source RV32I SoC executing compiled bare-metal C firmware | `tb/tb_soc_full.sv` (`554,662` cycles) | ✅ **PASS — Trap `R15`, PIO+`IRQ0`, DMA single/multi-tile, Dual SPI+`IRQ1`, 2-Layer CNN (`Conv2D+FC`), `SW1` Sparsity Delta** |
| **Gate 6** | Silicon Timing, Resource, and Power Closure on `GW5A-LV25MG121NES` | `fpga/build_gowin_soc.tcl` + `fpga/build_gowin.tcl` + `fpga/run_gowin_gpa_power.tcl` | ✅ **PASS — `217.253 MHz` / `220.185 MHz` (`0/0/0`), `17.8%` Logic, `24.61 GOPS/W` Peak, `81.58 mW` Mixed** |

---

## 2. Post-PnR Silicon Timing & Resource Closure (`Gowin V1.9.12.04`)

| Metric | Stage 1.5 Hardware Demo (`stage15_rom_demo_top`) | Full Stage 2+3 Turbo SoC (`tang_primer_25k_soc_top`) |
|---|---|---|
| **Clock Constraint** | `50.000 MHz` (`20.000 ns`) | **`216.685 MHz` (`4.615 ns`)** — Live `PLLA` + `DCS` (`50.0M ↔ 216.67M`) + `DCE` |
| **Actual Post-PnR Fmax** | `62.565 MHz` | **`w_clk_soc = 217.253 MHz` (L5)** · **`w_clk_dp = 220.185 MHz` (L6)** |
| **Setup / Hold / MPW Violations** | **`0 / 0 / 0`** (`TNS = 0.000 ns`) | **`0 / 0 / 0`** (`TNS = 0.000 ns`, `14,706` paths, `13,806` endpoints) |
| **Logic (`LUT4 + ALU`)** | `4,172 / 23,040` (`18.1%`) | **`4,098 / 23,040` (`17.8%` — `3,737 LUT + 361 ALU`)** |
| **Registers (`FF` / `Latch`)** | `1,987 / 23,280` (`8.5%`, `0` Latch) | **`3,918 / 23,280` (`16.8%`, `0` Latch)** |
| **CLS (Logic Slices)** | — | **`3,667 / 11,520` (`31.8%`)** |
| **BSRAM (`18 Kb`)** | `15 / 56` (`27%`) | **`26 / 56` (`47%` — `16 DPB` + `10 SDPB`, 100% `CE`/`OCE`-gated)** |
| **DSP Macros (`MULT18` eq.)** | `16 / 28` (`58%`) | **`16 / 28` (`58%` — `8 MULTADDALU12X12` + `4 MULT27X36`)** |
| **Hard Clock Primitives** | `0` | **`1/6` PLLA · `1/8` DCS · `1/40` DCE · `2/8` PRIMARY** |
| **Board I/O Pins** | `26 / 26` Locked (`LVCMOS33`) | **`26 / 26` Locked (`LVCMOS33`)** |

---

## 3. Official Gowin Power Analyzer (GPA) 4-Corner Sign-Off (`0.90 V` Core)

Full cycle-accurate activity breakdown available in [`fpga/power/vcd_activity_report.txt`](../../fpga/power/vcd_activity_report.txt).

| GPA Corner | Static (mW) | Dynamic (mW) | Total (mW) | Junction Temp | Efficiency / Notes |
|---|---:|---:|---:|---:|---|
| 1. Default Unannotated (`12.5%`, `100%` RAM) | `53.48` | `333.68` | `387.15` | `38.09 °C` | `17.91 GOPS/W` (unannotated worst-case) |
| 2. Peak Sustained `6.933 GOPS` (`soc_peak_compute.gpa`) | `53.48` | `228.28` | **`281.75`** | `34.52 °C` | **`24.61 GOPS/W` Total · `30.37 GOPS/W` Dynamic** |
| 3. Real Mixed SoC Workload (`soc_workload_vcd.gpa`) | `53.48` | **`28.11`** | **`81.58`** | `27.76 °C` | **`−91.6%` dynamic power** vs default |
| 4. Eco Standby `50 MHz` + `DCE = 0 Hz` (`soc_eco_standby_50m.gpa`) | `53.48` | `26.97` | **`80.45`** | `27.72 °C` | Conservative at `216.7M` SDC base (**`~72 mW` physical @ `50 MHz`**) |

---

## 4. Open-Source RV32I CPU Benchmark on `GW5A-LV25MG121NES`

To avoid encrypted vendor soft cores while exceeding `200 MHz` on `GW5A-LV25MG121NES` (`Slow 0.873V 0C ES`), we benchmarked four open-source RV32I processors before engineering `rv32i_turbo_core`:

| Open-Source RV32I Core | Standalone Fmax | Resources | Critical-Path Limitation on GW5A-25 ES |
|---|---|---|---|
| `darkriscv` | `84.8 MHz` | `~900 LUT / 2 BSRAM` | Unpipelined `SDPB/DO → IFPC` (`11.8 ns`) |
| `SERV (W=4)` | `132.4 MHz` | `~650 LUT / 1 BSRAM` | Unpipelined `rf_ram/DO → FSM` (`7.55 ns`) |
| `SERV (W=1)` | `156.4 MHz` | `~420 LUT / 1 BSRAM` | Unpipelined `rf_ram/DO → rcnt/RESET` (`6.04 ns`) |
| `PicoRV32` (`TWO_CYCLE_ALU/CMP`) | `164.6 MHz` | `~1,850 LUT / 2 BSRAM` | Architectural ceiling (`cpuregs → alu`) |
| **`rv32i_turbo_core` (Ours, Default)** | **`241.875 MHz` (`0/0` @ `4.2 ns`)** | **`1,224 LUT / 996 FF / 2 BSRAM`** | **`OREG` RF + 16b split-carry + explicit 1-hot FSM (`2` Logic Levels)** |
