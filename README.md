# Spec2Signoff — 2D Systolic Array AI Accelerator & SPI Master IP

![Verilog](https://img.shields.io/badge/RTL-Verilog-blue)
![FPGA](https://img.shields.io/badge/FPGA-Tang%20Primer%2025K%20(GW5A--LV25)-orange)
![Precision](https://img.shields.io/badge/INT8%C3%97INT8%E2%86%92INT32-requantized%20to%20INT8-green)
![Spec](https://img.shields.io/badge/Spec-v1.2%20(v1.1%20freeze%20%2B%20errata)-lightgrey)
![Track](https://img.shields.io/badge/IEEE%20CASS-Track%208-purple)

A weight-stationary **N × N systolic-array INT8 accelerator** (N = 4 on board, N = 8 in simulation) and a reusable **AXI4-Lite SPI Master** (Modes 0–3), built by Team **Spec2Signoff** (10 engineers: 8 RTL + 2 DV) for the IEEE CASS Student Design Competition, Track 8.

> **Rule of precedence.** The specification has two parts: Part I (frozen v1.1 body) and Part II (Errata **E1–E3** + Rules **R1–R19**). **If they conflict, Part II governs.** Verilog fragments in Part I are historical only — write RTL from the rules, never from the fragments.

---

## 1. System at a glance

![System overview](docs/img/01_system_overview.svg)

| | |
|---|---|
| **Compute** | INT8 × INT8 → INT32 MAC, shadow-weight PEs, zero bubbles between K-tiles |
| **Tiling** | `Mtile × N` output tiles, `TK = ⌈K/N⌉` K-tiles accumulated in INT32, `TM × TP` tiles per single Start |
| **Post-processing** | Bypass / ReLU / LeakyReLU → × M0 (16b, zero-extended) → Round-Half-Up shift → + out_zp → clamp [−128, 127] |
| **Interfaces** | AXI4-Stream in (activations, weights + bias), AXI4-Stream out, AXI4-Lite control |
| **Lossless stall** | one enable, `datapath_en = pipe_en && advance`; `pipe_en` never leaves control_fsm / Egress |
| **Latency** | skew + grid + deskew = 2N−1 · + accum = 2N · + PPU = 2N+2 active cycles (first `tvalid` at 2N+3) |
| **Target** | Tang Primer 25K, 50 MHz, 28 DSP18 (24 estimated for N = 4 → DSP is the binding resource) |

### Deliverables by stage

| Stage | Scope | Status |
|---|---|---|
| **1** | 16 RTL modules, bit-exact Python golden model, ModelSim unit + top tests, lint/coverage (Gates 0–5, 7) | ☐ |
| **1.5** | Gowin synthesis → P&R → bitstream → board demo, in parallel with Stage 1 (Gate 6) | ☐ |
| **2** | PicoRV32 SoC integration, dual SPI (TF Card + LCD) — **deferred** | — |

---

## 2. Architecture

### 2.1 Systolic grid, skew and deskew

![Systolic grid](docs/img/02_systolic_grid.svg)

- Activations flow **west → east**, partial sums **north → south**, weights are **stationary** (`w_active`) with a one-deep `w_shadow` for the next K-tile.
- `act_skew` delays lane *r* by *r* active cycles. The 10-bit lane carries `{load_w, swap_w, act[7:0]}` so control pulses stay in lockstep with data (E1/R8: `act_vec[r]` = bits `[(r+1)*DATA_W−1 : r*DATA_W]`).
- `w_skew` delays column *c* by *c* cycles so `Wnext[r][c]` reaches PE[r][c] at exactly `t = r + c`.
- `deskew_unit` delays column *c* by `N−1−c` cycles, so a full row reaches `accum_bank` on the same cycle.

### 2.2 K-tiling schedule

![K-tiling schedule](docs/img/04_k_tiling_schedule.svg)

- Loop order is **j (outer) → i (inner) → k (innermost)** (R18), so all `i` tiles of one `j` reuse the same weight set and `acc_mem` never holds more than `Mtile` rows (depth = `MAX_TILE_ROWS`, independent of TK).
- **Lead invariant:** `s_axis_w` leads `s_axis_act` by exactly one K-tile. Lead 0 stalls via `need_w_preload`; lead ≥ 2 cannot be buffered.
- With `bias_en = 1` the producer sends 4 beats with `tuser = 1` per output tile; with `bias_en = 0` the packet is omitted and `ST_LOAD_BIAS` is skipped.
- Per-tile fixed overhead: **4 + N + (2N + 2)** cycles.

### 2.3 Control FSM

![Control FSM](docs/img/03_control_fsm.svg)

| Rule | What it pins down |
|---|---|
| R1 | `datapath_en` = `pipe_en` ∧ per-state advance; everything in M1–M6 + meta pipe holds on 0 |
| R2 / R3 | Activation / weight pop strobes (`LOAD_BIAS` pop is **not** gated by `datapath_en`, else deadlock) |
| R4 / R5 | `load_w_ctrl` / `swap_w_ctrl` one-cycle N-bit pulses at `row_cnt == 0` |
| R9 / R10 | Metadata word `{valid, first_k, last_k, row_idx, tlast_meta}`, depth 2N−1; `tlast` is counter-derived, never taken from `s_axis_*_tlast` |
| R17 / R19 | Reset/clear scopes; `row_cnt` / `k_cnt` advance only in COMPUTE |

### 2.4 Egress flow control (Module 8)

Depth-3 skid FIFO, `pipe_en <= (next_occ <= 1)` registered, FIFO pop never gated by `pipe_en` / `datapath_en`:

| occ | free | tvalid | next `pipe_en` | state |
|---|---|---|---|---|
| 0 | 3 | 0 | 1 | empty |
| 1 | 2 | 1 | 1 | full-rate streaming |
| 2 | 1 | 1 | 0 | threshold: last slot reserved for the in-flight beat |
| 3 | 0 | 1 | 0 | full, zero overflow possible |

---

## 3. Register maps

### Accelerator (`0x00–0x1C`, AXI4-Lite, SLVERR on invalid access)

| Offset | Name | Acc | Fields |
|---|---|---|---|
| 0x00 | CTRL | W | [0] start · [1] soft_rst · [2] done_clear (write-1-to-pulse) |
| 0x04 | STATUS | R | [0] busy · [1] done (sticky level, drives `done_irq`) · [2] stall_flag · [3] tile_done (clr on read) |
| 0x08 | TILE_CFG | R/W | [7:0] cfg_tk (1–255) · [15:8] cfg_m_rows (N–16) |
| 0x0C | PPU_CFG | R/W | [1:0] act_mode · [2] bias_en · [15:8] out_zp |
| 0x10 | QUANT_CFG | R/W | [15:0] quant_m0 · [20:16] quant_shift |
| 0x14 | CYCLE_CNT | R | cycles from start to last `m_axis_tlast` handshake |
| 0x18 | ACTIVE_CYC_CNT | R | `datapath_en && ST_COMPUTE` cycles |
| 0x1C | TILE_CNT | R/W | [7:0] cfg_tp · [15:8] cfg_tm |

Configuration is locked while `busy`, and retained across `start_pulse` and `soft_rst`.

### SPI master (`0x00–0x10`)

| Offset | Name | Acc | Notes |
|---|---|---|---|
| 0x00 | SPI_CTRL | R/W | cs_n, aux_dc, aux_rst_n, cpol, cpha, sample_delay[1:0], spi_irq_en |
| 0x04 | SPI_STATUS | R | rx_valid, tx_empty, rx_overrun (clr on read), tx_full, busy |
| 0x08 | SPI_CLK_DIV | R/W | 1–65535 (reset 124); `fSCLK = fclk / (2·(clk_div+1))`; 0 → SLVERR |
| 0x0C | SPI_TX_DATA | W | push to depth-8 TX FIFO; SLVERR if full |
| 0x10 | SPI_RX_DATA | R | pop RX FIFO; SLVERR if empty |

Recommended `clk_div` @ 50 MHz: **124** (200 kHz, SD init) · **4** (5 MHz, normal) · 2 (8.33 MHz, LCD bursts).

---

## 4. SPI Master IP (Modules 13–16)

![SPI master](docs/img/06_spi_master.svg)

`spi_cs_n` stays under software control (TF Card needs > 74 wake-up clocks and 512-byte block reads). The TX auto-feed lives only inside M16, and the launch interlock `~tx_start` is mandatory (R12) or a byte is lost. Edge rules (R11): MISO is sampled on the rising edge when `CPOL == CPHA`, on the falling edge otherwise; MOSI changes on the other edge; in CPHA = 1 the MSB is pre-driven and not shifted on the first edge.

---

## 5. Stage 2 — SoC contract (deferred)

![SoC](docs/img/05_soc_stage2.svg)

| Region | Base | Slave |
|---|---|---|
| Trap | `0x0000_0000` | `soc_axil_default_slave` (SLVERR, never hangs) |
| Accelerator | `0x4000_0000` | `systolic_accelerator_top` |
| SPI Master | `0x4001_0000` | `axi_lite_spi_master` |
| Stream PIO | `0x4002_0000` | `soc_stream_pio` |
| Spare | `0x4003_0000` | default slave (Stage 3 DMA) |
| ITCM/DTCM | `0x8000_0000` | `soc_bram_axil` (32 KB) |

Mandatory CPU overrides: `PROGADDR_RESET = 0x8000_0000`, `PROGADDR_IRQ = 0x8000_0020`. IRQs are level-only: `irq[0] = done_irq`, `irq[1] = spi_irq` (never `tx_empty`).

---

## 6. Verification and sign-off

| Suite | Scope |
|---|---|
| U1–U8 | mac_pe, grid, skew/deskew, accum_bank, ppu_vector, axi_stream_slave_if, tb_egress, axi_lite_slave_if, control_fsm |
| S1–S4 | SPI Modes 0–3, clk_div clamp, FIFOs, rx_overrun, manual cs_n, aux pins |
| T1 | 4×4×4 (TK = 1): 2N−1 lockstep, bias on/off |
| T2 | 4×16×4 (TK = 4): K-accumulation, single bias, zero-bubble swap |
| T3 | 12×16×8: TM × TP sequencing, Mtile > N |
| T4 | 7×11×5: zero-padding |
| T5 | 8×16×8: random backpressure on all three streams + mid-stream `soft_rst` |
| T6 | 8×8×8: saturation, ties, ReLU/Leaky, out_zp |
| T7 | back-to-back layers without reset |

| Gate | Topic | Owner | Status |
|---|---|---|---|
| 0 | `verilator --lint-only -Wall`, zero new warnings | every RTL owner | ☐ |
| 1 | 100 % bit-exact: U1–U8, S1–S4, T1–T7 | M9, M10 | ☐ |
| 2 | Protocol checks in `chk_common.svh` (AXIS stability, tlast vs counters, LATENCY == META_DEPTH) | M9, M10 | ☐ |
| 3 | N = 4 and N = 8 without touching RTL | M10 | ☐ |
| 4 | Zero-bubble waveform on T2 + utilization report | M3, M10 | ☐ |
| 5 | Repo freeze, tag `v1.1-stage1-signoff` | Team Leader | ☐ |
| 6 | Gowin synthesis/P&R, WNS ≥ 0 at 50 MHz, bitstream demo | M1 | ☐ |
| 7 | ≥ 90 % coverage + seeded regression (e.g. 40/40 PASS) | M10 | ☐ |
| 8 | Report, slides, demo script | Team Leader + M10 | ☐ |

**Pre-handoff entry criteria** (before any RTL goes to DV): (1) Gate 0 lint clean, (2) a ~50-line standalone smoke test of reset defaults and basic handshakes, independent of `golden_model.py`.

---

## 7. Quick start (targets provided by the Makefile)

```bash
make lint                 # Gate 0, all 16 modules
make smoke M=control_fsm  # pre-handoff smoke test
make unit TB=tb_egress    # one unit testbench
make vectors N=4          # golden model -> vectors/N4 (use N=8 for 64-bit streams)
make top T=T2             # top-level test case
make spi                  # S1–S4
make regress SEEDS=40     # Gate 7 runner
make cov                  # coverage report
```

---

## 8. Team and ownership

| # | Role | Files |
|---|---|---|
| 1 | Systolic core + Gate 6 | `mac_pe`, `systolic_array_grid`, `fpga/*` |
| 2 | Ingress + skew | `skew_unit`, `deskew_unit`, `axi_stream_slave_if` |
| 3 | K-tiling + top | `accum_bank`, `systolic_accelerator_top`, Day-1 skeletons |
| 4 | PPU + AXI-Lite | `ppu_vector`, `axi_lite_slave_if` (critical path, Day 4) |
| 5 | Egress + regs | `axi_stream_master_if`, `accel_reg_file` |
| 6 | Control FSM | `control_fsm` |
| 7 | SPI FIFOs/regs/top | `spi_fifo`, `spi_reg_file`, `axi_lite_spi_master`, `spi_slave_bfm` |
| 8 | SPI core | `spi_master_core`, `tb_spi_master` |
| 9 | DV 1 | `golden_model.py`, `chk_common.svh`, U1–U5 |
| 10 | DV 2 | U6–U8, top TB, regression runner |

Ownership is enforced through `CODEOWNERS`. Branches are `feat/m09-control-fsm` style, `main` is protected, and every PR needs lint + smoke test + one reviewer. Any port or Part II change needs a PR with owner and Team Leader approval.

---

## 9. Open clarifications (resolve on Day 1, log in `docs/clarifications.md`)

1. **PRELOAD_W0 counter.** R4 requires a one-cycle `load_w_ctrl` at `row_cnt == 0` in `ST_PRELOAD_W0`, but R19 freezes `row_cnt` there. Add a dedicated `preload_cnt` (0..N−1) so the pulse fires once and the FSM knows when N weight rows were popped.
2. **Rule count.** The cover page says R1–R19, Part 3 says R1–R18. R19 exists and is normative.
3. **§6.3 throughput example.** It uses 148 cycles of array time; the Gate 4 overhead formula (4 + N + 2N+2 per tile) suggests re-checking the number against `golden_model.py`.
4. **Team size cap.** Confirm in writing with the organiser (CASS allows 3–10, SSCS Egypt announcements cite 1–4).

---

## 10. Repository layout & credits

- Accelerator RTL: `rtl/accel/` (`systolic_accelerator_top.v`, `core/`, `ppu/`, `fsm/`, `axi_stream_slave_if/`, `axi_stream_master_if/`, `accel_reg_file/`)
- SPI Master RTL: `rtl/spi/`
- Testbenches: `tb/`
- Lint / scripts: `scripts/` (`lint.sh`, `rtl.f`)
- Specs, standards & review reports: `docs/specs/`, `docs/standards/`, `docs/review/`

IEEE CASS Student Design Competition, Track 8. Sources: Specification v1.2 (`docs/specs/`). Diagrams in `docs/img/` are hand-authored SVG and render natively on GitHub.

License: _TBD by Team Leader_.
