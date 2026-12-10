# Verification & Gap Report (M5, M12, Gate 0)

## 1. Checklist Verification Status

| ID | Status | Evidence / File & Lines |
|---|---|---|
| REQ-01 | ✅ Done | `rtl/accel/core/accum_bank.v` (L22–L27) and `rtl/accel/systolic_accelerator_top.v` (L22–L38) declare ANSI parameters directly. |
| REQ-02 | ✅ Done | Both M5 and M12 use single clock (`i_clk`/`clk`) and synchronous active-low reset (`i_rst_n`/`rst_n`). |
| REQ-03 | ✅ Done | `accum_bank.v` (L112–L117) and `systolic_accelerator_top.v` (L156–L170) use lane 0 in LSBs (`k*W +: W`). |
| REQ-04 | ✅ Done | `accum_bank.v` (L92–L106) gates all state on `i_datapath_en`; M12 wires `w_datapath_en` to M1–M6 + M8 and keeps `w_pipe_en` strictly between M8 and M9. |
| REQ-05 | ✅ Done | `accum_bank.v` (L23–L26) matches `N=4`, `ACC_W=32`, `MAX_TILE_ROWS=16`, `ROW_ADDR_W=$clog2(MAX_TILE_ROWS)`. |
| REQ-06 | ⚠️ Spec Name Mismatch (Kept per Owner) | `accum_bank.v` (L29–L47) keeps `i_`/`o_` port prefixes (`i_clk`, `i_rst_n`, `i_datapath_en`, `i_valid_in`, `i_tlast_in`, `i_is_first_k`, `i_is_last_k`, `i_bias_en`, `o_ppu_valid_out`, `o_ppu_tlast_out`, `i_row_idx`, `i_deskew_in`, `i_bias_in`, `o_ppu_data_out`) to match M1–M4, M7–M9, M11 in the repo, differing from `Specs.pdf` Part I M5 (PDF p.14) unprefixed table names (`clk`, `rst_n`, ...). |
| REQ-07 | ✅ Done | `accum_bank.v` L59 (`r_acc_mem [0:MAX_TILE_ROWS-1]`) and L80 (`assign w_mem_rd = r_acc_mem[i_row_idx]`). |
| REQ-08 | ✅ Done | `accum_bank.v` L93–L104. |
| REQ-09 | ✅ Done | `accum_bank.v` L81–L82, L95–L101. |
| REQ-10 | ✅ Done | `accum_bank.v` L93–L94 registers both `o_ppu_valid_out` and `o_ppu_tlast_out`. |
| REQ-11 | ❓ Ambiguous / ⚠️ Hazard | `Specs.pdf` §2.4 (PDF p.10) & Part II R17.1 (PDF p.42) state `soft_rst` clears `accum_bank valid/state`, whereas `Specs.pdf` Part I M5 port table (PDF p.14) omits `soft_rst`. `accum_bank.v` has no `i_soft_rst` port and does not reset `r_acc_mem`. |
| REQ-12..17 | ⚠️ Done (Pending M10) | `rtl/accel/systolic_accelerator_top.v` implements all parameters, top ports, lane packing (E1/R8), `PSUM_TOP_ZERO`, `o_w_last` unconnected (E2), and `u_deskew.LATENCY == u_fsm.META_DEPTH` check. Blocked on missing `axi_lite_slave_if.v` (M10, Member 4). |
| REQ-18 | ⚠️ Partial | `accum_bank.v` and `systolic_accelerator_top.v` have 0 Verilator warnings (with M10 blackbox stub for top); 5 other-member files + missing M10/M13/M16 keep full-repo Gate 0 incomplete. |

## 2. M10 (`axi_lite_slave_if`) Expected Port Contract in `systolic_accelerator_top.v`

Because `axi_lite_slave_if.v` (owned by Member 4) is not yet in the repository, `rtl/accel/systolic_accelerator_top.v` (`u_axil_if`, marked with `// TODO(M10)`) instantiates it using the frozen specification table in `Specs.pdf` Part I Module 10 (PDF p.22):

- **Parameters:** `AXIL_AW` (default `6`), `AXIL_DW` (default `32`)
- **Ports:**
  - Inputs: `clk`, `rst_n`, `s_axil_awaddr [AXIL_AW-1:0]`, `s_axil_awvalid`, `s_axil_wdata [AXIL_DW-1:0]`, `s_axil_wstrb [(AXIL_DW/8)-1:0]`, `s_axil_wvalid`, `s_axil_bready`, `s_axil_araddr [AXIL_AW-1:0]`, `s_axil_arvalid`, `s_axil_rready`, `reg_rd_data [AXIL_DW-1:0]`, `reg_wr_err`, `reg_rd_err`
  - Outputs: `s_axil_awready`, `s_axil_wready`, `s_axil_bresp [1:0]`, `s_axil_bvalid`, `s_axil_arready`, `s_axil_rdata [AXIL_DW-1:0]`, `s_axil_rresp [1:0]`, `s_axil_rvalid`, `reg_wr_en`, `reg_wr_addr [AXIL_AW-1:0]`, `reg_wr_data [AXIL_DW-1:0]`, `reg_wr_strb [(AXIL_DW/8)-1:0]`, `reg_rd_en`, `reg_rd_addr [AXIL_AW-1:0]`
- *Note for Member 4:* If Member 4 uses `i_`/`o_` port prefixes (matching M1–M5, M7–M9, M11) instead of `Specs.pdf` M10's unprefixed names, `u_axil_if` in `systolic_accelerator_top.v` must be updated accordingly when M10 is committed.

## 3. Gate 0 Verilator Lint Status (`verilator --lint-only -Wall`, Verilator 5.020)

| File | Result | Notes |
|---|---|---|
| `rtl/accel/core/accum_bank.v` | ✅ PASS (0 warnings) | Fixed missing EOF newline |
| `rtl/accel/systolic_accelerator_top.v` | ✅ PASS (0 warnings in M12) | Verified with scratch M10 blackbox stub; `.o_w_last` wrapped with `PINCONNECTEMPTY` lint pragma |
| `mac_pe.v`, `systolic_array_grid.v`, `skew_unit.v`, `sync_fifo.v`, `bias_collector.v`, `axi_stream_slave_if.v`, `axi_stream_master_if.v`, `control_fsm.v`, `spi_fifo.v`, `spi_reg_file.v` | ✅ PASS (0 warnings) | — |
| `rtl/accel/core/deskew_unit.v` | ❌ FAIL (1 warning standalone) | `%Warning-UNUSEDPARAM` on `LATENCY` (L44) standalone; resolves when elaborated under M12 |
| `rtl/accel/accel_reg_file/accel_reg_file.v` | ❌ FAIL (2 warnings) | `%Warning-UNUSEDSIGNAL` on `i_reg_wr_strb[3]` (L42) and `i_reg_wr_data[31:21]` (L55) |
| `rtl/accel/ppu/PPU_Stage1.v` | ❌ FAIL (3 warnings) | `%Warning-UNUSEDPARAM` on `N`, `DATA_W`, `SHIFT_W` |
| `rtl/accel/ppu/PPU_Stage2.v` | ❌ FAIL (1 warning) | `%Warning-EOFNEWLINE` at L130 |
| `rtl/accel/ppu/ppu_vector.v` | ❌ FAIL (6 warnings) | `%Warning-UNUSEDSIGNAL` on `valid_stage2[3:1]`, `tlast_stage2[3:1]` + inherited PPU warnings |

## 4. Testbench Coverage Review (Read-Only)

- **`tb/tb_accel_reg_file.sv`:** PASS (0 errors, 1640 ns in QuestaSim 2021.1). Untested: `N != 4`, simultaneous `CTRL[0]`/`CTRL[1]` bits, non-zero `ACTIVE_CYC_CNT` vs `CYCLE_CNT` corner checks.
- **`tb/tb_axi_stream_master_if.sv`:** PASS (0 errors, 48 beats, 2021 ns in QuestaSim 2021.1). Untested: `soft_rst` when `m_axis_tlast` is the stalled beat, `EGRESS_FIFO_D != 3`, `N = 8`.
- **Missing TBs:** No `tb_accum_bank.sv` / smoke test for M5; no `tb_systolic_top.sv`, `chk_common.svh`, or `golden_model.py` yet for M12.

## 5. Prioritized Open Gaps & Unresolved Hazards

1. **[P0] Missing external RTL (`axi_lite_slave_if.v` M10, `spi_master_core.v` M13, `axi_lite_spi_master.v` M16):** Blocks full-repo lint/simulation without stubs.
2. **[P0 Hazard] Mid-run `soft_rst` vs frozen `valid_out=1` in M5/M6 (R17.1):** `control_fsm.v` clears `r_meta_pipe` and drops `o_datapath_en=0` on `i_soft_rst`, while neither `accum_bank.v` nor `ppu_vector.v` has `soft_rst`. Any `valid_out=1` already inside M5 or M6 pipeline registers remains frozen across `i_soft_rst` and will shift into `axi_stream_master_if` on the next run's `ST_PRELOAD_W0`. Also `r_acc_mem` in `accum_bank.v` has no reset.
3. **[P1] `ppu_vector.v` L111 `tlast_out` qualification (Member 4):** `tlast_out = tlast_stage2[0]` omits `valid_out && ...` per `Specs.pdf` R10.3.
4. **[P1] `axi_stream_slave_if.v` L64 `ACT_DEPTH = 2` (Member 2):** `Specs.pdf` M7 specifies depth-1 activation skid.
5. **[P1] Gate 0 lint warnings in 5 other-member files** (`deskew_unit.v`, `accel_reg_file.v`, `PPU_Stage1.v`, `PPU_Stage2.v`, `ppu_vector.v`).
6. **[P2] Missing M5 smoke test & M12 top-level verification collateral.**
