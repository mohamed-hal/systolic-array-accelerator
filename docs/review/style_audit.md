# Style Audit Report (Team Standard Only)

Style reference: `docs/standards/verilog_rtl_code_organizer_prompt.md` ONLY.
Precedence for naming conflicts: `Specs.pdf` (functional names/ports) > TB-LOCKED names > team style standard.

## 1. Owned Files Compliance (After Phase 5 Formatting)

| File | 1 Layout | 2 Header | 3 Dir | 4 ANSI/Align | 5 PortOrd | 6 Naming | 7 DeclGrp | 8 NamedPort | 9 Indent/Len/Div | 10 Lit/Cmt | 11 Hazards |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `rtl/accel/core/accum_bank.v` | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ *(kept `i_`/`o_`)* | ✅ | — | ✅ | ✅ | ⚠️ `r_acc_mem` no rst |
| `rtl/accel/systolic_accelerator_top.v` | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ *(SPEC-FIXED top)* | ✅ | ✅ | ✅ | ✅ | ✅ |

- **`accum_bank.v` changes:** Filled `Project` and `Created` (`2026-12-01` from `git log` `55c2ab3`) and `Author` (`Mohamed Hal - Member 3`); moved Design Notes cleanly into continuous/always header comments; added Section 4 (`Parameters & Localparams`) and Section 9 (`endmodule & Nettype Restore`) banners; normalized all section dividers to the 75-char divider from the standard; added EOF newline. Zero changes to `always` count (1), `assign` count (3 top-level + 1 inside `gen_lane`), instances (0), logic, or reset behavior.
- **`systolic_accelerator_top.v`:** Authored from scratch in full 9-section compliance, 4-space indent, 0 tabs, max line length ≤100 chars, aligned columns, named port connections, and `/* verilator lint_off PINCONNECTEMPTY */` around `.o_w_last (/* unconnected */)`.

## 2. Locked Identifiers Lists

### SPEC-FIXED (Keep)
- `systolic_accelerator_top` top-level module name, parameters (`N`, `DATA_W`, `ACC_W`, `MAX_TILE_ROWS`, `ROW_ADDR_W`, `ROW_CNT_W`, `TK_W`, `TM_W`, `TP_W`, `M0_W`, `SHIFT_W`, `EGRESS_FIFO_D`, `AXIL_AW`, `AXIL_DW`, `USE_OP_ISOL`), and unprefixed ports (`clk`, `rst_n`, `s_axil_*`, `s_axis_act_*`, `s_axis_w_*`, `m_axis_out_*`, `done_irq`, `busy_flag`).
- `axi_lite_slave_if` (M10) frozen spec port names used in `u_axil_if` (`clk`, `rst_n`, `s_axil_*`, `reg_wr_*`, `reg_rd_*`).
- `ppu_vector` (M6) unprefixed port names (`clk`, `rst_n`, `datapath_en`, `valid_in`, `tlast_in`, `din_vec`, `act_mode`, `out_zp`, `quant_m0`, `quant_shift`, `valid_out`, `tlast_out`, `dout_vec`), `deskew_unit.LATENCY`, `control_fsm.META_DEPTH`, `spi_fifo` ports, and `spi_reg_file` ports.

### TB-LOCKED (Keep — Referenced by Read-Only Testbenches)
- From `tb/tb_accel_reg_file.sv`: `accel_reg_file` module name, 11 parameters (`N`, `AXIL_AW`, `AXIL_DW`, `DATA_W`, `TK_W`, `TM_W`, `TP_W`, `MAX_TILE_ROWS`, `ROW_CNT_W`, `M0_W`, `SHIFT_W`), and all 29 `i_`/`o_` ports (`i_clk` .. `o_done_irq`).
- From `tb/tb_axi_stream_master_if.sv`: `axi_stream_master_if` module name, 3 parameters (`N`, `DATA_W`, `EGRESS_FIFO_D`), and all 14 `i_`/`o_` ports (`i_clk` .. `o_m_axis_tdata`).

## 3. Observations for Other Module Owners (Hazards Only — Untouched)

1. `rtl/accel/ppu/PPU_Stage1.v` & `rtl/accel/ppu/PPU_Stage2.v` & `rtl/accel/ppu/ppu_vector.v` (Member 4): Verilator lint fails (`UNUSEDPARAM`, `EOFNEWLINE`, `UNUSEDSIGNAL`, missing `timescale`); width mismatches with unsized `0`/`1` and 32b×17b->48b in PPU stages; `ppu_vector.v` L111 `tlast_out` omits `valid_out` gating (R10.3).
2. `rtl/accel/accel_reg_file/accel_reg_file.v` (Member 5): Verilator lint fails (`UNUSEDSIGNAL` on `i_reg_wr_strb[3]` and `i_reg_wr_data[31:21]`); line 257 is 102 chars.
3. `rtl/accel/core/deskew_unit.v` (Member 1/2): Verilator lint fails standalone (`UNUSEDPARAM` on `LATENCY` L44).
4. `rtl/accel/axi_stream_slave_if/axi_stream_slave_if.v` (Member 2): `ACT_DEPTH = 2` (L64) vs spec depth 1.
5. `rtl/accel/fsm/control_fsm.v` (Member 6): Immediate `ST_IDLE` / `o_datapath_en=0` on `i_soft_rst` does not drain frozen `valid_out=1` beats in M5/M6 or wait for M8 deferred output handshake (R17.1).
