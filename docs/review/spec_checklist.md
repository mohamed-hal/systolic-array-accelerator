# Spec Requirements Checklist (M5, M12, Gate 0)

Source of truth: `docs/specs/Accelerator_Specs.pdf` (Consolidated Specification v1.2 — Part I frozen v1.1 body pp. 3–37; Part II Errata E1–E3 & Normative Rules R1–R19 pp. 38–43). Citations give PDF page and document section.

| ID | PDF Page / Section | Scope | Requirement Summary |
|---|---|---|---|
| **REQ-01** | p.6 (§1.3), p.8 (§2.2 Table 1) | M5, M12 | Declare required subset of frozen parameters directly in ANSI `#(parameter ...)` header; no global header file. |
| **REQ-02** | p.7 (§2.1), p.39 (R1) | M5, M12 | Single clock domain (`clk`) and active-low synchronous reset (`rst_n`) everywhere. |
| **REQ-03** | p.7 (§2.1) | M5, M12 | All activations, weights, partial sums, biases, and `out_zp` are 2's complement signed; lane `k` occupies `[(k+1)*W-1 : k*W]` (lane 0 in LSBs). |
| **REQ-04** | p.7 (§2.1), p.39 (R1), p.40 (R6) | M5, M12 | Single advance enable `datapath_en` broadcast to M1–M6 (+ M8 push); hold exact state when `0`. `pipe_en` is strictly internal between M8 and M9 and never exposed on M12. |
| **REQ-05** | p.8 (Table 1), p.14 (M5) | M5 | `accum_bank` parameters: `N=4`, `ACC_W=32`, `MAX_TILE_ROWS=16`, `ROW_ADDR_W=$clog2(MAX_TILE_ROWS)`. |
| **REQ-06** | p.14 (M5) | M5 | `accum_bank` ports: `clk`, `rst_n`, `datapath_en`, `valid_in`, `tlast_in`, `row_idx [ROW_ADDR_W-1:0]`, `is_first_k`, `is_last_k`, `bias_en`, `deskew_in [N*ACC_W-1:0]`, `bias_in [N*ACC_W-1:0]`, `ppu_valid_out`, `ppu_tlast_out`, `ppu_data_out [N*ACC_W-1:0]`. |
| **REQ-07** | p.9 (§2.3), p.14 (M5) | M5 | `acc_mem` depth is `MAX_TILE_ROWS` (independent of $T_K$) with combinational read (no read output register) so `base + deskew_in` resolves in the same active cycle (preserving $2N-1$ alignment). |
| **REQ-08** | p.14 (M5) | M5 | When `datapath_en && !valid_in`: `acc_mem` holds unchanged; `ppu_valid_out <= 0`, `ppu_tlast_out <= 0`. |
| **REQ-09** | p.9 (§2.3), p.14 (M5) | M5 | 4-mode K-tiling on `datapath_en && valid_in`: (1) `first=1,last=0`: write `(bias_en ? bias_in : 0) + deskew_in`, `ppu_valid_out<=0`; (2) `first=0,last=0`: write `acc_mem[row_idx] + deskew_in`, `ppu_valid_out<=0`; (3) `first=0,last=1`: output `ppu_data_out <= acc_mem[row_idx] + deskew_in`, `ppu_valid_out<=1`, `ppu_tlast_out<=tlast_in`; (4) `first=1,last=1` ($T_K=1$): output `(bias_en ? bias_in : 0) + deskew_in`, `ppu_valid_out<=1`, `ppu_tlast_out<=tlast_in`. |
| **REQ-10** | p.14 (M5), p.40 (R10.2) | M5 | Register `ppu_valid_out <= valid_in && is_last_k` and `ppu_tlast_out <= valid_in && is_last_k && tlast_in` together (not combinationally). |
| **REQ-11** | p.10 (§2.4), p.42 (R17.1) | M5, M12 | Clear scope: `soft_rst` clears FSM state, `accum_bank` valid/state, all counters, all FIFOs, and `STATUS` (while retaining config regs and deferring FIFO clear on stalled `m_axis_tvalid`). *(Note: M5 port table on p.14 omits `soft_rst`.)* |
| **REQ-12** | p.8 (Table 1), p.24 (M12) | M12 | `systolic_accelerator_top` exports all Accelerator parameters from Table 1 (`N`, `DATA_W`, `ACC_W`, `MAX_TILE_ROWS`, `ROW_ADDR_W`, `ROW_CNT_W`, `TK_W`, `TM_W`, `TP_W`, `M0_W`, `SHIFT_W`, `EGRESS_FIFO_D`, `AXIL_AW`, `AXIL_DW`, `USE_OP_ISOL`). |
| **REQ-13** | p.24 (M12), p.33–35 (§6) | M12 | `systolic_accelerator_top` ports: `clk`, `rst_n`, `s_axil_*` (6b addr / 32b data), `s_axis_act_*` (`tdata`, `tvalid`, `tready`, `tlast`), `s_axis_w_*` (`tdata`, `tuser`, `tvalid`, `tready`, `tlast`), `m_axis_out_*` (`tdata`, `tvalid`, `tready`, `tlast`), `done_irq` (`STATUS[1]`), `busy_flag` (`STATUS[0]`). |
| **REQ-14** | p.24 (M12) | M12 | Wire Modules 1–11 completely; tie `systolic_array_grid` `psum_top_vec` to `0`. |
| **REQ-15** | p.16 (M7), p.24 (M12), p.38 (E1), p.40 (R8) | M12 | Lane packing for `r = 0..N-1`: `act_skew_din` lane `r` is `{load_w_ctrl[r], swap_w_ctrl[r], act_vec[(r+1)*DATA_W-1 : r*DATA_W]}` (`LANE_W = DATA_W + 2` for `act_skew` only); `w_skew.din_vec = w_vec` directly (`LANE_W = DATA_W`). Unpack `act_skew.dout_vec` to `load_w_vec`, `swap_w_vec`, `act_in_vec`. |
| **REQ-16** | p.6 (§1.3), p.13 (M4), p.24 (M12), p.31 (Gate 2) | M12 | Compile/elaboration/simulation check verifying `u_deskew.LATENCY == u_fsm.META_DEPTH` (`2*N - 1`). |
| **REQ-17** | p.38 (E2), p.40 (R10.4) | M12 | `s_axis_w_tlast` is ignored by FSM; `s_axis_act_tlast` never enters egress (`m_axis_out_tlast` derives strictly from counter-driven `control_fsm` -> `accum_bank` -> `ppu_vector` -> M8). |
| **REQ-18** | p.5–6 (§1.2–1.3), p.31 (Gate 0) | Gate 0 | Coordinate `verilator --lint-only -Wall` across all 16 RTL modules with zero new warnings above baseline; required alongside ~50-line smoke test before DV handoff. |
