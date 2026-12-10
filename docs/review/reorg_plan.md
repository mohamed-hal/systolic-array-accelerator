# File Reorganization & Formatting Plan (Executed Scope)

## 1. File Relocations (Move-Only, Zero Content Edits)

Executed via PowerShell `Move-Item` (ready for `git add -A` to record renames):

| Current Path | New Path | Owner / Status |
|---|---|---|
| `ppu/ppu_vector.v` | `rtl/accel/ppu/ppu_vector.v` | Member 4 — moved untouched |
| `ppu/PPU_Stage1.v` | `rtl/accel/ppu/PPU_Stage1.v` | Member 4 — moved untouched |
| `ppu/PPU_Stage2.v` | `rtl/accel/ppu/PPU_Stage2.v` | Member 4 — moved untouched |
| `rtl/accel/FSM/control_fsm.v` | `rtl/accel/fsm/control_fsm.v` | Member 6 — moved untouched (2-step case rename) |

## 2. Owned Additions & Edits

| Path | Action | Notes |
|---|---|---|
| `rtl/accel/core/accum_bank.v` | Formatted per team standard | Header filled, 75-char dividers, EOF newline (0 logic changes) |
| `rtl/accel/systolic_accelerator_top.v` | Created (M12) | Integrates M1–M11; `TODO(M10)` on missing `axi_lite_slave_if.v` |
| `scripts/rtl.f`, `scripts/lint.sh` | Created (Gate 0) | Point to post-move paths (`rtl/accel/ppu/`, `rtl/accel/fsm/`) |
| `README.md` | Updated §10 | Added post-move repository layout summary |
| `docs/review/*.md` | Created | Phase 1–5 review documentation |

## 3. Post-Move Updates & Changes Blocked by Read-Only Testbenches

- **Post-move updates:** `scripts/rtl.f`, `scripts/lint.sh`, and `README.md` updated for `rtl/accel/ppu/` and `rtl/accel/fsm/`. Existing `tb/` files contain no `` `include `` or hardcoded RTL paths and required zero updates.
- **Changes blocked by read-only testbenches:**
  - Any port/parameter/module rename on `accel_reg_file` (`tb/tb_accel_reg_file.sv`) or `axi_stream_master_if` (`tb/tb_axi_stream_master_if.sv`).
  - Adding missing edge-case coverage or protocol assertions inside existing `tb/*.sv` files.
