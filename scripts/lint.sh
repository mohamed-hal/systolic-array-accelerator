#!/usr/bin/env bash
# Gate 0 Verilator Lint Script (All 20 RTL Modules + Stage 1.5 FPGA Top)
# Usage: bash scripts/lint.sh
set -u

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT" || exit 1

if ! command -v verilator >/dev/null 2>&1; then
    echo "ERROR: verilator not found in PATH" >&2
    exit 2
fi

echo "Verilator version: $(verilator --version)"
FAIL_CNT=0

INC_FLAGS=(
    -y rtl/accel
    -y rtl/accel/core
    -y rtl/accel/fsm
    -y rtl/accel/ppu
    -y rtl/accel/axi_stream_slave_if
    -y rtl/accel/axi_stream_master_if
    -y rtl/accel/axi_lite_slave_if
    -y rtl/accel/accel_reg_file
    -y rtl/spi
    -y fpga
)

MODULES=(
    "rtl/accel/core/mac_pe.v"
    "rtl/accel/core/systolic_array_grid.v"
    "rtl/accel/core/skew_unit.v"
    "rtl/accel/core/deskew_unit.v"
    "rtl/accel/core/accum_bank.v"
    "rtl/accel/ppu/PPU_Stage1.v"
    "rtl/accel/ppu/PPU_Stage2.v"
    "rtl/accel/ppu/ppu_vector.v"
    "rtl/accel/axi_stream_slave_if/sync_fifo.v"
    "rtl/accel/axi_stream_slave_if/bias_collector.v"
    "rtl/accel/axi_stream_slave_if/axi_stream_slave_if.v"
    "rtl/accel/axi_stream_master_if/axi_stream_master_if.v"
    "rtl/accel/fsm/control_fsm.v"
    "rtl/accel/axi_lite_slave_if/axi_lite_slave_if.v"
    "rtl/accel/accel_reg_file/accel_reg_file.v"
    "rtl/spi/spi_fifo.v"
    "rtl/spi/spi_reg_file.v"
    "rtl/spi/spi_master_core.v"
)

echo "=== Gate 0: Per-Module Verilator Lint (-Wall) ==="
for mod in "${MODULES[@]}"; do
    echo "--- $mod ---"
    if ! verilator --lint-only -Wall "${INC_FLAGS[@]}" "$mod"; then
        echo "FAIL: $mod"
        FAIL_CNT=$((FAIL_CNT + 1))
    else
        echo "PASS: $mod"
    fi
done

echo "=== Gate 0: Top-Level Lints ==="
for top in \
    "systolic_accelerator_top:rtl/accel/systolic_accelerator_top.v" \
    "axi_lite_spi_master:rtl/spi/axi_lite_spi_master.v" \
    "stage15_rom_demo_top:fpga/stage15_rom_demo_top.v"; do
    top_mod="${top%%:*}"
    top_file="${top##*:}"
    echo "--- $top_mod ($top_file) ---"
    if ! verilator --lint-only -Wall --top-module "$top_mod" "${INC_FLAGS[@]}" "$top_file"; then
        echo "FAIL: $top_mod"
        FAIL_CNT=$((FAIL_CNT + 1))
    else
        echo "PASS: $top_mod"
    fi
done

echo "=== Summary: $FAIL_CNT failing target(s) ==="
exit "$FAIL_CNT"
