#!/usr/bin/env bash
# Gate 0 Verilator Lint Script -- Track B (SPI Master IP: M13-M16)
set -u

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT" || exit 1

if ! command -v verilator >/dev/null 2>&1; then
    echo "ERROR: verilator not found in PATH" >&2
    exit 2
fi

echo "Verilator version: $(verilator --version)"
FAIL_CNT=0

echo "=== Lint: spi_master_core.v (M13) ==="
if ! verilator --lint-only -Wall rtl/spi/spi_master_core.v; then
    echo "FAIL: rtl/spi/spi_master_core.v"
    FAIL_CNT=$((FAIL_CNT + 1))
else
    echo "PASS: rtl/spi/spi_master_core.v"
fi

echo "=== Lint: axi_lite_spi_master.v (M16 + M10 compat + M13-M15) ==="
if ! verilator --lint-only -Wall --top-module axi_lite_spi_master \
    rtl/spi/spi_fifo.v \
    rtl/spi/spi_reg_file.v \
    rtl/spi/spi_master_core.v \
    tb/sim_compat/axi_lite_slave_if.v \
    rtl/spi/axi_lite_spi_master.v; then
    echo "FAIL: axi_lite_spi_master top"
    FAIL_CNT=$((FAIL_CNT + 1))
else
    echo "PASS: axi_lite_spi_master top"
fi

echo "=== Summary: $FAIL_CNT failing target(s) ==="
exit "$FAIL_CNT"
