# ============================================================================
# Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
# Script       : scripts/run_all_modelsim.ps1
# Description  : One-click Windows PowerShell full regression runner:
#                1) Regenerates golden vectors (model/golden_model.py)
#                2) Compiles and lints all 33 RTL/FPGA/SoC Verilog files (vlog -lint)
#                3) Runs all 11 unit & SPI testbenches
#                4) Runs tb_systolic_top for BOTH N=4 and N=8 (T1-T7)
#                5) Runs tb_stage15_rom_demo & tb_soc_full (PicoRV32 Stage 2/3 SoC)
# Usage        : powershell -ExecutionPolicy Bypass -File scripts/run_all_modelsim.ps1
# ============================================================================
$ErrorActionPreference = "Stop"

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$WorkDir  = Join-Path $env:TEMP "systolic_accel_modelsim_work"
$VecDir   = ($RepoRoot -replace '\\', '/') + "/model/vectors"

if (Test-Path $WorkDir) {
    Remove-Item -Recurse -Force $WorkDir
}
New-Item -ItemType Directory -Path $WorkDir | Out-Null

Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "  1) Running Python Golden Model & Vector Generation" -ForegroundColor Cyan
Write-Host "====================================================================" -ForegroundColor Cyan
Push-Location $RepoRoot
python model/golden_model.py
if ($LASTEXITCODE -ne 0) { Pop-Location; exit $LASTEXITCODE }
Pop-Location

Write-Host ""
Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "  2) Compiling & Linting All 35 RTL/FPGA/SoC Modules (vlog -lint)" -ForegroundColor Cyan
Write-Host "====================================================================" -ForegroundColor Cyan
Push-Location $WorkDir
vlib work | Out-Null

$RtlFiles = @(
    "rtl/accel/core/mac_pe.v",
    "rtl/accel/core/systolic_array_grid.v",
    "rtl/accel/core/skew_unit.v",
    "rtl/accel/core/deskew_unit.v",
    "rtl/accel/core/accum_bank.v",
    "rtl/accel/ppu/PPU_Stage1.v",
    "rtl/accel/ppu/PPU_Stage2.v",
    "rtl/accel/ppu/ppu_vector.v",
    "rtl/accel/axi_stream_slave_if/sync_fifo.v",
    "rtl/accel/axi_stream_slave_if/bias_collector.v",
    "rtl/accel/axi_stream_slave_if/axi_stream_slave_if.v",
    "rtl/accel/axi_stream_master_if/axi_stream_master_if.v",
    "rtl/accel/fsm/control_fsm.v",
    "rtl/accel/axi_lite_slave_if/axi_lite_slave_if.v",
    "rtl/accel/accel_reg_file/accel_reg_file.v",
    "rtl/accel/systolic_accelerator_top.v",
    "rtl/spi/spi_fifo.v",
    "rtl/spi/spi_reg_file.v",
    "rtl/spi/spi_master_core.v",
    "rtl/spi/axi_lite_spi_master.v",
    "fpga/font5x7_rom.v",
    "fpga/img32x32_rom.v",
    "fpga/st7735_lcd_ctrl.v",
    "fpga/stage15_rom_demo_top.v",
    "rtl/soc/rv32i_turbo_core.v",
    "rtl/soc/soc_rst_sync.v",
    "rtl/soc/soc_axil_default_slave.v",
    "rtl/soc/soc_bram_axil.v",
    "rtl/soc/soc_stream_pio.v",
    "rtl/soc/soc_stream_dma.v",
    "rtl/soc/soc_gpio_axil.v",
    "rtl/soc/soc_axil_decoder.v",
    "rtl/soc/soc_top.v",
    "fpga/soc_pll_gw5a.v",
    "fpga/tang_primer_25k_soc_top.v"
)

# Compile third-party open-source PicoRV32 (ISC License)
$picoOut = & vlog -quiet -work work (Join-Path $RepoRoot "rtl/soc/picorv32.v") 2>&1
if ($LASTEXITCODE -ne 0) {
    $picoOut | ForEach-Object { Write-Host $_ }
    Write-Host "[FAIL] Compile failed on rtl/soc/picorv32.v" -ForegroundColor Red
    Pop-Location
    exit $LASTEXITCODE
}

foreach ($f in $RtlFiles) {
    $fullPath = Join-Path $RepoRoot $f
    $out = & vlog -lint "+define+SIMULATION" -work work $fullPath 2>&1
    if ($LASTEXITCODE -ne 0) {
        $out | ForEach-Object { Write-Host $_ }
        Write-Host "[FAIL] vlog -lint failed on $f" -ForegroundColor Red
        Pop-Location
        exit $LASTEXITCODE
    }
    $warnMatch = $out | Select-String -Pattern "Warnings:\s*([1-9][0-9]*)"
    if ($warnMatch) {
        $out | ForEach-Object { Write-Host $_ }
        Write-Host "[FAIL] vlog -lint warnings on $f" -ForegroundColor Red
        Pop-Location
        exit 1
    }
}
Write-Host "[PASS] All $($RtlFiles.Count) RTL/FPGA Verilog files compiled cleanly (0 errors, 0 warnings)." -ForegroundColor Green

Write-Host ""
Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "  3) Compiling All Testbenches & BFMs" -ForegroundColor Cyan
Write-Host "====================================================================" -ForegroundColor Cyan
$TbFiles = @(
    "tb/spi_slave_bfm.sv",
    "tb/tb_mac_pe.sv",
    "tb/tb_skew_deskew.sv",
    "tb/tb_systolic_array_grid.sv",
    "tb/tb_accum_bank.sv",
    "tb/tb_ppu_vector.sv",
    "tb/tb_axi_stream_slave_if.sv",
    "tb/tb_axi_stream_master_if.sv",
    "tb/tb_axi_lite_slave_if.sv",
    "tb/tb_accel_reg_file.sv",
    "tb/tb_control_fsm.sv",
    "tb/tb_spi_master.sv",
    "tb/tb_systolic_top.sv",
    "tb/tb_stage15_rom_demo.sv",
    "tb/tb_soc_full.sv"
)

$TbInc = "+incdir+" + (Join-Path $RepoRoot "tb")
foreach ($tb in $TbFiles) {
    $fullPath = Join-Path $RepoRoot $tb
    $out = & vlog -sv -work work $TbInc $fullPath 2>&1
    if ($LASTEXITCODE -ne 0) {
        $out | ForEach-Object { Write-Host $_ }
        Write-Host "[FAIL] Compile failed on $tb" -ForegroundColor Red
        Pop-Location
        exit $LASTEXITCODE
    }
}
Write-Host "[PASS] All $($TbFiles.Count) testbench files compiled cleanly." -ForegroundColor Green

Write-Host ""
Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "  4) Running All Simulations (Unit + SPI + Top N=4/N=8 + Stage 1.5)" -ForegroundColor Cyan
Write-Host "====================================================================" -ForegroundColor Cyan

function Invoke-Sim {
    param(
        [string]$Label,
        [string[]]$SimArgs
    )
    $out = & vsim -c -work work @SimArgs -do "run 10ms; quit -f" 2>&1
    $failLines = $out | Select-String -Pattern "(\[FAIL\]|FAIL:|Fatal:|Errors:\s*[1-9])"
    if (($LASTEXITCODE -ne 0) -or $failLines) {
        $out | ForEach-Object { Write-Host $_ }
        Write-Host "[FAIL] $Label" -ForegroundColor Red
        Pop-Location
        exit 1
    }
    $passLine = ($out | Select-String -Pattern "PASS:" | Select-Object -Last 1)
    if ($passLine) {
        Write-Host ("  [PASS] {0,-26} -> {1}" -f $Label, $passLine.Line.Trim('#', ' ')) -ForegroundColor Green
    } else {
        Write-Host ("  [PASS] {0,-26}" -f $Label) -ForegroundColor Green
    }
}

$UnitTbs = @(
    "tb_mac_pe",
    "tb_skew_deskew",
    "tb_systolic_array_grid",
    "tb_accum_bank",
    "tb_ppu_vector",
    "tb_axi_stream_slave_if",
    "tb_axi_stream_master_if",
    "tb_axi_lite_slave_if",
    "tb_accel_reg_file",
    "tb_control_fsm",
    "tb_spi_master"
)

foreach ($u in $UnitTbs) {
    Invoke-Sim -Label $u -SimArgs @($u)
}

Invoke-Sim -Label "tb_systolic_top (N=4)" -SimArgs @("-GN=4", "+VEC_DIR=$VecDir", "tb_systolic_top")
Invoke-Sim -Label "tb_systolic_top (N=8)" -SimArgs @("-GN=8", "+VEC_DIR=$VecDir", "tb_systolic_top")
Invoke-Sim -Label "tb_stage15_rom_demo"   -SimArgs @("tb_stage15_rom_demo")

# Run full PicoRV32 SoC simulation from RepoRoot so firmware/sim_b*.hex resolves cleanly
Pop-Location
Push-Location $RepoRoot
$socOut = & vsim -c -work "$WorkDir/work" tb_soc_full -do "run 25ms; quit -f" 2>&1
$socFail = $socOut | Select-String -Pattern "(\[FAIL\]|FAIL:|Fatal:|Errors:\s*[1-9])"
if (($LASTEXITCODE -ne 0) -or $socFail) {
    $socOut | ForEach-Object { Write-Host $_ }
    Write-Host "[FAIL] tb_soc_full" -ForegroundColor Red
    Pop-Location
    exit 1
}
$socPass = ($socOut | Select-String -Pattern "PASS:" | Select-Object -Last 1)
Write-Host ("  [PASS] {0,-26} -> {1}" -f "tb_soc_full (Stage 2+3)", $socPass.Line.Trim('#', ' ')) -ForegroundColor Green

Pop-Location
Write-Host ""
Write-Host "====================================================================" -ForegroundColor Green
Write-Host "  ALL 15 SIMULATION RUNS & 35 RTL LINT CHECKS PASSED (0 ERRORS)!" -ForegroundColor Green
Write-Host "====================================================================" -ForegroundColor Green
