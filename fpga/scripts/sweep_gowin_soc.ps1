# ============================================================================
# Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# Script  : fpga/scripts/sweep_gowin_soc.ps1
# Purpose : Automated Gowin EDA Backend Optimization Sweep (Split Syn/Impl SDC,
#           Quasi-Static Multicycle Relaxation, Area-Opt Synthesis, Place/Route
#           Strategy Sweep, and optional Gowin GROUP/GRP_LOC PBlock A/B test).
# Usage   : powershell -ExecutionPolicy Bypass -File fpga/scripts/sweep_gowin_soc.ps1
# ============================================================================
$ErrorActionPreference = "Stop"

$FpgaDir = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$GwSh    = "C:\Gowin\Gowin_V1.9.12.04_x64\IDE\bin\gw_sh.exe"
$OutDir  = Join-Path $env:TEMP "gowin_soc_sweep"
New-Item -ItemType Directory -Path $OutDir -Force | Out-Null

$RtlAdds = @"
add_file ../rtl/accel/core/mac_pe.v
add_file ../rtl/accel/core/systolic_array_grid.v
add_file ../rtl/accel/core/skew_unit.v
add_file ../rtl/accel/core/deskew_unit.v
add_file ../rtl/accel/core/accum_bank.v
add_file ../rtl/accel/ppu/PPU_Stage1.v
add_file ../rtl/accel/ppu/PPU_Stage2.v
add_file ../rtl/accel/ppu/ppu_vector.v
add_file ../rtl/accel/axi_stream_slave_if/sync_fifo.v
add_file ../rtl/accel/axi_stream_slave_if/bias_collector.v
add_file ../rtl/accel/axi_stream_slave_if/axi_stream_slave_if.v
add_file ../rtl/accel/axi_stream_master_if/axi_stream_master_if.v
add_file ../rtl/accel/fsm/control_fsm.v
add_file ../rtl/accel/axi_lite_slave_if/axi_lite_slave_if.v
add_file ../rtl/accel/accel_reg_file/accel_reg_file.v
add_file ../rtl/accel/systolic_accelerator_top.v
add_file ../rtl/spi/spi_fifo.v
add_file ../rtl/spi/spi_reg_file.v
add_file ../rtl/spi/spi_master_core.v
add_file ../rtl/spi/axi_lite_spi_master.v
add_file ../rtl/soc/picorv32.v
add_file ../rtl/soc/soc_rst_sync.v
add_file ../rtl/soc/soc_axil_default_slave.v
add_file ../rtl/soc/soc_bram_axil.v
add_file ../rtl/soc/soc_stream_pio.v
add_file ../rtl/soc/soc_stream_dma.v
add_file ../rtl/soc/soc_gpio_axil.v
add_file ../rtl/soc/soc_axil_decoder.v
add_file ../rtl/soc/soc_top.v
add_file tang_primer_25k_soc_top.v
add_file tang_primer_25k_soc.cst
"@

function Invoke-GowinPoint {
    param(
        [string]$Tag,
        [string]$OptGoal,
        [double]$ImplPeriodNs,
        [int]$PlaceOpt,
        [int]$RouteOpt,
        [int]$Replicate,
        [int]$UseMulticycle,
        [string]$ExtraCst = ""
    )

    $halfP = [math]::Round($ImplPeriodNs / 2.0, 3)
    $implSdcPath = (Join-Path $OutDir "impl_$Tag.sdc") -replace '\\', '/'
    $mcLines = ""
    if ($UseMulticycle -eq 1) {
        $mcLines = @"
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/o_quant_shift* u_soc/u_accel/u_reg_file/o_quant_m0* u_soc/u_accel/u_reg_file/o_act_mode* u_soc/u_accel/u_reg_file/o_out_zp* u_soc/u_accel/u_reg_file/o_bias_en*}] -setup -end 4
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/o_quant_shift* u_soc/u_accel/u_reg_file/o_quant_m0* u_soc/u_accel/u_reg_file/o_act_mode* u_soc/u_accel/u_reg_file/o_out_zp* u_soc/u_accel/u_reg_file/o_bias_en*}] -hold -end 3
"@
    }
    Set-Content -Path $implSdcPath -Value @"
create_clock -name i_clk -period $ImplPeriodNs -waveform {0 $halfP} [get_ports {i_clk}]
set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*]}]
set_false_path -to   [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_cs_n o_lcd_mosi o_lcd_dc o_lcd_sclk o_lcd_rst_n}]
$mcLines
"@

    $extraCstLine = ""
    if ($ExtraCst -ne "") { $extraCstLine = "add_file $ExtraCst" }

    $tclPath = Join-Path $OutDir "run_$Tag.tcl"
    Set-Content -Path $tclPath -Value @"
set_device -name GW5A-25A GW5A-LV25MG121NES
$RtlAdds
$extraCstLine
add_file constraints/syn_soc_relaxed.sdc

set_option -top_module tang_primer_25k_soc_top
set_option -verilog_std sysv2017
set_option -output_base_name tang_primer_25k_soc
set_option -use_cpu_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1

# Phase 1: Relaxed Area-Focused Synthesis (25 ns / 40 MHz)
set_option -opt_goal $OptGoal
set_option -resource_sharing 1
set_option -max_fanout 100
run syn

# Phase 2: Tight Timing-Driven Implementation (Swap to Impl SDC!)
set_file_enable constraints/syn_soc_relaxed.sdc false
add_file $implSdcPath
set_option -timing_driven 1
set_option -place_option $PlaceOpt
set_option -route_option $RouteOpt
set_option -replicate_resources $Replicate
set_option -bsram_simple_ce 1
set_option -unused_pin open_drain
set_option -gen_posp 1
run pnr
exit
"@

    Push-Location $FpgaDir
    & $GwSh $tclPath *> (Join-Path $OutDir "log_$Tag.txt")
    $rc = $LASTEXITCODE
    Pop-Location

    if ($rc -ne 0) {
        Write-Host ("FAIL  | {0,-22} | gw_sh exit={1}" -f $Tag, $rc) -ForegroundColor Red
        return
    }

    $rpt = Get-Content (Join-Path $FpgaDir "impl\pnr\tang_primer_25k_soc.rpt.txt") -Raw
    $tr  = Get-Content (Join-Path $FpgaDir "impl\pnr\tang_primer_25k_soc.tr") -Raw
    $pwr = Get-Content (Join-Path $FpgaDir "impl\pnr\tang_primer_25k_soc.power.html") -Raw

    $lut   = if ($rpt -match '(\d+)\s+LUT,\s+(\d+)\s+ALU') { "$($Matches[1])/$($Matches[2])" } else { "?" }
    $logic = if ($rpt -match 'Logic\s+\|\s+(\d+)/23040') { $Matches[1] } else { "?" }
    $ff    = if ($rpt -match 'Register\s+\|\s+(\d+)/23280') { $Matches[1] } else { "?" }
    $bsram = if ($rpt -match 'BSRAM\s+\|\s+(\d+)/56') { $Matches[1] } else { "?" }
    $dsp   = if ($rpt -match 'DSP\s+\|\s+(\d+)/28') { $Matches[1] } else { "?" }
    $fmax  = if ($tr  -match 'i_clk\s+[\d.]+\(MHz\)\s+([\d.]+)\(MHz\)') { $Matches[1] } else { "?" }
    $sviol = if ($tr  -match '<Numbers of Setup Violated Endpoints>:(\d+)') { $Matches[1] } else { "?" }
    $hviol = if ($tr  -match '<Numbers of Hold Violated Endpoints>:(\d+)') { $Matches[1] } else { "?" }
    $wns   = if ($tr  -match '3\.1\.1 Setup Paths Table[\s\S]*?\n\s+1\s+([-\d.]+)\s+(\S+)\s+(\S+)') { "$($Matches[1]) ($($Matches[2]) -> $($Matches[3]))" } else { "?" }
    $tpwr  = if ($pwr -match 'Total Power \(mW\)</td>\s*<td[^>]*>([\d.]+)') { $Matches[1] } else { "?" }
    $dpwr  = if ($pwr -match 'Dynamic Power \(mW\)</td>\s*<td[^>]*>([\d.]+)') { $Matches[1] } else { "?" }

    Write-Host ("RESULT| {0,-18} | P={1,4:N1}ns | Fmax={2,6}MHz | SV/HV={3}/{4} | Log={5} ({6}) | FF={7} | BRAM={8} | DSP={9} | Dyn={10}mW Tot={11}mW" -f `
        $Tag, $ImplPeriodNs, $fmax, $sviol, $hviol, $logic, $lut, $ff, $bsram, $dsp, $dpwr, $tpwr) -ForegroundColor Green
    Write-Host ("       Worst Path: $wns") -ForegroundColor DarkGray
}

Write-Host "============================================================================================================================" -ForegroundColor Cyan
Write-Host "  GOWIN EDA BACKEND OPTIMIZATION SWEEP (Split Syn/Impl SDC + Area Opt + Multicycle Relax + Strategy Sweep)" -ForegroundColor Cyan
Write-Host "============================================================================================================================" -ForegroundColor Cyan

Invoke-GowinPoint -Tag "ssram_50M_ref"   -OptGoal "area" -ImplPeriodNs 20.0 -PlaceOpt 1 -RouteOpt 1 -Replicate 0 -UseMulticycle 1
Invoke-GowinPoint -Tag "ssram_p10.8_noPB" -OptGoal "area" -ImplPeriodNs 10.8 -PlaceOpt 1 -RouteOpt 1 -Replicate 0 -UseMulticycle 1
Invoke-GowinPoint -Tag "ssram_p10.8_PB"   -OptGoal "area" -ImplPeriodNs 10.8 -PlaceOpt 1 -RouteOpt 1 -Replicate 0 -UseMulticycle 1 -ExtraCst "constraints/pblock_soc.cst"
Invoke-GowinPoint -Tag "ssram_p10.5_PB_r" -OptGoal "area" -ImplPeriodNs 10.5 -PlaceOpt 1 -RouteOpt 1 -Replicate 1 -UseMulticycle 1 -ExtraCst "constraints/pblock_soc.cst"
