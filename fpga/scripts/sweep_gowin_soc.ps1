# ============================================================================
# Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# Script  : fpga/scripts/sweep_gowin_soc.ps1
# Purpose : Automated Gowin EDA V1.9.12 Backend Optimization Sweep:
#             - Split Syn (25 ns relaxed) vs Impl (4.9-5.0 ns tight) SDC
#             - Synthesis goals (-opt_goal auto/area/timing, -map_option 1..4)
#             - Placement/Routing (-place_option 1..4, -route_option 0..1)
#             - Physical retiming (-retiming_resource none/dsp/bsram/all)
#             - Clock routing order (-clock_route_order 1) & -route_maxfan
#             - Gowin PBlock A/B comparison (GROUP/GRP_LOC vs unconstrained)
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
add_file ../rtl/soc/rv32i_turbo_core.v
add_file ../rtl/soc/soc_rst_sync.v
add_file ../rtl/soc/soc_axil_default_slave.v
add_file ../rtl/soc/soc_bram_axil.v
add_file ../rtl/soc/soc_stream_pio.v
add_file ../rtl/soc/soc_stream_dma.v
add_file ../rtl/soc/soc_gpio_axil.v
add_file ../rtl/soc/soc_axil_decoder.v
add_file ../rtl/soc/soc_top.v
add_file soc_pll_gw5a.v
add_file tang_primer_25k_soc_top.v
"@

function Invoke-GowinPoint {
    param(
        [string]$Tag,
        [string]$OptGoal       = "timing",
        [int]$MapOpt           = 3,
        [double]$SynPeriodNs   = 25.0,
        [double]$ImplPeriodNs  = 5.0,
        [int]$PlaceOpt         = 2,
        [int]$RouteOpt         = 1,
        [string]$Retiming      = "all",
        [int]$RouteMaxfan      = 23,
        [int]$UsePBlock        = 1,
        [int]$UseMulticycle    = 1
    )

    $synHalf = [math]::Round($SynPeriodNs / 2.0, 3)
    $impHalf = [math]::Round($ImplPeriodNs / 2.0, 3)
    $synSdc  = (Join-Path $OutDir "syn_$Tag.sdc") -replace '\\', '/'
    $impSdc  = (Join-Path $OutDir "impl_$Tag.sdc") -replace '\\', '/'

    Set-Content -Path $synSdc -Value @"
create_clock -name i_clk -period $SynPeriodNs -waveform {0 $synHalf} [get_ports {i_clk}]
set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*]}]
set_false_path -to   [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_cs_n o_lcd_mosi o_lcd_dc o_lcd_sclk o_lcd_rst_n}]
"@

    $mcLines = ""
    if ($UseMulticycle -eq 1) {
        $mcLines = @"
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en* u_soc/u_accel/u_reg_file/*cfg_tk* u_soc/u_accel/u_reg_file/*cfg_m_rows*}] -setup -end 4
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en* u_soc/u_accel/u_reg_file/*cfg_tk* u_soc/u_accel/u_reg_file/*cfg_m_rows*}] -hold -end 3
"@
    }
    Set-Content -Path $impSdc -Value @"
create_clock -name i_clk -period $ImplPeriodNs -waveform {0 $impHalf} [get_ports {i_clk}]
set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*]}]
set_false_path -to   [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_cs_n o_lcd_mosi o_lcd_dc o_lcd_sclk o_lcd_rst_n}]
$mcLines
"@

    $cstFile = "tang_primer_25k_soc.cst"
    if ($UsePBlock -eq 0) {
        $cstTmp = (Join-Path $OutDir "nopb_$Tag.cst") -replace '\\', '/'
        (Get-Content (Join-Path $FpgaDir "tang_primer_25k_soc.cst") | Where-Object { $_ -notmatch '^(GROUP|GRP_LOC)' }) | Set-Content $cstTmp
        $cstFile = $cstTmp
    }

    $tclPath = Join-Path $OutDir "run_$Tag.tcl"
    Set-Content -Path $tclPath -Value @"
set_device -name GW5A-25A GW5A-LV25MG121NES
$RtlAdds
add_file $cstFile
add_file $synSdc

set_option -top_module tang_primer_25k_soc_top
set_option -verilog_std sysv2017
set_option -output_base_name tang_primer_25k_soc
set_option -use_cpu_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1

# Phase 1: Synthesis
set_option -opt_goal $OptGoal
set_option -map_option $MapOpt
set_option -resource_sharing 1
set_option -max_fanout 100
run syn

# Phase 2: Tight Timing-Driven Implementation
set_file_enable $synSdc false
add_file $impSdc
set_option -timing_driven 1
set_option -place_option $PlaceOpt
set_option -route_option $RouteOpt
set_option -route_maxfan $RouteMaxfan
set_option -retiming_resource $Retiming
set_option -clock_route_order 1
set_option -replicate_resources 1
set_option -bsram_simple_ce 1
set_option -unused_pin open_drain
set_option -gen_posp 1
run pnr
exit
"@

    Push-Location $FpgaDir
    Remove-Item "impl" -Recurse -Force -ErrorAction SilentlyContinue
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

    Write-Host ("RESULT| {0,-20} | Syn={1,4:N1} Imp={2,4:N2} | Fmax={3,7}MHz | SV/HV={4}/{5} | Log={6} FF={7} BRAM={8} DSP={9} | Dyn={10}mW Tot={11}mW" -f `
        $Tag, $SynPeriodNs, $ImplPeriodNs, $fmax, $sviol, $hviol, $logic, $ff, $bsram, $dsp, $dpwr, $tpwr) -ForegroundColor Green
    Write-Host ("       Worst Path: $wns") -ForegroundColor DarkGray
}

Write-Host "==========================================================================================================================================" -ForegroundColor Cyan
Write-Host "  GOWIN EDA V1.9.12 FULL-SoC 200+ MHz BACKEND SWEEP (Split Syn/Impl SDC + Map/Place/Route/Retiming/PBlock Matrix)" -ForegroundColor Cyan
Write-Host "==========================================================================================================================================" -ForegroundColor Cyan

Invoke-GowinPoint -Tag "split_tim_m3_p2_PB" -OptGoal "timing" -MapOpt 3 -SynPeriodNs 25.0 -ImplPeriodNs 5.0 -PlaceOpt 2 -RouteOpt 1 -Retiming "all"  -UsePBlock 1
Invoke-GowinPoint -Tag "split_tim_m3_p2_NP" -OptGoal "timing" -MapOpt 3 -SynPeriodNs 25.0 -ImplPeriodNs 5.0 -PlaceOpt 2 -RouteOpt 1 -Retiming "all"  -UsePBlock 0
Invoke-GowinPoint -Tag "split_area_m3_p2_NP" -OptGoal "area"  -MapOpt 3 -SynPeriodNs 25.0 -ImplPeriodNs 5.0 -PlaceOpt 2 -RouteOpt 1 -Retiming "all"  -UsePBlock 0
Invoke-GowinPoint -Tag "unif_tim_m3_p2_NP"  -OptGoal "timing" -MapOpt 3 -SynPeriodNs 5.0  -ImplPeriodNs 5.0 -PlaceOpt 2 -RouteOpt 1 -Retiming "all"  -UsePBlock 0
Invoke-GowinPoint -Tag "split_tim_m4_p3_NP" -OptGoal "timing" -MapOpt 4 -SynPeriodNs 25.0 -ImplPeriodNs 5.0 -PlaceOpt 3 -RouteOpt 1 -Retiming "all"  -UsePBlock 0
Invoke-GowinPoint -Tag "split_tim_m3_p4_NP" -OptGoal "timing" -MapOpt 3 -SynPeriodNs 25.0 -ImplPeriodNs 5.0 -PlaceOpt 4 -RouteOpt 1 -Retiming "all"  -UsePBlock 0
Invoke-GowinPoint -Tag "split_tim_m3_p2_NR" -OptGoal "timing" -MapOpt 3 -SynPeriodNs 25.0 -ImplPeriodNs 5.0 -PlaceOpt 2 -RouteOpt 1 -Retiming "none" -UsePBlock 0
