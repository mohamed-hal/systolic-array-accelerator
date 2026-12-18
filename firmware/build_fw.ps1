# ============================================================================
# Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# Script  : firmware/build_fw.ps1
# Usage   : powershell -ExecutionPolicy Bypass -File firmware/build_fw.ps1
# Description : Compiles firmware/start.S + firmware/main.c for PicoRV32 RV32I
#               using either riscv*-gcc or portable Zig (Clang/LLD) and outputs
#               byte-lane $readmemh hex files for both FPGA board (fw_b0..b3)
#               and fast ModelSim verification (sim_b0..b3).
# ============================================================================
$ErrorActionPreference = "Stop"

$FwDir = $PSScriptRoot
$ScratchZig = "C:\Users\Ahamed\.gemini\antigravity\brain\353a2a79-5b66-4765-a2c2-311d89967047\scratch\tools\zig-windows-x86_64-0.14.0\zig.exe"

$CompilerMode = ""
$CompilerExe  = ""

foreach ($c in @("riscv32-unknown-elf-gcc", "riscv-none-elf-gcc", "riscv64-unknown-elf-gcc")) {
    $cmd = Get-Command $c -ErrorAction SilentlyContinue
    if ($cmd) { $CompilerMode = "gcc"; $CompilerExe = $cmd.Source; break }
}
if (-not $CompilerExe) {
    $zigCmd = Get-Command "zig" -ErrorAction SilentlyContinue
    if ($zigCmd) { $CompilerMode = "zig"; $CompilerExe = $zigCmd.Source }
    elseif (Test-Path $ScratchZig) { $CompilerMode = "zig"; $CompilerExe = $ScratchZig }
}
if (-not $CompilerExe) {
    Write-Host "[ERROR] No RV32I compiler found (install riscv-none-elf-gcc or zig)." -ForegroundColor Red
    exit 1
}

Write-Host "Using RV32I compiler ($CompilerMode): $CompilerExe" -ForegroundColor Cyan

function Build-Variant {
    param(
        [string]$Prefix,
        [string[]]$ExtraDefines
    )
    $elfPath = Join-Path $FwDir "$Prefix.elf"
    $binPath = Join-Path $FwDir "$Prefix.bin"
    $startS  = Join-Path $FwDir "start.S"
    $mainC   = Join-Path $FwDir "main.c"
    $linkLd  = Join-Path $FwDir "link.ld"

    if ($CompilerMode -eq "zig") {
        $args = @(
            "cc",
            "-target", "riscv32-freestanding-none",
            "-mcpu=generic_rv32-c-m-a-f-d",
            "-Os", "-ffreestanding", "-nostdlib",
            "-fno-builtin", "-fno-stack-protector",
            "-Wall", "-Wextra",
            "-T", $linkLd,
            "-Wl,--gc-sections"
        ) + $ExtraDefines + @($startS, $mainC, "-o", $elfPath)
        & $CompilerExe @args
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        & $CompilerExe objcopy -O binary $elfPath $binPath
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    } else {
        $objcopy = $CompilerExe -replace "gcc(\.exe)?$", "objcopy`$1"
        $args = @(
            "-march=rv32i", "-mabi=ilp32",
            "-Os", "-ffreestanding", "-nostdlib",
            "-fno-builtin", "-Wall", "-Wextra",
            "-T", $linkLd, "-Wl,--gc-sections"
        ) + $ExtraDefines + @($startS, $mainC, "-o", $elfPath)
        & $CompilerExe @args
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        & $objcopy -O binary $elfPath $binPath
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }

    # Convert .bin -> 4 x 8192 byte-lane .hex files + unified 32-bit .hex
    python -c "
import sys, os
bin_path = sys.argv[1]
out_dir  = sys.argv[2]
prefix   = sys.argv[3]
data = open(bin_path, 'rb').read()
max_bytes = 32768
if len(data) > max_bytes:
    raise SystemExit(f'ERROR: {prefix}.bin is {len(data)} bytes (> 32 KB BRAM)!')
padded = data + b'\x00' * (max_bytes - len(data))
b = [[], [], [], []]
w32 = []
for i in range(0, max_bytes, 4):
    b[0].append(f'{padded[i+0]:02x}')
    b[1].append(f'{padded[i+1]:02x}')
    b[2].append(f'{padded[i+2]:02x}')
    b[3].append(f'{padded[i+3]:02x}')
    word = padded[i+0] | (padded[i+1]<<8) | (padded[i+2]<<16) | (padded[i+3]<<24)
    w32.append(f'{word:08x}')
for k in range(4):
    with open(os.path.join(out_dir, f'{prefix}_b{k}.hex'), 'w', newline='\n') as f:
        f.write('\n'.join(b[k]) + '\n')
with open(os.path.join(out_dir, f'{prefix}_32.hex'), 'w', newline='\n') as f:
    f.write('\n'.join(w32) + '\n')
print(f'[OK] {prefix}: {len(data)} bytes ({len(data)*100.0/max_bytes:.1f}% of 32 KB ITCM/DTCM)')
" $binPath $FwDir $Prefix
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Remove-Item $elfPath, $binPath -ErrorAction SilentlyContinue
}

Build-Variant -Prefix "fw"  -ExtraDefines @()
Build-Variant -Prefix "sim" -ExtraDefines @("-DSIM_MODE")
Write-Host "[PASS] Firmware build complete (fw_b0..b3.hex & sim_b0..b3.hex)." -ForegroundColor Green
