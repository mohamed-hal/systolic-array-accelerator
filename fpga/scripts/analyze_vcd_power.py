#!/usr/bin/env python3
"""
Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
Script  : fpga/scripts/analyze_vcd_power.py
Purpose : Computes real per-hierarchy signal toggle rates from a ModelSim VCD
          capture of tb_soc_full (real PicoRV32 + PIO + Stage 3 DMA + Systolic
          Array + Conv2D + Dual SPI workload) and compares real activity-scaled
          dynamic power against Gowin Power Analyzer's default 12.5% toggle
          assumption (Gowin equivalent of Vivado SAIF power correlation).
"""

import re
import sys
from collections import defaultdict


def parse_vcd_toggles(vcd_path: str):
    id_to_scope = {}
    id_to_width = {}
    scope_stack = []
    toggles = defaultdict(int)
    last_val = {}
    t_start = None
    t_end = 0
    in_defs = True

    with open(vcd_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            s = line.strip()
            if not s:
                continue
            if in_defs:
                if s.startswith("$scope"):
                    parts = s.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif s.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif s.startswith("$var"):
                    parts = s.split()
                    if len(parts) >= 5:
                        width = int(parts[2])
                        vid = parts[3]
                        # Group under tb_soc_full/dut/<block>
                        if len(scope_stack) >= 3:
                            blk = scope_stack[2]
                        elif scope_stack:
                            blk = scope_stack[-1]
                        else:
                            blk = "top"
                        if vid not in id_to_scope:
                            id_to_scope[vid] = blk
                            id_to_width[vid] = width
                elif s.startswith("$enddefinitions"):
                    in_defs = False
            else:
                if s[0] == "#":
                    t = int(s[1:])
                    if t_start is None:
                        t_start = t
                    t_end = t
                elif s[0] in "01xzXZ":
                    val = s[0]
                    vid = s[1:]
                    prev = last_val.get(vid)
                    if prev is not None and prev != val:
                        toggles[vid] += 1
                    last_val[vid] = val
                elif s[0] in "bB":
                    parts = s.split()
                    if len(parts) == 2:
                        val = parts[0][1:]
                        vid = parts[1]
                        prev = last_val.get(vid)
                        if prev is not None and prev != val:
                            # Count bit-level flips
                            mlen = max(len(prev), len(val))
                            p = prev.rjust(mlen, "0")
                            c = val.rjust(mlen, "0")
                            flips = sum(1 for a, b in zip(p, c) if a != b)
                            toggles[vid] += flips
                        last_val[vid] = val

    # Assuming 1ns timescale (50 MHz -> 20 ns period -> cycles = duration / 20)
    dur_ns = max(1, (t_end - (t_start or 0)) / 1000.0)  # 1ps precision -> ns
    cycles = max(1.0, dur_ns / 20.0)

    blk_bits = defaultdict(int)
    blk_flips = defaultdict(int)
    for vid, blk in id_to_scope.items():
        w = id_to_width[vid]
        blk_bits[blk] += w
        blk_flips[blk] += toggles.get(vid, 0)

    return dur_ns, cycles, blk_bits, blk_flips


def main():
    if len(sys.argv) < 2:
        print("Usage: python analyze_vcd_power.py <soc_activity.vcd>")
        sys.exit(1)

    vcd_path = sys.argv[1]
    dur_ns, cycles, blk_bits, blk_flips = parse_vcd_toggles(vcd_path)

    print("==========================================================================")
    print(f"  REAL WORKLOAD VCD SWITCHING ACTIVITY REPORT ({vcd_path})")
    print(f"  Captured Window: {dur_ns/1000.0:.3f} us ({cycles:.0f} cycles @ 50 MHz)")
    print("==========================================================================")
    print(f"{'SoC Hierarchy Block':<22} | {'Tracked Bits':>12} | {'Toggle Rate / Cyc':>17} | {'vs 12.5% Default':>16}")
    print("-" * 74)

    tot_bits = 0
    tot_flips = 0
    for blk in sorted(blk_bits.keys()):
        bits = blk_bits[blk]
        flips = blk_flips[blk]
        tr = flips / (bits * cycles) if bits > 0 else 0.0
        ratio = tr / 0.125
        tot_bits += bits
        tot_flips += flips
        print(f"{blk:<22} | {bits:>12d} | {tr*100:>15.2f}% | {ratio:>15.2f}x")

    avg_tr = tot_flips / (tot_bits * cycles) if tot_bits > 0 else 0.0
    print("-" * 74)
    print(f"{'TOTAL SOC WEIGHTED':<22} | {tot_bits:>12d} | {avg_tr*100:>15.2f}% | {avg_tr/0.125:>15.2f}x")
    print("==========================================================================")


if __name__ == "__main__":
    main()
