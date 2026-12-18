#!/usr/bin/env python3
"""
Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
Script  : fpga/scripts/analyze_vcd_power.py
Purpose : Computes accurate per-hierarchy signal toggle rates from a ModelSim
          VCD capture of tb_soc_full (rv32i_turbo_core + Stage 2 PIO/IRQ0 +
          Stage 3 DMA + 4x4 Systolic Array + 4-Ch 32x32 Conv2D + Dual SPI),
          excluding clock nets and static BRAM word arrays so toggle rates
          reflect true register/combinational logic switching (both Full SoC
          Mixed Workload and Active Accelerator Compute Burst).
"""

import argparse
from collections import defaultdict


SKIP_NAMES = {"i_clk", "clk", "r_rf"}


def parse_vcd_toggles(vcd_path: str, sim_period_ns: float = 20.0):
    id_to_scope = {}
    id_to_width = {}
    busy_vid = None
    scope_stack = []

    toggles_full = defaultdict(int)
    toggles_busy = defaultdict(int)
    last_val = {}
    busy_now = False

    t_start = None
    t_end = 0
    t_busy_start = None
    busy_ps = 0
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
                        name = parts[4]
                        # Detect accelerator busy flag for active-burst windowing
                        if name == "o_busy_flag" and "u_accel" in scope_stack:
                            busy_vid = vid
                        # Exclude clocks and multi-kbit BRAM storage arrays
                        if (
                            name in SKIP_NAMES
                            or "r_mem" in name
                            or "r_lane_mem" in name
                        ):
                            continue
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
                c0 = s[0]
                if c0 == "#":
                    t = int(s[1:])
                    if t_start is None:
                        t_start = t
                    if busy_now and t_busy_start is not None:
                        busy_ps += t - t_busy_start
                        t_busy_start = t
                    t_end = t
                elif c0 in "01xzXZ":
                    vid = s[1:]
                    if vid == busy_vid:
                        new_busy = c0 == "1"
                        if new_busy and not busy_now:
                            t_busy_start = t_end
                        elif not new_busy and busy_now and t_busy_start is not None:
                            busy_ps += t_end - t_busy_start
                            t_busy_start = None
                        busy_now = new_busy
                    if vid in id_to_scope:
                        prev = last_val.get(vid)
                        if prev is not None and prev != c0:
                            toggles_full[vid] += 1
                            if busy_now:
                                toggles_busy[vid] += 1
                        last_val[vid] = c0
                elif c0 in "bB":
                    parts = s.split()
                    if len(parts) == 2 and parts[1] in id_to_scope:
                        val, vid = parts[0][1:], parts[1]
                        prev = last_val.get(vid)
                        if prev is not None and prev != val:
                            mlen = max(len(prev), len(val))
                            p = prev.rjust(mlen, "0")
                            c = val.rjust(mlen, "0")
                            flips = sum(1 for a, b in zip(p, c) if a != b)
                            toggles_full[vid] += flips
                            if busy_now:
                                toggles_busy[vid] += flips
                        last_val[vid] = val

    dur_ns = max(1.0, (t_end - (t_start or 0)) / 1000.0)
    cycles_full = max(1.0, dur_ns / sim_period_ns)
    busy_ns = busy_ps / 1000.0
    cycles_busy = max(1.0, busy_ns / sim_period_ns)

    blk_bits = defaultdict(int)
    blk_flips_full = defaultdict(int)
    blk_flips_busy = defaultdict(int)
    for vid, blk in id_to_scope.items():
        blk_bits[blk] += id_to_width[vid]
        blk_flips_full[blk] += toggles_full.get(vid, 0)
        blk_flips_busy[blk] += toggles_busy.get(vid, 0)

    return cycles_full, cycles_busy, blk_bits, blk_flips_full, blk_flips_busy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("vcd_path", help="Path to ModelSim VCD file")
    ap.add_argument("--sim-period-ns", type=float, default=20.0)
    ap.add_argument("--target-mhz", type=float, default=216.667)
    args = ap.parse_args()

    cyc_full, cyc_busy, blk_bits, fl_full, fl_busy = parse_vcd_toggles(
        args.vcd_path, args.sim_period_ns
    )
    real_us = cyc_full / args.target_mhz

    print("========================================================================================")
    print(f"  REAL WORKLOAD VCD SWITCHING ACTIVITY REPORT (ModelSim tb_soc_full @ {args.target_mhz:.3f} MHz)")
    print(f"  Full SoC Window : {cyc_full:.0f} cycles ({real_us:.1f} us @ {args.target_mhz:.3f} MHz)")
    print(f"  Accel Busy Burst: {cyc_busy:.0f} cycles ({cyc_busy/cyc_full*100:.2f}% of mixed workload)")
    print("  Filter          : Excludes clock nets & static BRAM storage arrays (true logic/FF only)")
    print("========================================================================================")
    print(
        f"{'SoC Hierarchy Block':<20} | {'Logic Bits':>10} | {'Full Toggle/Cyc':>15} | "
        f"{'Burst Toggle/Cyc':>16} | {'Burst vs 12.5%':>14}"
    )
    print("-" * 88)

    tot_b = tot_ff = tot_fb = 0
    for blk in sorted(blk_bits.keys()):
        b = blk_bits[blk]
        tr_f = fl_full[blk] / (b * cyc_full) * 100.0 if b > 0 else 0.0
        tr_b = fl_busy[blk] / (b * cyc_busy) * 100.0 if b > 0 else 0.0
        tot_b += b
        tot_ff += fl_full[blk]
        tot_fb += fl_busy[blk]
        print(
            f"{blk:<20} | {b:>10d} | {tr_f:>14.3f}% | {tr_b:>15.3f}% | {tr_b/12.5:>13.2f}x"
        )

    avg_f = tot_ff / (tot_b * cyc_full) * 100.0 if tot_b > 0 else 0.0
    avg_b = tot_fb / (tot_b * cyc_busy) * 100.0 if tot_b > 0 else 0.0
    print("-" * 88)
    print(
        f"{'TOTAL SOC WEIGHTED':<20} | {tot_b:>10d} | {avg_f:>14.3f}% | {avg_b:>15.3f}% | {avg_b/12.5:>13.2f}x"
    )
    print("========================================================================================")


if __name__ == "__main__":
    main()
