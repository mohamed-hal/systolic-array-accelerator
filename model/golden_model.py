#!/usr/bin/env python3
"""
Bit-Exact Python Golden Model & Parameterized .hex Generator
Project: 2D Systolic Array AI Accelerator (IEEE CASS Track 8 — Team Spec2Signoff)
Spec:    Consolidated Specification v1.2 (§5.1, §5.2)

Generates bit-exact N-width .hex vectors (N=4: 32-bit, N=8: 64-bit) for:
  - T1_nobias, T1_bias : Single Tile (4x4x4 / 8x8x8, TK=1)
  - T2                 : Deep K-Tiling (4x16x4 / 8x32x8, TK=4)
  - T3                 : Non-Square Multi-Tile (12x16x8, Mtile > N, TM x TP)
  - T4                 : Unaligned Padded (7x11x5)
  - T5                 : Backpressure & Reset Torture (8x16x8)
  - T6                 : Corner Saturation (8x8x8 extremes, ReLU/Leaky, ties)
  - T7_L1, T7_L2       : Back-to-Back Layers without hardware reset
  - STAGE15_ROM        : Deterministic 4x8x4 (TK=2, bias_en=1, ReLU) demo for Tang Primer 25K
"""

import argparse
import math
import os
import random
from typing import List, Tuple


def to_s32(val: int) -> int:
    val &= 0xFFFFFFFF
    return val - 0x100000000 if (val & 0x80000000) else val


def to_s8(val: int) -> int:
    val &= 0xFF
    return val - 0x100 if (val & 0x80) else val


def clamp_s8(val: int) -> int:
    if val > 127:
        return 127
    if val < -128:
        return -128
    return val


def ppu_lane_hw(acc_s32: int, act_mode: int, m0: int, shift: int, out_zp: int) -> int:
    """Bit-exact replica of PPU_Stage1 + PPU_Stage2 (Spec §5.1)."""
    x = to_s32(acc_s32)
    if act_mode == 1:  # ReLU
        x_act = 0 if x < 0 else x
    elif act_mode == 2:  # LeakyReLU (x < 0 => x >>> 3)
        x_act = (x >> 3) if x < 0 else x
    else:  # 0 or 3: Bypass
        x_act = x

    prod = x_act * (m0 & 0xFFFF)
    round_bias = (1 << (shift - 1)) if shift > 0 else 0
    shifted = (prod + round_bias) >> shift
    return clamp_s8(shifted + to_s8(out_zp))


def ppu_lane_gemmlowp(acc_s32: int, act_mode: int, m0: int, shift: int, out_zp: int) -> Tuple[int, bool]:
    """TFLite/gemmlowp RoundingDivideByPOT (ties away from zero) for §5.2 cross-check."""
    x = to_s32(acc_s32)
    if act_mode == 1:
        x_act = 0 if x < 0 else x
    elif act_mode == 2:
        x_act = (x >> 3) if x < 0 else x
    else:
        x_act = x

    prod = x_act * (m0 & 0xFFFF)
    if shift == 0:
        return clamp_s8(prod + to_s8(out_zp)), False

    half = 1 << (shift - 1)
    mask = (1 << shift) - 1
    rem = prod & mask
    is_tie = (rem == half)
    if prod >= 0:
        q = (prod + half) >> shift
    else:
        # Round half away from zero for negative numbers
        q = -(((-prod) + half) >> shift)
    return clamp_s8(q + to_s8(out_zp)), is_tie


def pack_s8_lanes(vals: List[int]) -> int:
    """Lane 0 in LSBs: bits [(k+1)*8-1 : k*8]."""
    word = 0
    for k, v in enumerate(vals):
        word |= (v & 0xFF) << (8 * k)
    return word


def pack_bias_beats(bias_cols: List[int], n: int) -> List[int]:
    """Pack N INT32 biases into 4 consecutive (N*8)-bit beats (beat 0 in LSBs)."""
    full_bits = 0
    for c in range(n):
        full_bits |= (bias_cols[c] & 0xFFFFFFFF) << (32 * c)
    beat_w = n * 8
    mask = (1 << beat_w) - 1
    return [(full_bits >> (b * beat_w)) & mask for b in range(4)]


def pad_2d(mat: List[List[int]], rows: int, cols: int) -> List[List[int]]:
    out = [[0] * cols for _ in range(rows)]
    for r in range(len(mat)):
        for c in range(len(mat[0])):
            out[r][c] = to_s8(mat[r][c])
    return out


def generate_case(
    out_dir: str,
    name: str,
    a_mat: List[List[int]],
    b_mat: List[List[int]],
    bias: List[int],
    n: int,
    m_tile: int,
    act_mode: int,
    bias_en: int,
    out_zp: int,
    m0: int,
    shift: int,
) -> dict:
    assert n <= m_tile <= 16, f"m_tile={m_tile} must be in [{n}, 16]"
    m_raw = len(a_mat)
    k_raw = len(a_mat[0])
    p_raw = len(b_mat[0])
    assert len(b_mat) == k_raw

    tm = math.ceil(m_raw / m_tile)
    tk = math.ceil(k_raw / n)
    tp = math.ceil(p_raw / n)

    a_pad = pad_2d(a_mat, tm * m_tile, tk * n)
    b_pad = pad_2d(b_mat, tk * n, tp * n)
    bias_pad = [to_s32(bias[c]) if c < len(bias) else 0 for c in range(tp * n)]

    act_lines = []
    w_lines = []
    exp_lines = []
    beat_hex_w = n * 2

    # Loop order R18: j (outer) -> i (inner) -> k (innermost)
    for tj in range(tp):
        col_base = tj * n
        b_tile_bias = bias_pad[col_base : col_base + n]
        for ti in range(tm):
            row_base = ti * m_tile

            # Bias packet (4 beats with tuser=1) emitted only when bias_en == 1
            if bias_en:
                for beat in pack_bias_beats(b_tile_bias, n):
                    # prefix nibble: bit[1]=tuser(1), bit[0]=tlast(0) -> 0x2
                    w_lines.append(f"2{beat:0{beat_hex_w}X}")

            # K-tile weight + activation schedule (w leads act by 1 K-tile)
            acc = [[b_tile_bias[c] if bias_en else 0 for c in range(n)] for _ in range(m_tile)]
            for k in range(tk):
                k_base = k * n
                # Weight tile B_{k, tj}: N rows, each row has N columns
                for wr in range(n):
                    w_row = [b_pad[k_base + wr][col_base + wc] for wc in range(n)]
                    is_final_w = (tj == tp - 1) and (ti == tm - 1) and (k == tk - 1) and (wr == n - 1)
                    flag = 1 if is_final_w else 0  # tuser=0, tlast=is_final_w
                    w_lines.append(f"{flag:1X}{pack_s8_lanes(w_row):0{beat_hex_w}X}")

                # Activation tile A_{ti, k}: m_tile rows, each row has N lanes
                for ar in range(m_tile):
                    a_row = [a_pad[row_base + ar][k_base + ac] for ac in range(n)]
                    is_last_act = (k == tk - 1) and (ar == m_tile - 1)
                    flag = 1 if is_last_act else 0
                    act_lines.append(f"{flag:1X}{pack_s8_lanes(a_row):0{beat_hex_w}X}")

                    # Accumulate matrix product for row ar across all N output columns
                    for oc in range(n):
                        psum = 0
                        for kr in range(n):
                            psum = to_s32(psum + a_row[kr] * b_pad[k_base + kr][col_base + oc])
                        acc[ar][oc] = to_s32(acc[ar][oc] + psum)

            # Deferred PPU on final K-tile
            for ar in range(m_tile):
                out_row = [ppu_lane_hw(acc[ar][oc], act_mode, m0, shift, out_zp) for oc in range(n)]
                is_last_out = (ar == m_tile - 1)
                flag = 1 if is_last_out else 0
                exp_lines.append(f"{flag:1X}{pack_s8_lanes(out_row):0{beat_hex_w}X}")

    # Register configuration words (Spec §2.4)
    tile_cfg = ((m_tile & 0xFF) << 8) | (tk & 0xFF)
    ppu_cfg = ((out_zp & 0xFF) << 8) | ((bias_en & 0x1) << 2) | (act_mode & 0x3)
    quant_cfg = ((shift & 0x1F) << 16) | (m0 & 0xFFFF)
    tile_cnt = ((tm & 0xFF) << 8) | (tp & 0xFF)

    case_dir = os.path.join(out_dir, name)
    os.makedirs(case_dir, exist_ok=True)
    with open(os.path.join(case_dir, "axil_cfg.hex"), "w", encoding="ascii") as f:
        for word in [tile_cfg, ppu_cfg, quant_cfg, tile_cnt, len(act_lines), len(w_lines), len(exp_lines)]:
            f.write(f"{word:08X}\n")
    with open(os.path.join(case_dir, "act_stream.hex"), "w", encoding="ascii") as f:
        f.write("\n".join(act_lines) + "\n")
    with open(os.path.join(case_dir, "w_stream.hex"), "w", encoding="ascii") as f:
        f.write("\n".join(w_lines) + "\n")
    with open(os.path.join(case_dir, "expected_out.hex"), "w", encoding="ascii") as f:
        f.write("\n".join(exp_lines) + "\n")

    return {
        "name": name,
        "N": n,
        "TM": tm,
        "TK": tk,
        "TP": tp,
        "M_tile": m_tile,
        "tile_cfg": tile_cfg,
        "ppu_cfg": ppu_cfg,
        "quant_cfg": quant_cfg,
        "tile_cnt": tile_cnt,
        "act_lines": act_lines,
        "w_lines": w_lines,
        "exp_lines": exp_lines,
    }


def rand_mat(rng: random.Random, rows: int, cols: int, lo: int = -16, hi: int = 15) -> List[List[int]]:
    return [[rng.randint(lo, hi) for _ in range(cols)] for _ in range(rows)]


def run_gemmlowp_crosscheck(samples: int = 10000, seed: int = 2026) -> None:
    """Spec §5.2: Exact 0-LSB match on all non-tie samples; <= 1 LSB on exact ties."""
    rng = random.Random(seed)
    non_tie_mismatches = 0
    tie_count = 0
    tie_max_err = 0

    for _ in range(samples):
        acc = rng.randint(-100000, 100000)
        act_mode = rng.choice([0, 1, 2])
        m0 = rng.randint(1, 65535)
        shift = rng.randint(0, 24)
        out_zp = rng.randint(-128, 127)

        hw = ppu_lane_hw(acc, act_mode, m0, shift, out_zp)
        ref, is_tie = ppu_lane_gemmlowp(acc, act_mode, m0, shift, out_zp)
        diff = abs(hw - ref)
        if is_tie:
            tie_count += 1
            tie_max_err = max(tie_max_err, diff)
            assert diff <= 1, f"Tie diff > 1: hw={hw}, ref={ref}"
        else:
            if diff != 0:
                non_tie_mismatches += 1

    print(
        f"[CROSS-CHECK] gemmlowp vs golden_model ({samples} samples): "
        f"non_tie_mismatches={non_tie_mismatches}, ties={tie_count}, tie_max_err={tie_max_err}"
    )
    assert non_tie_mismatches == 0, "Non-tie mismatch detected!"


def generate_suite(base_out_dir: str, n: int) -> None:
    rng = random.Random(42 + n)
    out_dir = os.path.join(base_out_dir, f"N{n}")

    # T1_nobias: Single tile (N x N x N, TK=1, bias_en=0, PPU bypass)
    generate_case(
        out_dir, "T1_nobias",
        rand_mat(rng, n, n, -4, 4),
        rand_mat(rng, n, n, -4, 4),
        [0] * n,
        n=n, m_tile=n, act_mode=0, bias_en=0, out_zp=0, m0=1, shift=0,
    )

    # T1_bias: Single tile (N x N x N, TK=1, bias_en=1, PPU bypass)
    generate_case(
        out_dir, "T1_bias",
        rand_mat(rng, n, n, -4, 4),
        rand_mat(rng, n, n, -4, 4),
        [rng.randint(-30, 30) for _ in range(n)],
        n=n, m_tile=n, act_mode=0, bias_en=1, out_zp=0, m0=1, shift=0,
    )

    # T2: Deep K-Tiling (N x 4N x N, TK=4, bias_en=1, ReLU, requantized)
    generate_case(
        out_dir, "T2",
        rand_mat(rng, n, 4 * n, -12, 12),
        rand_mat(rng, 4 * n, n, -12, 12),
        [rng.randint(-200, 200) for _ in range(n)],
        n=n, m_tile=n, act_mode=1, bias_en=1, out_zp=-5, m0=256, shift=9,
    )

    # T3: Non-Square Multi-Tile (12 x 16 x 8 for N=4 -> Mtile=6, TM=2, TK=4, TP=2; for N=8 -> Mtile=12, TM=1, TK=2, TP=1)
    m_tile_t3 = 6 if n == 4 else 12
    generate_case(
        out_dir, "T3",
        rand_mat(rng, 12, 16, -10, 10),
        rand_mat(rng, 16, 8, -10, 10),
        [rng.randint(-150, 150) for _ in range(8)],
        n=n, m_tile=m_tile_t3, act_mode=1, bias_en=1, out_zp=3, m0=300, shift=10,
    )

    # T4: Unaligned Padded (7 x 11 x 5)
    generate_case(
        out_dir, "T4",
        rand_mat(rng, 7, 11, -15, 15),
        rand_mat(rng, 11, 5, -15, 15),
        [rng.randint(-100, 100) for _ in range(5)],
        n=n, m_tile=8, act_mode=2, bias_en=1, out_zp=-2, m0=512, shift=11,
    )

    # T5: Backpressure & Reset Torture (8 x 16 x 8)
    generate_case(
        out_dir, "T5",
        rand_mat(rng, 8, 16, -10, 10),
        rand_mat(rng, 16, 8, -10, 10),
        [rng.randint(-120, 120) for _ in range(8)],
        n=n, m_tile=8, act_mode=0, bias_en=1, out_zp=0, m0=128, shift=8,
    )

    # T6: Corner Saturation (8 x 8 x 8 extremes: +127, -128, 0, large negative bias, ties)
    ext_vals = [0, 127, -128, 127, -128, 1, -1, 64]
    a_t6 = [[ext_vals[(r + c) % len(ext_vals)] for c in range(8)] for r in range(8)]
    b_t6 = [[ext_vals[(r * 3 + c) % len(ext_vals)] for c in range(8)] for r in range(8)]
    bias_t6 = [-50000, 50000, -1, 1, 0, -32768, 32767, -100000]
    generate_case(
        out_dir, "T6",
        a_t6, b_t6, bias_t6,
        n=n, m_tile=8, act_mode=2, bias_en=1, out_zp=17, m0=1025, shift=12,
    )

    # T7: Back-to-Back Layers without hardware reset
    generate_case(
        out_dir, "T7_L1",
        rand_mat(rng, 8, 8, -8, 8),
        rand_mat(rng, 8, 8, -8, 8),
        [rng.randint(-80, 80) for _ in range(8)],
        n=n, m_tile=n, act_mode=1, bias_en=1, out_zp=4, m0=512, shift=9,
    )
    generate_case(
        out_dir, "T7_L2",
        rand_mat(rng, 8, 16, -8, 8),
        rand_mat(rng, 16, 8, -8, 8),
        [0] * 8,
        n=n, m_tile=8, act_mode=0, bias_en=0, out_zp=-3, m0=256, shift=9,
    )

    # Stage 1.5 Tang Primer 25K On-Chip ROM Demo Vector (N=4: 4x8x4, TK=2, bias_en=1, ReLU)
    if n == 4:
        a_rom = [
            [1, 2, 3, 4, 5, 6, 7, 8],
            [-2, 4, -6, 8, 1, -3, 5, -7],
            [3, 3, -3, -3, 2, 2, -2, -2],
            [10, -5, 4, -2, 8, -4, 2, -1],
        ]
        b_rom = [
            [1, -1, 2, 0],
            [2, 1, -1, 3],
            [-1, 2, 1, -2],
            [0, 3, -2, 1],
            [3, -2, 1, 2],
            [-2, 1, 3, -1],
            [1, 0, -1, 4],
            [2, -3, 2, 1],
        ]
        bias_rom = [10, -25, 40, -15]
        info = generate_case(
            out_dir, "STAGE15_ROM",
            a_rom, b_rom, bias_rom,
            n=4, m_tile=4, act_mode=1, bias_en=1, out_zp=0, m0=1, shift=0,
        )
        print(f"[STAGE15_ROM] tile_cfg=0x{info['tile_cfg']:08X} ppu_cfg=0x{info['ppu_cfg']:08X} "
              f"quant_cfg=0x{info['quant_cfg']:08X} tile_cnt=0x{info['tile_cnt']:08X}")
        print("[STAGE15_ROM] w_stream  :", info["w_lines"])
        print("[STAGE15_ROM] act_stream:", info["act_lines"])
        print("[STAGE15_ROM] expected  :", info["exp_lines"])


def main() -> None:
    parser = argparse.ArgumentParser(description="Spec2Signoff Bit-Exact Golden Model")
    parser.add_argument("--out", default="model/vectors", help="Output directory for .hex suites")
    parser.add_argument("--N", type=int, default=0, help="Generate for specific N (0 = both 4 and 8)")
    parser.add_argument("--cross-check", action="store_true", help="Run TFLite/gemmlowp cross-check")
    args = parser.parse_args()

    if args.cross_check or args.N == 0:
        run_gemmlowp_crosscheck()

    ns = [4, 8] if args.N == 0 else [args.N]
    for n in ns:
        generate_suite(args.out, n)
        print(f"[OK] Generated vectors for N={n} in {os.path.join(args.out, f'N{n}')}")


if __name__ == "__main__":
    main()
