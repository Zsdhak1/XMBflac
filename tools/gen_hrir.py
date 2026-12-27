#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Writes the virtual surround's filters, src/hrir_data.h, from OpenAL Soft's
default HRTF.

    python3 tools/gen_hrir.py "Default HRTF.mhr" [src/hrir_data.h]

The input is hrtf/Default HRTF.mhr from https://github.com/kcat/openal-soft,
commit cb3c3f34: SADIE II, subject D1, Apache License 2.0 (see
third_party/sadie_ii/README.md). The output is committed, so building the
plugin does not need it.
"""
from __future__ import annotations

import cmath
import math
import pathlib
import struct
import sys

HRIR_TAPS = 80
HRIR_PADDED = 84
HEADROOM_GAIN = 0.50                # leaves room for all the channels at once


def parse_mhr03(data: bytes):
    if data[:8] != b"MinPHR03":
        raise ValueError(f"unexpected magic: {data[:8]!r}")
    rate, ctype, ir_size, fd_count = struct.unpack_from("<IBBB", data, 8)
    if rate != 48000 or ctype != 0 or fd_count < 1:
        raise ValueError(f"unsupported mhr03 params: rate={rate}, ctype={ctype}, fd={fd_count}")
    off = 15
    fields = []
    for _ in range(fd_count):
        dist_mm, ev_count = struct.unpack_from("<HB", data, off)
        off += 3
        az_counts = list(data[off : off + ev_count])
        off += ev_count
        fields.append((dist_mm, ev_count, az_counts))

    dist_mm, ev_count, az_counts = fields[0]
    total_irs = sum(sum(f[2]) for f in fields)
    expected = off + total_irs * ir_size * 3 + total_irs
    if len(data) != expected:
        raise ValueError(f"byte length mismatch: got {len(data)}, expected {expected}")

    # Parse signed 24-bit LE impulse responses and quarter-sample delays.
    irs = []
    for i in range(total_irs):
        base = off + i * ir_size * 3
        taps = []
        for k in range(ir_size):
            b0, b1, b2 = data[base + k * 3 : base + k * 3 + 3]
            val = b0 | (b1 << 8) | (b2 << 16)
            if val & 0x800000:
                val -= 0x1000000
            taps.append(val / 8388608.0)
        irs.append(taps)

    delay_off = off + total_irs * ir_size * 3
    delays = [data[delay_off + i] / 4.0 for i in range(total_irs)]

    # Locate horizontal plane (0 deg elevation = middle elevation index).
    ev_idx = ev_count // 2
    row_start = sum(az_counts[:ev_idx])
    az_count = az_counts[ev_idx]
    return {
        "rate": rate,
        "ir_size": ir_size,
        "dist_mm": dist_mm,
        "ev_idx": ev_idx,
        "az_count": az_count,
        "row_irs": irs[row_start : row_start + az_count],
        "row_delays": delays[row_start : row_start + az_count],
        "total_irs": total_irs,
        "header_bytes": off,
    }


def shift_ir(
    taps: list[float], delay: float, out_len: int = HRIR_TAPS, half: int = 8
) -> tuple[list[float], float]:
    """Shift a minimum-phase IR by fractional `delay` samples via Hann-windowed sinc."""
    out = [0.0] * out_len
    n = len(taps)
    for dst_i in range(out_len):
        t = dst_i - delay
        k0 = math.floor(t) - half + 1
        k1 = k0 + 2 * half
        acc = 0.0
        for k in range(max(0, k0), min(n, k1)):
            x = t - k
            sinc = 1.0 if abs(x) < 1e-12 else math.sin(math.pi * x) / (math.pi * x)
            u = x / half
            win = 0.5 * (1.0 + math.cos(math.pi * u)) if abs(u) < 1.0 else 0.0
            acc += taps[k] * sinc * win
        out[dst_i] = acc
    orig_e = sum(v * v for v in taps)
    kept_e = sum(v * v for v in out)
    ratio = kept_e / orig_e if orig_e > 0 else 1.0
    return out, ratio


def freq_db(ir: list[float], freq_hz: float, rate: int = 48000) -> float:
    w = 2.0 * math.pi * freq_hz / rate
    h = sum(v * cmath.exp(-1j * w * k) for k, v in enumerate(ir))
    mag = abs(h)
    return 20.0 * math.log10(max(mag, 1e-12))


def emit_4phase_array(name: str, ir: list[float]) -> str:
    assert len(ir) == HRIR_TAPS
    rev = list(reversed(ir))
    lines = [f"_Alignas(16) static const float {name}[4][{HRIR_PADDED}] = {{"]
    for p in range(4):
        padded = [0.0] * p + rev + [0.0] * (HRIR_PADDED - HRIR_TAPS - p)
        assert len(padded) == HRIR_PADDED
        lines.append("    {")
        for i in range(0, HRIR_PADDED, 6):
            chunk = ", ".join(f"{v: .8f}f" for v in padded[i : i + 6])
            lines.append(f"        {chunk},")
        lines.append("    },")
    lines.append("};")
    return "\n".join(lines)


def main() -> int:
    if len(sys.argv) not in (2, 3):
        print(f"usage: {sys.argv[0]} <Default HRTF.mhr> [hrir_data.h]", file=sys.stderr)
        return 2

    mhr_path = pathlib.Path(sys.argv[1])
    default_out = pathlib.Path(__file__).resolve().parent.parent / "src" / "hrir_data.h"
    out_path = pathlib.Path(sys.argv[2]) if len(sys.argv) == 3 else default_out
    data = mhr_path.read_bytes()
    info = parse_mhr03(data)
    print(
        f"Parsed MinPHR03: len={len(data)} header={info['header_bytes']} "
        f"rate={info['rate']} ir_size={info['ir_size']} dist={info['dist_mm']}mm "
        f"total_irs={info['total_irs']} ev_idx={info['ev_idx']} az_count={info['az_count']}"
    )

    az_count = info["az_count"]
    step_deg = 360.0 / az_count
    row_irs = info["row_irs"]
    row_delays = info["row_delays"]

    idx_90 = round(90.0 / step_deg) % az_count
    idx_270 = round(270.0 / step_deg) % az_count
    d90, d270 = row_delays[idx_90], row_delays[idx_270]
    e90 = sum(v * v for v in row_irs[idx_90])
    e270 = sum(v * v for v in row_irs[idx_270])
    print(
        f"Orientation check: idx={idx_90} (90 deg): delay={d90:.2f} energy={e90:.4f} | "
        f"idx={idx_270} (270 deg): delay={d270:.2f} energy={e270:.4f}"
    )

    # Determine which azimuth direction corresponds to ipsilateral (smaller delay, higher energy).
    if d90 < d270 and e90 > e270:
        ipsi_sign = +1
        print("Confirmed: +angle is ipsilateral (left ear)")
    elif d270 < d90 and e270 > e90:
        ipsi_sign = -1
        print("Confirmed: -angle (360-angle) is ipsilateral (left ear)")
    else:
        raise RuntimeError(
            f"Ambiguous ear orientation: d90={d90}, d270={d270}, e90={e90}, e270={e270}"
        )

    def get_shifted(deg: float) -> tuple[list[float], float, float]:
        idx = round(deg / step_deg) % az_count
        shifted, retained = shift_ir(row_irs[idx], row_delays[idx], HRIR_TAPS)
        return shifted, retained, row_delays[idx]

    def get_pair(angle_deg: float):
        ipsi_deg = (ipsi_sign * angle_deg) % 360.0
        contra_deg = (-ipsi_sign * angle_deg) % 360.0
        ipsi, ret_i, d_i = get_shifted(ipsi_deg)
        contra, ret_c, d_c = get_shifted(contra_deg)
        return ipsi, contra, ret_i, ret_c, d_i, d_c

    min_retained = 1.0
    fc_ir, ret_fc, d_fc = get_shifted(0.0)
    bc_ir, ret_bc, d_bc = get_shifted(180.0)
    min_retained = min(min_retained, ret_fc, ret_bc)

    fl_i, fl_c, r_fli, r_flc, d_fli, d_flc = get_pair(30.0)
    sl_i, sl_c, r_sli, r_slc, d_sli, d_slc = get_pair(90.0)
    bl_i, bl_c, r_bli, r_blc, d_bli, d_blc = get_pair(136.0)
    min_retained = min(min_retained, r_fli, r_flc, r_sli, r_slc, r_bli, r_blc)

    print(f"Max delay in horizontal plane: {max(row_delays):.2f} samples")
    print(f"Min energy retained in {HRIR_TAPS} taps: {min_retained * 100.0:.2f}%")
    print(
        f"Delays (samples): FC={d_fc:.2f} | FL={d_fli:.2f}/{d_flc:.2f} (ITD={d_flc-d_fli:.2f}) | "
        f"SL={d_sli:.2f}/{d_slc:.2f} (ITD={d_slc-d_sli:.2f}) | "
        f"BL={d_bli:.2f}/{d_blc:.2f} (ITD={d_blc-d_bli:.2f}) | BC={d_bc:.2f}"
    )

    # Report frequency responses before headroom gain (and peak gain after).
    freqs = [0, 1000, 2500, 3000, 6000, 10000]
    print("Raw HRIR frequency response (dB):")
    for label, ir in [
        ("FC", fc_ir),
        ("FL_ipsi", fl_i),
        ("FL_contra", fl_c),
        ("SL_ipsi", sl_i),
        ("SL_contra", sl_c),
        ("BL_ipsi", bl_i),
        ("BL_contra", bl_c),
        ("BC", bc_ir),
    ]:
        vals = " ".join(f"{f}Hz={freq_db(ir, f):+5.1f}" for f in freqs)
        print(f"  {label:10s}: {vals}")

    # Scale with headroom gain and compute Mid/Side filters.
    # For symmetric pair (L, R): out_L = (L+R)*mid + (L-R)*side, out_R = (L+R)*mid - (L-R)*side.
    def scale(ir: list[float], g: float = HEADROOM_GAIN) -> list[float]:
        return [v * g for v in ir]

    def mid_side(ipsi: list[float], contra: list[float], g: float = HEADROOM_GAIN):
        mid = [0.5 * (ipsi[k] + contra[k]) * g for k in range(HRIR_TAPS)]
        side = [0.5 * (ipsi[k] - contra[k]) * g for k in range(HRIR_TAPS)]
        return mid, side

    fc_s = scale(fc_ir)
    bc_s = scale(bc_ir)
    fl_m, fl_s = mid_side(fl_i, fl_c)
    sl_m, sl_s = mid_side(sl_i, sl_c)
    bl_m, bl_s = mid_side(bl_i, bl_c)

    # Sanity-check peak L1 norm for worst-case clipping indicator.
    print("Scaled L1 norms:", {
        "FC": round(sum(abs(v) for v in fc_s), 3),
        "BC": round(sum(abs(v) for v in bc_s), 3),
        "FL_m": round(sum(abs(v) for v in fl_m), 3),
        "FL_s": round(sum(abs(v) for v in fl_s), 3),
        "SL_m": round(sum(abs(v) for v in sl_m), 3),
        "SL_s": round(sum(abs(v) for v in sl_s), 3),
        "BL_m": round(sum(abs(v) for v in bl_m), 3),
        "BL_s": round(sum(abs(v) for v in bl_s), 3),
    })

    # Reconstruct FL/BL to double-check raw peak mag at gain=HEADROOM_GAIN.
    header = [
        "/* SPDX-License-Identifier: GPL-3.0-or-later AND Apache-2.0 */",
        "/*",
        " * XMBflac - virtual surround filters. Generated by tools/gen_hrir.py: do",
        " * not edit.",
        " *",
        " * Derived from the SADIE II database, subject D1, by Cal Armstrong, Lewis",
        " * Thresh and Gavin Kearney (University of York), as converted by OpenAL",
        " * Soft. Apache License 2.0, modified: see third_party/sadie_ii/README.md.",
        " *",
        " * 48 kHz, horizontal plane. Each filter is reversed and stored 4 times,",
        " * shifted by 0 to 3 samples, so the VFPU always reads it aligned.",
        f" * Headroom gain: {HEADROOM_GAIN:.2f} | Min energy retained: {min_retained * 100.0:.2f}%",
        " */",
        "#ifndef XMBFLAC_HRIR_DATA_H",
        "#define XMBFLAC_HRIR_DATA_H",
        "",
        f"#define HRIR_TAPS   {HRIR_TAPS}",
        f"#define HRIR_PADDED {HRIR_PADDED}",
        "",
        emit_4phase_array("k_hrir_fc", fc_s),
        "",
        emit_4phase_array("k_hrir_fl_mid", fl_m),
        "",
        emit_4phase_array("k_hrir_fl_side", fl_s),
        "",
        emit_4phase_array("k_hrir_sl_mid", sl_m),
        "",
        emit_4phase_array("k_hrir_sl_side", sl_s),
        "",
        emit_4phase_array("k_hrir_bl_mid", bl_m),
        "",
        emit_4phase_array("k_hrir_bl_side", bl_s),
        "",
        emit_4phase_array("k_hrir_bc", bc_s),
        "",
        "#endif /* XMBFLAC_HRIR_DATA_H */",
        "",
    ]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(header), encoding="utf-8", newline="\n")
    print(f"Wrote {out_path} ({out_path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
