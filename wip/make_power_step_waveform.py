#!/usr/bin/env python3
"""
Build a mono piecewise-constant WAV from mean/min instantaneous power (I^2+Q^2)
taken from a stereo IQ recording.

Segment pattern (same mean/min used cyclically):

  mean 0.010 s → min 0.015 s → mean 0.035 s → min 0.015 s →
  mean 0.035 s → min 0.015 s → mean 0.010 s

Output is PCM int32 mono so numeric levels fit typical mean/min (~1e6).
"""

from __future__ import annotations

import argparse
import sys

import numpy as np
from scipy.io import wavfile

# (duration_seconds, uses_mean_not_min)
STEP_PATTERN = [
    (0.010, True),
    (0.015, False),
    (0.035, True),
    (0.015, False),
    (0.035, True),
    (0.015, False),
    (0.010, True),
]


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="IQ power mean/min step waveform writer")
    p.add_argument(
        "iq_wav",
        nargs="?",
        default="1777773673_1777773678.wav",
        help="Stereo IQ WAV used to estimate mean/min power",
    )
    p.add_argument(
        "-o",
        "--output",
        default="power_step_waveform.wav",
        help="Output mono WAV path",
    )
    p.add_argument(
        "--rate",
        type=int,
        default=48_000,
        help="Sample rate for the synthesized waveform (Hz)",
    )
    p.add_argument(
        "--start-sec",
        type=float,
        default=0.0,
        help="Start time into the IQ recording for stats (seconds)",
    )
    p.add_argument(
        "--duration-sec",
        type=float,
        default=None,
        help="Segment length for stats (seconds); default: whole file from start",
    )
    return p.parse_args()


def power_mean_min_from_iq(path: str, start_sec: float, duration_sec: float | None) -> tuple[float, float, int, int]:
    fs, data = wavfile.read(path)
    if data.ndim != 2 or data.shape[1] != 2:
        raise ValueError(f"expected stereo IQ WAV (2 channels), got shape {data.shape}")

    n_total = data.shape[0]
    t0 = int(max(0, round(start_sec * fs)))
    if t0 >= n_total:
        raise ValueError("--start-sec is past end of file")

    if duration_sec is None:
        t1 = n_total
    else:
        t1 = min(n_total, t0 + int(round(duration_sec * fs)))

    segment = data[t0:t1]
    i = segment[:, 0].astype(np.float32)
    q = segment[:, 1].astype(np.float32)
    power = i * i + q * q
    n = power.shape[0]
    if n == 0:
        raise ValueError("empty IQ segment")

    return float(np.mean(power)), float(np.min(power)), n, int(fs)


def build_step_waveform(sample_rate: int, p_mean: float, p_min: float) -> np.ndarray:
    parts: list[np.ndarray] = []
    for dur, use_mean in STEP_PATTERN:
        n = max(1, int(round(float(dur) * sample_rate)))
        level = p_mean if use_mean else p_min
        clipped = np.clip(np.rint(level), -(2**31), 2**31 - 1)
        parts.append(np.full(n, clipped, dtype=np.int32))
    return np.concatenate(parts)


def main() -> int:
    args = parse_args()
    try:
        p_mean, p_min, n_stats, fs_iq = power_mean_min_from_iq(
            args.iq_wav, args.start_sec, args.duration_sec
        )
    except FileNotFoundError:
        print(f"ERROR: file not found: {args.iq_wav}", file=sys.stderr)
        return 1
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    except Exception as exc:  # pragma: no cover
        print(f"ERROR: could not read IQ WAV: {exc}", file=sys.stderr)
        return 1

    print(
        f"IQ stats (fs={fs_iq} Hz, {n_stats} samples): "
        f"mean_power={p_mean:.6g}  min_power={p_min:.6g}"
    )

    y = build_step_waveform(args.rate, p_mean, p_min)
    total_sec = y.shape[0] / args.rate
    print(
        f"Writing {args.output}: rate={args.rate} Hz, samples={y.shape[0]}, "
        f"duration≈{total_sec:.6f} s, int32 mono"
    )

    wavfile.write(args.output, args.rate, y)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
