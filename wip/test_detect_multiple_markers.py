#!/usr/bin/env python3
"""Synthetic sanity check for detect_multiple_markers (Option B)."""
from __future__ import annotations

import os
import tempfile

import numpy as np
from scipy.io import wavfile

from find_pps_edge import detect_multiple_markers

FS = 240_000  # keep test fast (10x slower than 2.4M still fine for spacing)


def _make_cal_wav(path: str, pulse_starts_s, pulse_width_s=0.100, duration_s=4.0, settling_s=0.05):
    n = int(duration_s * FS)
    # Quiet baseline power ~1.0 as I=1,Q=0 → power 1; dips to ~0
    i = np.ones(n, dtype=np.float32)
    q = np.zeros(n, dtype=np.float32)
    # Settling pulse early (wrong width)
    s0 = int(0.2 * FS)
    s1 = s0 + int(settling_s * FS)
    i[s0:s1] = 0.0
    for t0 in pulse_starts_s:
        a = int(t0 * FS)
        b = a + int(pulse_width_s * FS)
        i[a:b] = 0.0
    stereo = np.column_stack([i, q])
    # PCM16 scale
    pcm = (stereo * 20000).astype(np.int16)
    wavfile.write(path, FS, pcm)


def main() -> int:
    pulse_starts = [1.0, 2.0, 3.0]  # TOW-aligned RF falling edges in file time
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, "cal.wav")
        _make_cal_wav(path, pulse_starts)
        first_tow = 1_700_000_001
        r = detect_multiple_markers(
            path,
            expected_pulses=3,
            first_tow_unix_s=first_tow,
            skip_leading_sec=0.4,
            quiet_tail_sec=0.4,
            guard_sec=0.4,
            use_refined_min=False,
            refine_mode="none",
        )
        markers = r["markers"]
        print("markers", [(m["tow_unix_s"], m["marker_sample_in_file"], m["width_estimate_sec"]) for m in markers])
        print("fs_eff", r["fs_effective_hz"], "ppm", r["fs_residual_ppm"], "notes", r["notes"])
        assert len(markers) >= 2, markers
        # Spacing ~1.0 s in samples
        if len(markers) >= 2:
            ds = markers[1]["marker_sample_in_file"] - markers[0]["marker_sample_in_file"]
            assert abs(ds - FS) < FS * 0.02, ds
        if r["fs_effective_hz"] is not None:
            assert abs(r["fs_effective_hz"] - FS) / FS < 1e-3, r["fs_effective_hz"]
        print("OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
