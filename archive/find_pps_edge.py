#!/usr/bin/env python3
"""
Read a stereo IQ WAV (I = channel 0, Q = channel 1), compute instantaneous power
I^2 + Q^2, and plot vs time. The figure includes a top panel with the I channel.

Large files are summarized for plotting by averaging power into time bins
(--plot-points) so the figure stays responsive.

Also overlays a piecewise-constant reference from mean/min power (same segment),
starting at t=0 (elapsed time from the start of the loaded segment).

Slides that reference (linear power vs IQ rate) across the tail of the segment:
starting when the reference begins at (--align-tail-sec before the trace end),
then advancing one sample until the reference ends exactly at the trace end.
Plots L1 alignment error sum(|reference − IQ_power|) over each aligned window
vs reference start time.
"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime, timedelta, timezone
from typing import Any

import numpy as np
from scipy.io import wavfile

# (duration_seconds, value_is_mean_not_min) — single 1 Hz GPS PPS pulse,
# 100 ms wide (10% duty) framed by ``mean`` (no PIN) on either side.
#
# Why this exact shape:
#   * ``min`` width must equal the actual pulse width (100 ms at 10% duty)
#     so the L1 score is a sharp V at one alignment, not a flat-bottomed
#     valley (which a too-narrow template produces — see notes in
#     CLIENT_RECEIVER_PROCESSING_UPLOAD_ARCHITECTURE.md / earlier debug runs).
#   * 150 ms ``mean`` framing on each side gives strong "outside the pulse"
#     context. Combined with the recorder closing the file ~0.4 s after the
#     TOW-aligned pulse falling edge, this template can only fit one location
#     in the searched tail and cannot accidentally lock onto the partial
#     "settling" pulse that the u-blox emits when alignToTow is engaged
#     mid-period (see PPS-on state machine in rtl_wavetrap_snr.py).
STEP_PATTERN = [
    (0.150, True),
    (0.100, False),
    (0.150, True),
]
# Marker = sample at the falling edge of RF = rising edge of GPS pulse = TOW.
MARKER_OFFSET_SEC = 0.150

# Shared defaults for tail-only PPS detection (CLI, detect_marker_time API, process_recording).
DEFAULT_TAIL_SEC = 1.0
DEFAULT_ALIGN_TAIL_SEC = 1.0
DEFAULT_FIT_HALF_WINDOW = 400
DEFAULT_REFINE_MODE = "none"
DEFAULT_REFINE_WINDOW_MS = 40.0
DEFAULT_USE_REFINED_MIN = True


def reference_power_series(fs_hz: float, p_mean: float, p_min: float) -> np.ndarray:
    """Piecewise constants in linear I^2+Q^2 units, one sample per IQ tick."""
    parts: list[np.ndarray] = []
    for dur, use_mean in STEP_PATTERN:
        ns = max(1, int(round(float(dur) * fs_hz)))
        val = p_mean if use_mean else p_min
        parts.append(np.full(ns, val, dtype=np.float64))
    return np.concatenate(parts)


def sliding_window_sums(x: np.ndarray, win: int) -> np.ndarray:
    """For each start t, sum x[t : t+win]. Length len(x) - win + 1."""
    c = np.concatenate((np.zeros(1, dtype=np.float64), np.cumsum(x, dtype=np.float64)))
    return c[win:] - c[:-win]


def tail_slide_l1_errors(
    power64: np.ndarray,
    fs_hz: float,
    p_mean: float,
    p_min: float,
    first_start: int,
    last_start: int,
) -> np.ndarray:
    """
    For each reference start s in [first_start, last_start],
    return sum_k |ref[k] - power64[s+k]| with ref from STEP_PATTERN at fs_hz.
    """
    n = power64.shape[0]
    adv_mean = np.abs(p_mean - power64)
    adv_min = np.abs(p_min - power64)
    ws_mean_cache: dict[int, np.ndarray] = {}
    ws_min_cache: dict[int, np.ndarray] = {}
    n_out = last_start - first_start + 1
    out = np.zeros(n_out, dtype=np.float64)
    sj = 0
    for dur, use_mean in STEP_PATTERN:
        nj = max(1, int(round(float(dur) * fs_hz)))
        if use_mean:
            if nj not in ws_mean_cache:
                ws_mean_cache[nj] = sliding_window_sums(adv_mean, nj)
            ws = ws_mean_cache[nj]
        else:
            if nj not in ws_min_cache:
                ws_min_cache[nj] = sliding_window_sums(adv_min, nj)
            ws = ws_min_cache[nj]
        qs = np.arange(first_start, last_start + 1, dtype=np.int64) + sj
        out += ws[qs]
        sj += nj
    return out


def refine_minimum_quadratic_window(
    y: np.ndarray, k0: int, half_window: int
) -> tuple[float, float, np.ndarray | None, np.ndarray | None]:
    """
    Fit y with a quadratic over a window centered at k0 and return its vertex.
    Returns (k_refined, y_refined, x_fit_abs, y_fit_curve).
    Falls back to (k0, y[k0], None, None) if the fit is not well-conditioned.
    """
    n = y.shape[0]
    hw = max(1, int(half_window))
    lo = max(0, k0 - hw)
    hi = min(n - 1, k0 + hw)
    if hi - lo + 1 < 3:
        return float(k0), float(y[k0]), None, None

    x = np.arange(lo, hi + 1, dtype=np.float64) - float(k0)
    yw = y[lo : hi + 1].astype(np.float64)

    try:
        a, b, c = np.polyfit(x, yw, 2)
    except Exception:
        return float(k0), float(y[k0]), None, None

    if not np.isfinite(a) or not np.isfinite(b) or not np.isfinite(c) or a <= 0.0:
        return float(k0), float(y[k0]), None, None

    x_vertex = -b / (2.0 * a)
    x_vertex = float(np.clip(x_vertex, x[0], x[-1]))
    y_vertex = float(a * x_vertex * x_vertex + b * x_vertex + c)

    x_fit = np.linspace(x[0], x[-1], 401, dtype=np.float64)
    y_fit = a * x_fit * x_fit + b * x_fit + c
    return float(k0) + x_vertex, y_vertex, float(k0) + x_fit, y_fit


# Py3.7: typing.Literal is 3.8+; use str and validate at argparse / call sites.
RefineMode = str


def refine_minimum_piecewise_linear(
    y: np.ndarray,
    k0: int,
    *,
    half_window_samples: int,
    gap_half_samples: int,
    min_points_per_arm: int = 32,
) -> tuple[float, float, dict[str, Any] | None]:
    """
    Refine L1 argmin by intersecting two least-squares lines fit to the left
    and right arms of the V-shaped score vs shift index. The L1 slide score is
    often piecewise-linear near the optimum; a parabola is a poor local model.

    Excludes samples within ``gap_half_samples`` of ``k0`` so the flat noisy
    bottom of the valley does not distort the slopes.

    Returns (k_refined, y_at_intersection, plot_dict) where plot_dict has keys
    ``left_k``, ``left_y``, ``right_k``, ``right_y`` (1-D arrays in absolute
    index space into ``y``) for visualization, or None on fallback to k0.
    """
    n = int(y.shape[0])
    hw = max(gap_half_samples + min_points_per_arm + 2, int(half_window_samples))
    gap = max(1, int(gap_half_samples))

    lo = max(0, k0 - hw)
    hi = min(n - 1, k0 + hw)
    gap = max(1, int(gap_half_samples))
    # Shrink gap until both arms lie inside [lo, hi] and have enough points
    # (near file edges a large gap can make hi_left < lo in one step).
    while gap >= 1:
        hi_left = k0 - gap - 1
        lo_right = k0 + gap
        if (
            hi_left >= lo
            and lo_right <= hi
            and hi_left - lo + 1 >= min_points_per_arm
            and hi - lo_right + 1 >= min_points_per_arm
        ):
            break
        if gap == 1:
            return float(k0), float(y[k0]), None
        gap = max(1, gap // 2)

    i_left = np.arange(lo, hi_left + 1, dtype=np.float64)
    y_left = y[lo : hi_left + 1].astype(np.float64)
    i_right = np.arange(lo_right, hi + 1, dtype=np.float64)
    y_right = y[lo_right : hi + 1].astype(np.float64)

    try:
        m_l, b_l = np.polyfit(i_left, y_left, 1)
        m_r, b_r = np.polyfit(i_right, y_right, 1)
    except Exception:
        return float(k0), float(y[k0]), None

    if not all(np.isfinite([m_l, b_l, m_r, b_r])):
        return float(k0), float(y[k0]), None
    # Descending left arm, ascending right arm toward the minimum
    if m_l >= 0.0 or m_r <= 0.0:
        return float(k0), float(y[k0]), None

    denom = m_l - m_r
    if abs(denom) < 1e-18:
        return float(k0), float(y[k0]), None

    k_star = (b_r - b_l) / denom
    k_star = float(np.clip(k_star, float(lo), float(hi)))
    y_star = float(m_l * k_star + b_l)

    left_plot_k = np.linspace(float(lo), float(hi_left), max(2, hi_left - lo + 1), dtype=np.float64)
    left_plot_y = m_l * left_plot_k + b_l
    right_plot_k = np.linspace(float(lo_right), float(hi), max(2, hi - lo_right + 1), dtype=np.float64)
    right_plot_y = m_r * right_plot_k + b_r

    plot_dict: dict[str, Any] = {
        "kind": "piecewise_linear",
        "left_k": left_plot_k,
        "left_y": left_plot_y,
        "right_k": right_plot_k,
        "right_y": right_plot_y,
        "k_intersection": k_star,
        "y_intersection": y_star,
        "m_left": float(m_l),
        "b_left": float(b_l),
        "m_right": float(m_r),
        "b_right": float(b_r),
    }
    return k_star, y_star, plot_dict


def refine_l1_minimum(
    y: np.ndarray,
    k0: int,
    *,
    fs_hz: float,
    mode: RefineMode,
    refine_window_ms: float,
) -> tuple[float, float, dict[str, Any] | None]:
    """
    Dispatch L1 refinement. ``refine_window_ms`` sets half-span in time for
    quadratic and piecewise-linear modes (converted to samples via ``fs_hz``).
    """
    if mode == "none":
        return float(k0), float(y[k0]), None

    half_w = max(3, int(round(float(refine_window_ms) * 1e-3 * float(fs_hz))))
    gap_samp = max(1, int(round(0.001 * float(fs_hz))))  # ~1 ms dead zone each side of k0

    if mode == "quadratic":
        k_r, y_r, x_fit, y_fit = refine_minimum_quadratic_window(y, k0, half_w)
        if x_fit is None or y_fit is None:
            return k_r, y_r, None
        return k_r, y_r, {"kind": "quadratic", "k_plot": x_fit, "y_plot": y_fit}

    assert mode == "piecewise_linear"
    return refine_minimum_piecewise_linear(
        y,
        k0,
        half_window_samples=half_w,
        gap_half_samples=gap_samp,
    )


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Plot IQ WAV power (I^2 + Q^2)")
    p.add_argument(
        "wav_path",
        nargs="?",
        default="1777773673_1777773678.wav",
        help="Path to stereo IQ WAV (default: 1777773673_1777773678.wav)",
    )
    p.add_argument(
        "--start-sec",
        type=float,
        default=0.0,
        help="Start time into the recording (seconds) [used with --full-file or explicit window]",
    )
    p.add_argument(
        "--duration-sec",
        type=float,
        default=None,
        help="Length of segment to load (seconds) [used with --full-file or explicit window]",
    )
    p.add_argument(
        "--tail-sec",
        type=float,
        default=DEFAULT_TAIL_SEC,
        help=(
            "Default segment length from end of file (seconds) when --full-file is not set. "
            "The recorder closes the file ~0.4 s after the TOW-aligned PPS pulse falling edge, "
            "so we only need to load the tail of the WAV around that pulse: 0.8 s gives the "
            "0.4-s template + ~0.4 s of slack on the leading side."
        ),
    )
    p.add_argument(
        "--full-file",
        action="store_true",
        help="Process the full file (or --start-sec/--duration-sec window) instead of default tail-only mode",
    )
    p.add_argument(
        "--plot-points",
        type=int,
        default=50_000,
        help="Number of time bins for the plot (power averaged per bin)",
    )
    p.add_argument(
        "--db",
        action="store_true",
        help="Plot 10*log10(power) instead of linear power",
    )
    p.add_argument(
        "--no-show",
        action="store_true",
        help="Do not open a plot window",
    )
    p.add_argument(
        "--save-png",
        action="store_true",
        help="Save plot PNG with second-level timestamp in filename",
    )
    p.add_argument(
        "--align-tail-sec",
        type=float,
        default=DEFAULT_ALIGN_TAIL_SEC,
        help=(
            "First reference alignment starts this many seconds before trace end. "
            "Recorder closes the file ~0.4 s after the TOW pulse falling edge, so the "
            "optimal template start sits ~0.55 s before the end. 0.7 s of slide range "
            "gives 0.3 s of search starts (= 0.7 minus the 0.4 s template length), which "
            "comfortably brackets the optimum and excludes the earlier 'settling' pulse."
        ),
    )
    p.add_argument(
        "--fit-half-window",
        type=int,
        default=DEFAULT_FIT_HALF_WINDOW,
        help=(
            "Legacy half-window (samples) for quadratic-only debugging when not using "
            "--refine-window-ms; the primary refinement uses --refine-window-ms."
        ),
    )
    p.add_argument(
        "--refine-mode",
        type=str,
        choices=("none", "quadratic", "piecewise_linear"),
        default=DEFAULT_REFINE_MODE,
        help=(
            "Sub-sample refinement of L1 discrete argmin: "
            "'none' uses discrete argmin only (default); "
            "'piecewise_linear' intersects LS lines on left/right arms of the V; "
            "'quadratic' fits a parabola over +/- --refine-window-ms."
        ),
    )
    p.add_argument(
        "--refine-window-ms",
        type=float,
        default=DEFAULT_REFINE_WINDOW_MS,
        help=(
            "Half-width in milliseconds for refinement fits on each side of the discrete L1 "
            "minimum (e.g. 40 ms matches ~half a 100 ms PPS pulse width at 1 Hz)."
        ),
    )
    p.add_argument(
        "--discrete-min",
        action="store_true",
        help="Use discrete L1 argmin for marker time (skip sub-sample refinement).",
    )
    p.add_argument(
        "--use-refined-min",
        action="store_true",
        help="Deprecated: refinement is on by default; use --discrete-min to disable.",
    )
    p.add_argument(
        "--pps-utc",
        type=str,
        default=None,
        help="UTC timestamp for a known PPS edge in this file (ISO-8601, e.g. 2026-05-07T02:53:10Z)",
    )
    p.add_argument(
        "--pps-sample-in-file",
        type=int,
        default=None,
        help="Sample index of that known PPS edge in file; default uses detected marker sample",
    )
    return p.parse_args()


def parse_utc_timestamp(value: str | datetime) -> datetime:
    """Parse UTC timestamp from datetime or ISO-8601 string."""
    if isinstance(value, datetime):
        dt = value
    else:
        s = value.strip()
        if s.endswith("Z"):
            s = s[:-1] + "+00:00"
        dt = datetime.fromisoformat(s)
    if dt.tzinfo is None:
        # Treat naive input as UTC to avoid local-time ambiguity.
        dt = dt.replace(tzinfo=timezone.utc)
    return dt.astimezone(timezone.utc)


def utc_iso_z(dt: datetime) -> str:
    return dt.astimezone(timezone.utc).isoformat(timespec="microseconds").replace("+00:00", "Z")


def detect_marker_time(
    wav_path: str,
    *,
    start_sec: float = 0.0,
    duration_sec: float | None = None,
    tail_sec: float = DEFAULT_TAIL_SEC,
    full_file: bool = False,
    align_tail_sec: float = DEFAULT_ALIGN_TAIL_SEC,
    fit_half_window: int = DEFAULT_FIT_HALF_WINDOW,
    use_refined_min: bool = DEFAULT_USE_REFINED_MIN,
    refine_mode: RefineMode = DEFAULT_REFINE_MODE,
    refine_window_ms: float = DEFAULT_REFINE_WINDOW_MS,
    marker_offset_sec: float = MARKER_OFFSET_SEC,
    pps_utc: str | datetime | None = None,
    pps_sample_in_file: int | None = None,
) -> dict[str, float | int | str | None]:
    """
    Callable API for other Python modules.
    Returns a dictionary with marker timing and supporting metadata.

    Defaults match the ``find_pps_edge.py`` CLI (see ``DEFAULT_*`` module constants).
    Sub-sample refinement is off by default (``refine_mode='none'``). Set
    ``refine_mode='piecewise_linear'`` or ``'quadratic'`` to refine the discrete
    L1 argmin. ``fit_half_window`` is retained for API compatibility but is only
    used for narrow quadratic experiments.
    """
    fs, data = wavfile.read(wav_path)
    if data.ndim != 2 or data.shape[1] != 2:
        raise ValueError(f"expected stereo IQ WAV (2 channels), got shape {data.shape}")

    n_total = int(data.shape[0])
    explicit_window = (start_sec != 0.0) or (duration_sec is not None)
    if (not full_file) and (not explicit_window):
        tail_samples = int(round(float(tail_sec) * fs))
        if tail_samples <= 0:
            raise ValueError("--tail-sec must be > 0")
        t1 = n_total
        t0 = max(0, n_total - tail_samples)
    else:
        t0 = int(max(0, round(start_sec * fs)))
        if t0 >= n_total:
            raise ValueError("--start-sec is past end of file")
        if duration_sec is None:
            t1 = n_total
        else:
            t1 = min(n_total, t0 + int(round(duration_sec * fs)))

    segment = data[t0:t1]
    if segment.shape[0] == 0:
        raise ValueError("empty segment")

    i = segment[:, 0].astype(np.float32)
    q = segment[:, 1].astype(np.float32)
    power = i * i + q * q
    p_mean = float(np.mean(power))
    p_min = float(np.min(power))

    ref = reference_power_series(float(fs), p_mean, p_min)
    l_ref = int(ref.shape[0])
    n = int(power.shape[0])
    if l_ref > n:
        return {
            "marker_time_sec": None,
            "marker_source": "none",
            "sample_rate_hz": int(fs),
            "segment_start_sample": int(t0),
            "segment_length_samples": n,
            "reason": "reference_longer_than_segment",
        }

    p64 = power.astype(np.float64)
    first_start = int(round(n - float(align_tail_sec) * fs))
    if first_start < 0:
        first_start = 0
    last_start = n - l_ref
    if first_start > last_start:
        return {
            "marker_time_sec": None,
            "marker_source": "none",
            "sample_rate_hz": int(fs),
            "segment_start_sample": int(t0),
            "segment_length_samples": n,
            "reason": "no_valid_alignment_range",
        }

    slide_scores_s = tail_slide_l1_errors(p64, float(fs), p_mean, p_min, first_start, last_start)
    k_min = int(np.argmin(slide_scores_s))
    t_l1_min = (float(first_start) + float(k_min)) / float(fs)

    eff_mode: RefineMode = refine_mode if use_refined_min else "none"
    k_ref, y_ref, _fit_bundle = refine_l1_minimum(
        slide_scores_s,
        k_min,
        fs_hz=float(fs),
        mode=eff_mode,
        refine_window_ms=float(refine_window_ms),
    )
    t_l1_min_refined = (float(first_start) + float(k_ref)) / float(fs)

    if use_refined_min and eff_mode != "none":
        marker_source = "refined"
        marker_base_sec = t_l1_min_refined
    else:
        marker_source = "discrete"
        marker_base_sec = t_l1_min
    marker_time_sec = marker_base_sec + float(marker_offset_sec)

    marker_sample_in_segment = int(round(marker_time_sec * float(fs)))
    marker_sample_in_file = int(t0 + marker_sample_in_segment)

    file_start_utc_str: str | None = None
    marker_utc_str: str | None = None
    pps_utc_str: str | None = None
    pps_sample_anchor: int | None = None
    if pps_utc is not None:
        pps_dt = parse_utc_timestamp(pps_utc)
        pps_utc_str = utc_iso_z(pps_dt)
        pps_sample_anchor = (
            int(pps_sample_in_file) if pps_sample_in_file is not None else marker_sample_in_file
        )
        file_start_dt = pps_dt - timedelta(seconds=float(pps_sample_anchor) / float(fs))
        marker_dt = file_start_dt + timedelta(seconds=float(marker_sample_in_file) / float(fs))
        file_start_utc_str = utc_iso_z(file_start_dt)
        marker_utc_str = utc_iso_z(marker_dt)

    return {
        "marker_time_sec": float(marker_time_sec),
        "marker_base_time_sec": float(marker_base_sec),
        "marker_source": marker_source,
        "l1_min_time_sec": float(t_l1_min),
        "l1_min_refined_time_sec": float(t_l1_min_refined),
        "tail_sec": float(tail_sec),
        "align_tail_sec": float(align_tail_sec),
        "fit_half_window": int(fit_half_window),
        "refine_mode": eff_mode,
        "refine_window_ms": float(refine_window_ms),
        "use_refined_min": bool(use_refined_min),
        "sample_rate_hz": int(fs),
        "segment_start_sample": int(t0),
        "segment_length_samples": n,
        "marker_sample_in_segment": marker_sample_in_segment,
        "marker_sample_in_file": marker_sample_in_file,
        "mean_power": p_mean,
        "min_power": p_min,
        "pps_utc": pps_utc_str,
        "pps_sample_anchor_in_file": pps_sample_anchor,
        "file_start_utc": file_start_utc_str,
        "marker_utc": marker_utc_str,
    }


def main() -> int:
    args = parse_args()
    try:
        fs, data = wavfile.read(args.wav_path)
    except FileNotFoundError:
        print(f"ERROR: file not found: {args.wav_path}", file=sys.stderr)
        return 1
    except Exception as exc:  # pragma: no cover
        print(f"ERROR: could not read WAV: {exc}", file=sys.stderr)
        return 1

    if data.ndim != 2 or data.shape[1] != 2:
        print(
            f"ERROR: expected stereo IQ WAV (2 channels), got shape {data.shape}",
            file=sys.stderr,
        )
        return 1

    n_total = data.shape[0]
    explicit_window = (args.start_sec != 0.0) or (args.duration_sec is not None)
    if (not args.full_file) and (not explicit_window):
        tail_samples = int(round(float(args.tail_sec) * fs))
        if tail_samples <= 0:
            print("ERROR: --tail-sec must be > 0", file=sys.stderr)
            return 1
        t1 = n_total
        t0 = max(0, n_total - tail_samples)
        print(
            f"Default tail-only mode: using last {(t1 - t0)/float(fs):.6f} s "
            f"({t1 - t0} samples)"
        )
    else:
        t0 = int(max(0, round(args.start_sec * fs)))
        if t0 >= n_total:
            print("ERROR: --start-sec is past end of file", file=sys.stderr)
            return 1
        if args.duration_sec is None:
            t1 = n_total
        else:
            t1 = min(n_total, t0 + int(round(args.duration_sec * fs)))

    segment = data[t0:t1]
    i = segment[:, 0].astype(np.float32)
    q = segment[:, 1].astype(np.float32)
    power = i * i + q * q

    n = power.shape[0]
    if n == 0:
        print("ERROR: empty segment", file=sys.stderr)
        return 1

    p_mean = float(np.mean(power))
    p_min = float(np.min(power))
    print(f"Power (I^2 + Q^2) over {n} samples: mean={p_mean:.6g}  min={p_min:.6g}")

    n_bins = max(1, min(args.plot_points, n))
    bin_edges = (np.arange(n_bins + 1, dtype=np.int64) * n // n_bins).copy()
    bin_edges[-1] = n
    cs = np.concatenate((np.zeros(1, dtype=np.float64), np.cumsum(power, dtype=np.float64)))
    counts = np.diff(bin_edges).astype(np.float64)
    counts = np.maximum(counts, 1.0)
    binned = (cs[bin_edges[1:]] - cs[bin_edges[:-1]]) / counts
    ci = np.concatenate((np.zeros(1, dtype=np.float64), np.cumsum(i.astype(np.float64))))
    i_binned = (ci[bin_edges[1:]] - ci[bin_edges[:-1]]) / counts

    # Elapsed time from start of loaded segment (t=0 at segment beginning)
    t_center = (bin_edges[:-1] + bin_edges[1:]) * 0.5 / fs

    if args.db:
        y = 10.0 * np.log10(binned + 1e-30)
        ylabel = "Power (dB, arbitrary)"
    else:
        y = binned
        ylabel = "Power (I^2 + Q^2)"

    t_step: list[float] = []
    y_step: list[float] = []
    t_cur = 0.0
    for dur, use_mean in STEP_PATTERN:
        level = p_mean if use_mean else p_min
        if args.db:
            level = 10.0 * np.log10(level + 1e-30)
        t_end = t_cur + float(dur)
        t_step.extend((t_cur, t_end))
        y_step.extend((level, level))
        t_cur = t_end

    ref = reference_power_series(float(fs), p_mean, p_min)
    l_ref = ref.shape[0]
    slide_scores_s: np.ndarray | None = None
    slide_t_s: np.ndarray | None = None
    t_fit_curve: np.ndarray | None = None
    y_fit_curve: np.ndarray | None = None
    fit_bundle: dict[str, Any] | None = None
    t_l1_min: float | None = None
    t_l1_min_refined: float | None = None
    y_l1_min: float | None = None
    y_l1_min_refined: float | None = None
    marker_source = "discrete"
    t_marker: float | None = None
    marker_sample_in_file: int | None = None
    if l_ref > n:
        print(
            f"WARN: reference length ({l_ref} samples) exceeds segment ({n}); "
            "skip sliding subtraction plot",
            file=sys.stderr,
        )
    else:
        p64 = power.astype(np.float64)
        first_start = int(round(n - float(args.align_tail_sec) * fs))
        last_start = n - l_ref
        if first_start < 0:
            print(
                f"WARN: align tail {args.align_tail_sec}s needs ≥{args.align_tail_sec}s of data; "
                f"clamping first start from {first_start} to 0",
                file=sys.stderr,
            )
            first_start = 0
        if first_start > last_start:
            print(
                f"WARN: no valid alignments (first_start={first_start} > last_start={last_start}); "
                "skip sliding subtraction plot",
                file=sys.stderr,
            )
        else:
            slide_scores_s = tail_slide_l1_errors(
                p64, float(fs), p_mean, p_min, first_start, last_start
            )
            slide_t_s = np.arange(first_start, last_start + 1, dtype=np.float64) / float(fs)
            k_min = int(np.argmin(slide_scores_s))
            t_l1_min = float(slide_t_s[k_min])
            y_l1_min = float(slide_scores_s[k_min])

            use_refined_marker = (
                not args.discrete_min
                and args.refine_mode != "none"
            )
            k_ref, y_ref, fit_bundle = refine_l1_minimum(
                slide_scores_s,
                k_min,
                fs_hz=float(fs),
                mode=args.refine_mode,
                refine_window_ms=float(args.refine_window_ms),
            )
            t_l1_min_refined = (float(first_start) + float(k_ref)) / float(fs)
            y_l1_min_refined = float(y_ref)

            if fit_bundle is not None and fit_bundle.get("kind") == "quadratic":
                k_plot = fit_bundle["k_plot"]
                y_fit_curve = fit_bundle["y_plot"]
                t_fit_curve = (float(first_start) + k_plot) / float(fs)

            if use_refined_marker:
                t_marker = t_l1_min_refined + MARKER_OFFSET_SEC
                marker_source = "refined"
            else:
                t_marker = t_l1_min + MARKER_OFFSET_SEC
                marker_source = "discrete"
            s_min = first_start + k_min
            marker_sample_in_file = int(t0 + int(round(float(t_marker) * float(fs))))
            print(
                f"Sliding L1 error sum|ref-power|: L_ref={l_ref} samples, "
                f"starts {first_start}..{last_start} ({slide_scores_s.size} points)"
            )
            print(
                f"L1 minimum at ref start time t={t_l1_min:.9f} s from segment start "
                f"(IQ sample index {s_min})"
            )
            print(
                f"Refined L1 min ({args.refine_mode}, +/-{args.refine_window_ms:g} ms): "
                f"t={t_l1_min_refined:.9f} s, score={y_ref:.6g}"
            )
            if args.use_refined_min:
                print(
                    "NOTE: --use-refined-min is redundant (refinement is on by default); "
                    "use --discrete-min for the old discrete-only marker.",
                    file=sys.stderr,
                )
            print(
                f"Marker time ({marker_source} min + {MARKER_OFFSET_SEC:.3f}s) = "
                f"{t_marker:.9f} s"
            )
            print(f"Marker sample in file = {marker_sample_in_file}")

            if args.pps_utc is not None:
                try:
                    pps_dt = parse_utc_timestamp(args.pps_utc)
                except Exception as exc:
                    print(f"ERROR: invalid --pps-utc: {exc}", file=sys.stderr)
                    return 1
                pps_sample_anchor = (
                    int(args.pps_sample_in_file)
                    if args.pps_sample_in_file is not None
                    else marker_sample_in_file
                )
                assert pps_sample_anchor is not None and marker_sample_in_file is not None
                file_start_dt = pps_dt - timedelta(seconds=float(pps_sample_anchor) / float(fs))
                marker_dt = file_start_dt + timedelta(
                    seconds=float(marker_sample_in_file) / float(fs)
                )
                print(f"PPS UTC anchor = {utc_iso_z(pps_dt)}")
                print(f"PPS sample anchor in file = {pps_sample_anchor}")
                print(f"Estimated file start UTC = {utc_iso_z(file_start_dt)}")
                print(f"Detected marker UTC = {utc_iso_z(marker_dt)}")

    need_plot = (not args.no_show) or args.save_png
    if need_plot:
        import matplotlib.pyplot as plt

        has_slide = slide_scores_s is not None and slide_t_s is not None
        if has_slide:
            fig, (ax_i, ax_pwr, ax_bot) = plt.subplots(3, 1, figsize=(11, 9))
        else:
            fig, (ax_i, ax_pwr) = plt.subplots(2, 1, figsize=(11, 6))

        ax_i.plot(t_center, i_binned, lw=0.8, color="C0", label="I channel (binned)")
        ax_i.set_ylabel("I (channel 0)")
        ax_i.set_title(
            f"I channel: {args.wav_path}  fs={fs} Hz  samples={n}  "
            f"(file start +{args.start_sec:g} s)"
        )
        ax_i.grid(True, alpha=0.3)
        if t_marker is not None:
            ax_i.axvline(
                t_marker,
                color="C2",
                ls="--",
                lw=1.2,
                alpha=0.95,
                label=f"{marker_source} min + {MARKER_OFFSET_SEC:.3f}s ({t_marker:.4f} s)",
            )
        ax_i.legend(loc="upper right", fontsize=8)

        ax_pwr.plot(t_center, y, lw=0.8, label="IQ power (binned)")
        ax_pwr.plot(t_step, y_step, lw=1.4, color="C1", label="mean/min step ref")
        ax_pwr.set_ylabel(ylabel)
        ax_pwr.set_title("IQ power (I^2 + Q^2)")
        ax_pwr.grid(True, alpha=0.3)
        if t_marker is not None:
            ax_pwr.axvline(
                t_marker,
                color="C2",
                ls="--",
                lw=1.2,
                alpha=0.95,
                label=f"{marker_source} min + {MARKER_OFFSET_SEC:.3f}s ({t_marker:.4f} s)",
            )
        ax_pwr.legend(loc="upper right", fontsize=8)

        if has_slide:
            assert slide_scores_s is not None and slide_t_s is not None
            ax_bot.plot(slide_t_s, slide_scores_s, lw=0.9, color="C2", label="L1 score")
            if t_l1_min is not None and y_l1_min is not None:
                ax_bot.plot(
                    [t_l1_min],
                    [y_l1_min],
                    marker="o",
                    ms=4,
                    color="C0",
                    linestyle="None",
                    label=f"Discrete min ({t_l1_min:.6f} s)",
                )
            if t_l1_min_refined is not None and y_l1_min_refined is not None:
                ax_bot.plot(
                    [t_l1_min_refined],
                    [y_l1_min_refined],
                    marker="x",
                    ms=6,
                    mew=1.2,
                    color="C3",
                    linestyle="None",
                    label=f"Refined min ({t_l1_min_refined:.6f} s)",
                )
            if t_fit_curve is not None and y_fit_curve is not None:
                ax_bot.plot(
                    t_fit_curve,
                    y_fit_curve,
                    color="C3",
                    lw=1.1,
                    alpha=0.9,
                    label=f"Quadratic fit (+/-{args.refine_window_ms:g} ms)",
                )
            if (
                fit_bundle is not None
                and fit_bundle.get("kind") == "piecewise_linear"
                and "left_k" in fit_bundle
            ):
                lk = fit_bundle["left_k"]
                rk = fit_bundle["right_k"]
                ax_bot.plot(
                    (float(first_start) + lk) / float(fs),
                    fit_bundle["left_y"],
                    color="C4",
                    lw=2.0,
                    ls="--",
                    alpha=0.95,
                    label="Linear fit (left arm)",
                )
                ax_bot.plot(
                    (float(first_start) + rk) / float(fs),
                    fit_bundle["right_y"],
                    color="C5",
                    lw=2.0,
                    ls="--",
                    alpha=0.95,
                    label="Linear fit (right arm)",
                )
            if t_marker is not None:
                ax_bot.axvline(t_marker, color="C2", ls="--", lw=1.2, alpha=0.95)
            ax_bot.set_xlabel("Reference start time (s) from segment start")
            ax_bot.set_ylabel("Sum |ref - power| (L1 error)")
            ax_bot.set_title(
                f"Tail slide: first start at ≈{args.align_tail_sec:g} s before segment end, "
                "step +1 sample until ref end aligns with segment end"
            )
            ax_bot.grid(True, alpha=0.3)
            ax_bot.legend(loc="upper right", fontsize=8)
        else:
            ax_pwr.set_xlabel("Time (s) from segment start")

        fig.tight_layout()

        if args.save_png:
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            out = f"plot_iq_power_{ts}.png"
            fig.savefig(out, dpi=150)
            print(f"Saved {out}")
        if not args.no_show:
            plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
