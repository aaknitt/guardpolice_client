#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Shared RF channel plan + processing knobs for GuardPolice captures.

Resolves single- or multi-frequency listen lists, LO placement, per-channel
mix offsets, and optional channelize/SNR efficiency settings from config.json.
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from typing import Any, TypeVar

from get_ch_bw_from_wav import channelizer_name

ArrayLike = TypeVar("ArrayLike")

_CLIENT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _cfg_recordings_dir(cfg: dict[str, Any] | None) -> str | None:
    """Optional ``recordings_dir`` from config (absolute, ``~/…``, or relative)."""
    if not cfg:
        return None
    raw = cfg.get("recordings_dir")
    if raw is None or str(raw).strip() == "":
        return None
    return str(raw).strip()


def recordings_root(
    base_dir: str | None = None,
    *,
    cfg: dict[str, Any] | None = None,
) -> str:
    """Root for captures + per-freq products.

    Uses config ``recordings_dir`` when set (via ``cfg`` or ``load_config()``),
    else ``<base_dir or client folder>/recordings``. Relative paths resolve against
    ``base_dir`` (default: the client folder).
    """
    root_base = base_dir or _CLIENT_DIR
    raw = _cfg_recordings_dir(cfg)
    if raw is None and cfg is None:
        try:
            from gp_config import load_config

            raw = _cfg_recordings_dir(load_config())
        except (OSError, ValueError, TypeError, ImportError, json.JSONDecodeError):
            raw = None
    if raw:
        path = os.path.expanduser(raw)
        if not os.path.isabs(path):
            path = os.path.join(root_base, path)
        return os.path.abspath(path)
    return os.path.join(root_base, "recordings")


def freq_hz_dirname(freq_hz: float) -> str:
    """Folder name = integer Hz (e.g. 126875000)."""
    return str(int(round(float(freq_hz))))


def captures_dir(
    base_dir: str | None = None,
    *,
    cfg: dict[str, Any] | None = None,
) -> str:
    """``<recordings_root>/captures/`` — shared full-rate wideband WAV + ``_rx.json``.

    Multi-freq triggers share one LO capture; that file is not owned by any
    listen frequency, so it must not live under ``recordings/<freq_hz>/``.
    """
    d = os.path.join(recordings_root(base_dir, cfg=cfg), "captures")
    os.makedirs(d, exist_ok=True)
    return d


def freq_recordings_dir(
    freq_hz: float,
    base_dir: str | None = None,
    *,
    cfg: dict[str, Any] | None = None,
) -> str:
    """``<recordings_root>/<freq_hz>/`` for per-channel products (channel/audio/json)."""
    d = os.path.join(recordings_root(base_dir, cfg=cfg), freq_hz_dirname(freq_hz))
    os.makedirs(d, exist_ok=True)
    return d


@dataclass(frozen=True)
class ChannelPlan:
    """One LO + N RF channels inside the digitized bandwidth."""

    freqs_hz: tuple[float, ...]
    rx_lo_hz: float
    tune_offset_hz: float  # primary_hz - lo (legacy single-channel name)
    sample_rate_hz: int
    channel_lpf_hz: float

    @property
    def primary_hz(self) -> float:
        return float(self.freqs_hz[0])

    @property
    def multi(self) -> bool:
        return len(self.freqs_hz) > 1

    def mix_hz(self, channel_hz: float) -> float:
        return float(channel_hz) - float(self.rx_lo_hz)

    def mixes_hz(self) -> tuple[float, ...]:
        return tuple(self.mix_hz(f) for f in self.freqs_hz)


@dataclass(frozen=True)
class ProcessOpts:
    channel_lpf_hz: float
    channel_out_rate_hz: int
    channelizer: str
    snr_fft_size: int
    snr_tail_only: bool
    # FLOAT keeps absolute IQ scale (often looks empty in PCM viewers);
    # PCM_16 peak-normalizes so Audacity/etc. show a non-flat waveform.
    channel_iq_wav_subtype: str = "PCM_16"


def _as_float_list(val: Any) -> list[float]:
    if val is None:
        return []
    if isinstance(val, (int, float)):
        return [float(val)]
    if isinstance(val, str):
        parts = [p.strip() for p in val.replace(";", ",").split(",") if p.strip()]
        return [float(p) for p in parts]
    if isinstance(val, (list, tuple)):
        out: list[float] = []
        for x in val:
            if isinstance(x, str) and not x.strip():
                continue
            out.append(float(x))
        return out
    raise TypeError(f"freqs_mhz must be number or list, got {type(val)!r}")


def resolve_freqs_mhz(
    cfg: dict[str, Any],
    *,
    cli_freq_mhz: float | None = None,
    cli_freqs_mhz: list[float] | None = None,
    preset_mhz: float | None = None,
) -> list[float]:
    """Priority: CLI freqs list > CLI single freq > preset > config freqs_mhz > config freq."""
    if cli_freqs_mhz:
        return [float(x) for x in cli_freqs_mhz]
    if cli_freq_mhz is not None:
        return [float(cli_freq_mhz)]
    if preset_mhz is not None:
        return [float(preset_mhz)]
    multi = _as_float_list(cfg.get("freqs_mhz"))
    if multi:
        return multi
    return [float(cfg.get("freq", 126.875))]


def build_channel_plan(
    cfg: dict[str, Any],
    *,
    freqs_mhz: list[float],
    sample_rate_hz: int,
    tune_offset_hz: float | None = None,
) -> ChannelPlan:
    if not freqs_mhz:
        raise ValueError("freqs_mhz empty")
    freqs_hz = tuple(float(f) * 1e6 for f in freqs_mhz)
    # Dedupe preserving order
    seen: set[float] = set()
    uniq: list[float] = []
    for f in freqs_hz:
        key = round(f, 1)
        if key in seen:
            continue
        seen.add(key)
        uniq.append(f)
    freqs_hz = tuple(uniq)

    offset = float(
        tune_offset_hz
        if tune_offset_hz is not None
        else cfg.get("tune_offset_hz", 400_000)
    )
    lpf = float(cfg.get("channel_lpf_hz", 10_000))
    fs = int(sample_rate_hz)
    nyq = 0.45 * float(fs)

    def _in_band(lo_hz: float) -> bool:
        return all(abs(f - lo_hz) + lpf <= nyq for f in freqs_hz)

    # Optional absolute LO override (MHz).
    if cfg.get("rx_lo_mhz") is not None:
        lo = float(cfg["rx_lo_mhz"]) * 1e6
    else:
        # Legacy: primary at +tune_offset from LO when the whole plan fits.
        lo_legacy = float(freqs_hz[0]) - offset
        if len(freqs_hz) == 1 or _in_band(lo_legacy):
            lo = lo_legacy
        else:
            # Center the span so multi-freq fits when primary-offset would not.
            lo = 0.5 * (min(freqs_hz) + max(freqs_hz))
            # Nudge off any channel that would sit on DC (LO spur).
            for f in freqs_hz:
                if abs(f - lo) < max(2_000.0, 0.25 * lpf):
                    lo -= max(offset, 50_000.0)
                    break

    if not _in_band(lo):
        span = (max(freqs_hz) - min(freqs_hz)) / 1e6
        raise ValueError(
            f"channels span {span:.3f} MHz and do not fit in ±{nyq/1e6:.3f} MHz IF "
            f"(fs={fs}). Raise sample_rate_hz, shrink freqs_mhz, or set rx_lo_mhz."
        )

    return ChannelPlan(
        freqs_hz=freqs_hz,
        rx_lo_hz=float(lo),
        tune_offset_hz=float(freqs_hz[0] - lo),
        sample_rate_hz=fs,
        channel_lpf_hz=lpf,
    )


def process_opts_from_cfg(cfg: dict[str, Any]) -> ProcessOpts:
    # PCM_16 is the upload/xcorr standard; FLOAT only if explicitly requested.
    subtype = str(cfg.get("channel_iq_wav_subtype", "PCM_16") or "PCM_16").strip().upper()
    if subtype in ("PCM16", "INT16", "PCM"):
        subtype = "PCM_16"
    elif subtype not in ("PCM_16", "FLOAT"):
        subtype = "PCM_16"
    return ProcessOpts(
        channel_lpf_hz=float(cfg.get("channel_lpf_hz", 10_000)),
        channel_out_rate_hz=int(cfg.get("channel_out_rate_hz", 100_000)),
        channelizer=channelizer_name(cfg.get("channelizer")),
        snr_fft_size=int(cfg.get("snr_fft_size", 4096)),
        snr_tail_only=bool(cfg.get("snr_tail_only", True)),
        channel_iq_wav_subtype=subtype,
    )


def channel_artifact_tag(freq_hz: float, *, multi: bool) -> str:
    """Filename infix for channel/audio artifacts. Empty when single-channel."""
    if not multi:
        return ""
    mhz = freq_hz / 1e6
    return f"_{mhz:.3f}MHz".replace(".", "p")


def freq_hz_key(freq_hz: float) -> str:
    """Stable JSON key for a listen frequency (integer Hz)."""
    return str(int(round(float(freq_hz))))


def merge_channel_snr_peaks(
    peaks: list[float] | None,
    snrs_db: list[float] | tuple[float, ...],
) -> list[float]:
    """Running per-channel max SNR across monitor blocks."""
    out = list(peaks) if peaks else [-99.0] * len(snrs_db)
    if len(out) < len(snrs_db):
        out.extend([-99.0] * (len(snrs_db) - len(out)))
    for i, s in enumerate(snrs_db):
        if float(s) > out[i]:
            out[i] = float(s)
    return out


def hot_channels_from_peaks(
    freqs_hz: list[float] | tuple[float, ...],
    peaks_db: list[float] | tuple[float, ...],
    threshold_db: float,
) -> tuple[list[float], dict[str, float]]:
    """
    Channels whose peak SNR met ``threshold_db``.

    Returns (hot_freqs_hz, peak_map keyed by integer-Hz string).
    If none met threshold (should be rare), returns the single best channel.
    """
    peak_map = {
        freq_hz_key(f): float(p)
        for f, p in zip(freqs_hz, peaks_db)
    }
    hot = [
        float(f)
        for f, p in zip(freqs_hz, peaks_db)
        if float(p) >= float(threshold_db)
    ]
    if hot:
        return hot, peak_map
    if not freqs_hz:
        return [], peak_map
    best_i = max(range(len(peaks_db)), key=lambda i: float(peaks_db[i])) if peaks_db else 0
    best_i = min(best_i, len(freqs_hz) - 1)
    return [float(freqs_hz[best_i])], peak_map


def select_emit_channels_hz(
    all_channels_hz: list[float],
    *,
    sidecar: dict[str, Any] | None,
    snr_threshold_db: float,
) -> list[float]:
    """
    Per-channel products should only be written for freqs that were hot.

    Prefers ``hot_channel_freqs_hz`` / ``channel_snr_peak_db`` from the capture
    sidecar. Single-channel plans always emit that one freq.
    """
    if len(all_channels_hz) <= 1:
        return list(all_channels_hz)
    m = sidecar or {}
    thresh = float(m.get("snr_threshold_db", snr_threshold_db))
    hot_raw = m.get("hot_channel_freqs_hz")
    if isinstance(hot_raw, list) and hot_raw:
        want = {int(round(float(x))) for x in hot_raw}
        selected = [f for f in all_channels_hz if int(round(float(f))) in want]
        if selected:
            return selected
    peaks = m.get("channel_snr_peak_db")
    if isinstance(peaks, dict) and peaks:
        selected = [
            f
            for f in all_channels_hz
            if float(peaks.get(freq_hz_key(f), peaks.get(str(float(f)), -99.0)))
            >= thresh
        ]
        if selected:
            return selected
    return list(all_channels_hz)


def empty_channel_activity(n_channels: int) -> tuple[list[int | None], list[int]]:
    """(first_hot_sample_inclusive, last_hot_sample_exclusive) per channel."""
    return [None] * int(n_channels), [0] * int(n_channels)


def update_channel_activity(
    first_hot: list[int | None],
    last_hot: list[int],
    *,
    offset: int,
    n_samples: int,
    snrs_db: list[float] | tuple[float, ...],
    threshold_db: float,
) -> None:
    """Mark sample span ``[offset, offset+n_samples)`` hot per channel ≥ threshold."""
    if n_samples <= 0:
        return
    off = int(offset)
    end = off + int(n_samples)
    for i, s in enumerate(snrs_db):
        if i >= len(first_hot):
            break
        if float(s) < float(threshold_db):
            continue
        if first_hot[i] is None:
            first_hot[i] = off
        if end > last_hot[i]:
            last_hot[i] = end


def clamp_channel_activity(
    first_hot: list[int | None],
    last_hot: list[int],
    n_samples_total: int,
) -> None:
    """After hang-tail trim, clamp activity indices into ``[0, n_samples_total)``."""
    n = max(0, int(n_samples_total))
    for i in range(len(first_hot)):
        f = first_hot[i]
        if f is None:
            last_hot[i] = 0
            continue
        if f >= n:
            first_hot[i] = None
            last_hot[i] = 0
            continue
        last_hot[i] = min(max(int(last_hot[i]), f + 1), n)


def channel_active_sample_ranges(
    freqs_hz: list[float] | tuple[float, ...],
    first_hot: list[int | None],
    last_hot: list[int],
    *,
    n_samples_total: int,
    sample_rate_hz: int,
    lead_s: float = 0.0,
    trail_s: float = 0.0,
) -> dict[str, dict[str, float | int]]:
    """
    ``[start, end)`` sample ranges in the full-rate WAV per hot channel.

    Optional lead/trail pads are usually 0 for xcorr (noise-only IQ hurts
    correlation). Keys are integer-Hz strings.
    """
    fs = max(1, int(sample_rate_hz))
    n = max(0, int(n_samples_total))
    lead = max(0, int(round(float(lead_s) * fs)))
    trail = max(0, int(round(float(trail_s) * fs)))
    out: dict[str, dict[str, float | int]] = {}
    for i, freq in enumerate(freqs_hz):
        if i >= len(first_hot) or first_hot[i] is None:
            continue
        raw0 = int(first_hot[i])
        raw1 = max(raw0 + 1, int(last_hot[i]) if i < len(last_hot) else raw0 + 1)
        start = max(0, raw0 - lead)
        end = min(n, raw1 + trail)
        if end <= start:
            continue
        out[freq_hz_key(freq)] = {
            "start_sample": start,
            "end_sample": end,
            "first_hot_sample": raw0,
            "last_hot_sample": raw1,
            "start_s": start / float(fs),
            "end_s": end / float(fs),
            "duration_s": (end - start) / float(fs),
        }
    return out


def active_sample_union(
    sidecar: dict[str, Any] | None,
    channels_hz: list[float] | tuple[float, ...],
    *,
    n_samples: int,
) -> tuple[int, int] | None:
    """
    Absolute ``[start, end)`` covering active windows for ``channels_hz``.

    Returns None when the sidecar has no usable ``channel_active_samples``.
    """
    ranges = (sidecar or {}).get("channel_active_samples")
    if not isinstance(ranges, dict) or not channels_hz:
        return None
    starts: list[int] = []
    ends: list[int] = []
    n = max(0, int(n_samples))
    for ch in channels_hz:
        info = ranges.get(freq_hz_key(ch))
        if not isinstance(info, dict):
            info = ranges.get(str(float(ch)))
        if not isinstance(info, dict):
            continue
        try:
            a = int(info.get("start_sample", 0))
            b = int(info.get("end_sample", n))
        except (TypeError, ValueError):
            continue
        a = max(0, min(a, n))
        b = max(a, min(b, n))
        if b > a:
            starts.append(a)
            ends.append(b)
    if not starts:
        return None
    return min(starts), max(ends)


def slice_iq_for_channel(
    iq: ArrayLike,
    channel_freq_hz: float,
    *,
    sidecar: dict[str, Any] | None,
    iq_origin_sample: int = 0,
    file_n_samples: int | None = None,
) -> tuple[ArrayLike, int, int]:
    """
    Return ``(iq_slice, start_sample, end_sample)`` for this listen freq.

    Uses ``channel_active_samples`` from the capture sidecar when present;
    otherwise returns the full array.

    ``iq_origin_sample``: absolute full-rate index of ``iq[0]`` when ``iq`` is a
    window read (not the whole file). Returned start/end are always absolute
    file indices.
    """
    n = int(getattr(iq, "size", len(iq)))
    origin = max(0, int(iq_origin_sample))
    abs_n = int(file_n_samples) if file_n_samples is not None else origin + n
    m = sidecar or {}
    ranges = m.get("channel_active_samples")
    if not isinstance(ranges, dict):
        return iq, origin, origin + n
    info = ranges.get(freq_hz_key(channel_freq_hz))
    if not isinstance(info, dict):
        # tolerate float-string keys from older writers
        info = ranges.get(str(float(channel_freq_hz)))
    if not isinstance(info, dict):
        return iq, origin, origin + n
    try:
        start = int(info.get("start_sample", origin))
        end = int(info.get("end_sample", abs_n))
    except (TypeError, ValueError):
        return iq, origin, origin + n
    start = max(0, min(start, abs_n))
    end = max(start, min(end, abs_n))
    rel0 = max(0, min(start - origin, n))
    rel1 = max(rel0, min(end - origin, n))
    if rel0 == 0 and rel1 == n and origin == 0:
        return iq, start, end
    return iq[rel0:rel1], start, end


def max_snr_over_plan(
    estimate_snr,
    iq_bytes: bytes,
    plan: ChannelPlan,
    opts: ProcessOpts,
) -> tuple[float, float, float, int]:
    """
    Run SNR on each channel mix; return (best_snr, sig, noise, best_index).

    ``estimate_snr`` is ``estimate_snr_db`` (or compatible).
    """
    best = (-99.0, -99.0, -99.0, 0)
    for i, mix in enumerate(plan.mixes_hz()):
        snr, sig, noise = estimate_snr(
            iq_bytes,
            plan.sample_rate_hz,
            mix_hz=mix,
            channel_hz=plan.channel_lpf_hz,
            fft_size=opts.snr_fft_size,
            tail_only=opts.snr_tail_only,
        )
        if snr > best[0]:
            best = (float(snr), float(sig), float(noise), i)
    return best
