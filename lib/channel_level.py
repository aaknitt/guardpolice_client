# SPDX-License-Identifier: GPL-3.0
"""Absolute channel level from Pluto IQ.

Full-rate captures are written as ``ci16 / 32768 * 0.5``. AD936x samples are
12-bit, so ADC full scale is 2048 counts, or 0.03125 in those float units.
Channel PCM16 files are peak-normalized for xcorr and are not a level source
unless the pre-write peak is stored and undone.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import soundfile as sf

ADC_FULL_SCALE_COUNTS = 2048.0
CAPTURE_HEADROOM = 0.5
CAPTURE_COUNTS_PER_FLOAT = 32768.0 / CAPTURE_HEADROOM
ADC_FULL_SCALE_FLOAT = ADC_FULL_SCALE_COUNTS / CAPTURE_COUNTS_PER_FLOAT
CLIP_FRACTION_OF_ADC = 0.99
PCM16_NORM_PEAK = 0.9

LEVEL_META_KEYS = (
    "rx_gain_db",
    "channel_iq_peak",
    "channel_iq_norm_peak",
    "channel_iq_scale",
    "channel_peak_dbfs",
    "channel_rms_dbfs",
    "channel_noise_dbfs",
    "fullrate_peak_dbfs",
    "channel_clip_fraction",
    "channel_clipped",
    "level_ref",
    "level_absolute",
)


def _db(x: float) -> float:
    return 20.0 * math.log10(max(float(x), 1e-12))


def adc_dbfs(amplitude_float: float) -> float:
    """dB relative to AD936x full scale. 0 dBFS is the 12-bit rail."""
    return _db(float(amplitude_float) / ADC_FULL_SCALE_FLOAT)


def iq_peak_iq(y: np.ndarray) -> float:
    y = np.asarray(y)
    if y.size == 0:
        return 0.0
    return float(max(np.max(np.abs(y.real)), np.max(np.abs(y.imag)), 0.0))


def pcm16_scale(channel_iq_peak: float) -> float:
    peak = float(channel_iq_peak)
    return (PCM16_NORM_PEAK / peak) if peak > 0.0 else 1.0


def unnormalize_pcm16(samples: np.ndarray, channel_iq_peak: float) -> np.ndarray:
    """Undo ``write_stereo_iq_wav`` PCM16 peak mapping."""
    arr = np.asarray(samples)
    if np.iscomplexobj(arr):
        return arr.astype(np.complex128, copy=False) * (float(channel_iq_peak) / PCM16_NORM_PEAK)
    return arr.astype(np.float64, copy=False) * (float(channel_iq_peak) / PCM16_NORM_PEAK)


def measure_complex_level(
    y: np.ndarray,
    sample_rate: float,
    *,
    clip_iq: np.ndarray | None = None,
) -> dict[str, Any]:
    """Peak, RMS, noise, and ADC clip for unnormalized complex IQ."""
    samples = np.asarray(y)
    mag = np.abs(samples)
    peak = float(np.max(mag)) if mag.size else 0.0
    rms = float(np.sqrt(np.mean(np.square(mag)))) if mag.size else 0.0
    win = max(1, int(round(0.05 * float(sample_rate)))) if sample_rate else 1
    nwin = mag.size // win
    noise_rms = rms
    if nwin >= 4:
        windows = mag[: nwin * win].reshape(nwin, win)
        win_rms = np.sqrt(np.mean(np.square(windows), axis=1))
        noise_rms = float(np.percentile(win_rms, 20))

    clip_src = np.asarray(clip_iq) if clip_iq is not None else samples
    clip_mag = np.maximum(np.abs(clip_src.real), np.abs(clip_src.imag)) if clip_src.size else np.zeros(0)
    clip_limit = CLIP_FRACTION_OF_ADC * ADC_FULL_SCALE_FLOAT
    clip_fraction = float(np.mean(clip_mag >= clip_limit)) if clip_mag.size else 0.0
    fullrate_peak = float(np.max(clip_mag)) if clip_mag.size else 0.0
    sr = float(sample_rate) if sample_rate else 0.0
    return {
        "sample_rate_hz": int(sample_rate) if sample_rate else 0,
        "n_samples": int(mag.size),
        "duration_s": float(mag.size) / sr if sr else 0.0,
        "peak": peak,
        "rms": rms,
        "peak_dbfs": adc_dbfs(peak),
        "rms_dbfs": adc_dbfs(rms),
        "noise_dbfs": adc_dbfs(noise_rms),
        "fullrate_peak_dbfs": adc_dbfs(fullrate_peak),
        "clip_fraction": clip_fraction,
        "clipped": clip_fraction > 0.0 or fullrate_peak >= clip_limit,
        "level_ref": "adc_dbfs",
        "level_absolute": True,
    }


def channel_level_record(
    y_ch: np.ndarray,
    sample_rate: float,
    *,
    clip_iq: np.ndarray | None,
    subtype: str,
    gain_db: float | None,
) -> dict[str, Any]:
    """Fields stored on the processed channel JSON and sent with the upload."""
    peak = iq_peak_iq(y_ch)
    level = measure_complex_level(y_ch, sample_rate, clip_iq=clip_iq)
    pcm = str(subtype or "PCM_16").upper() in ("PCM_16", "PCM16")
    rec = {
        "channel_iq_peak": peak,
        "channel_iq_norm_peak": PCM16_NORM_PEAK if pcm else None,
        "channel_iq_scale": pcm16_scale(peak) if pcm else 1.0,
        "channel_peak_dbfs": level["peak_dbfs"],
        "channel_rms_dbfs": level["rms_dbfs"],
        "channel_noise_dbfs": level["noise_dbfs"],
        "fullrate_peak_dbfs": level["fullrate_peak_dbfs"],
        "channel_clip_fraction": level["clip_fraction"],
        "channel_clipped": level["clipped"],
        "level_ref": "adc_dbfs",
        "level_absolute": True,
    }
    if gain_db is not None:
        rec["rx_gain_db"] = float(gain_db)
    return rec


def measure_channel_wav(
    path: str,
    *,
    channel_iq_peak: float | None = None,
    clip_iq: np.ndarray | None = None,
) -> dict[str, Any]:
    """Measure a channel WAV. PCM16 files need ``channel_iq_peak`` to be absolute."""
    iq, sr = sf.read(path, dtype="float32", always_2d=True)
    if iq.shape[1] < 2:
        raise ValueError(f"expected stereo IQ channel WAV: {path}")
    info = sf.info(path)
    subtype = str(info.subtype or "")
    samples = iq[:, 0].astype(np.float64) + 1j * iq[:, 1].astype(np.float64)
    absolute = True
    if subtype.upper() in ("PCM_16", "PCM16"):
        if channel_iq_peak is None:
            absolute = False
        else:
            samples = unnormalize_pcm16(samples, float(channel_iq_peak))
    level = measure_complex_level(samples, float(sr), clip_iq=clip_iq)
    level["level_absolute"] = absolute
    if not absolute:
        level["clipped"] = False
        level["clip_fraction"] = 0.0
    return level
