#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""FFT SNR helpers for GuardPolice Pluto monitor / process emit-gate."""

from __future__ import annotations

import numpy as np


def _iq_fc32(iq_bytes: bytes) -> np.ndarray:
    arr = np.frombuffer(iq_bytes, dtype="<i2").astype(np.float32).reshape(-1, 2)
    return (arr[:, 0] + 1j * arr[:, 1]) / 32768.0


def estimate_snr_db(
    iq_bytes: bytes,
    sample_rate_hz: int,
    mix_hz: float,
    *,
    channel_hz: float = 8_000.0,
    fft_size: int = 4096,
    tail_only: bool = True,
    iq_fc32: np.ndarray | None = None,
) -> tuple[float, float, float]:
    """
    Mix channel to DC, estimate SNR from one FFT frame.

    ``tail_only`` (default True) converts/uses only the last ``fft_size`` samples
    instead of the whole block — much cheaper for multi-channel SNR probes.
    Pass ``iq_fc32`` to reuse a shared float conversion across channels.

    Returns (snr_db, signal_db, noise_db).
    """
    need = int(fft_size)
    if iq_fc32 is not None:
        iq = iq_fc32
    elif tail_only:
        # ci16 stereo: 4 bytes/sample
        nbytes = min(len(iq_bytes), need * 4)
        if nbytes < 64 * 4:
            return (-99.0, -99.0, -99.0)
        # Align to end of buffer
        start = len(iq_bytes) - nbytes
        start -= start % 4
        iq = _iq_fc32(iq_bytes[start:])
    else:
        iq = _iq_fc32(iq_bytes)
    if iq.size < fft_size:
        fft_size = int(2 ** int(np.floor(np.log2(max(64, iq.size)))))
    if iq.size < fft_size:
        return (-99.0, -99.0, -99.0)
    frame = iq[-fft_size:] * np.hanning(fft_size)
    t = np.arange(fft_size, dtype=np.float64) / float(sample_rate_hz)
    frame = frame * np.exp(-2j * np.pi * float(mix_hz) * t)
    spec = np.fft.fftshift(np.fft.fft(frame))
    psd = (np.abs(spec) ** 2).astype(np.float64)
    freqs = np.fft.fftshift(np.fft.fftfreq(fft_size, 1.0 / sample_rate_hz))
    # Signal: bins near DC within channel_hz
    sig_mask = np.abs(freqs) <= float(channel_hz)
    if not np.any(sig_mask):
        sig_mask[fft_size // 2] = True
    sig_power = float(np.mean(psd[sig_mask]))
    # Noise: everything else, drop top 5% outliers (carriers / spurs)
    noise_bins = psd[~sig_mask]
    if noise_bins.size < 16:
        noise_power = float(np.median(psd) + 1e-20)
    else:
        thr = np.percentile(noise_bins, 95)
        kept = noise_bins[noise_bins <= thr]
        noise_power = float(np.mean(kept) + 1e-20)
    sig_db = 10.0 * np.log10(sig_power + 1e-20)
    noise_db = 10.0 * np.log10(noise_power + 1e-20)
    return (sig_db - noise_db, sig_db, noise_db)


def estimate_snr_db_multi(
    iq_bytes: bytes,
    sample_rate_hz: int,
    mixes_hz: list[float] | tuple[float, ...],
    *,
    channel_hz: float = 8_000.0,
    fft_size: int = 4096,
    tail_only: bool = True,
) -> tuple[float, float, float, int, list[float]]:
    """Best SNR across mixes. Returns (snr, sig, noise, best_index, all_snrs_db)."""
    # One float conversion shared across channels.
    if tail_only:
        need = int(fft_size)
        nbytes = min(len(iq_bytes), need * 4)
        start = len(iq_bytes) - nbytes
        start -= start % 4
        shared = _iq_fc32(iq_bytes[max(0, start) :])
    else:
        shared = _iq_fc32(iq_bytes)
    best = (-99.0, -99.0, -99.0, 0)
    all_snrs: list[float] = []
    for i, mix in enumerate(mixes_hz):
        snr, sig, noise = estimate_snr_db(
            iq_bytes,
            sample_rate_hz,
            mix_hz=float(mix),
            channel_hz=channel_hz,
            fft_size=fft_size,
            tail_only=tail_only,
            iq_fc32=shared,
        )
        all_snrs.append(float(snr))
        if snr > best[0]:
            best = (float(snr), float(sig), float(noise), int(i))
    return (*best, all_snrs)
