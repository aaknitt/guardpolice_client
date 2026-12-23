#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Node-side direction estimate: phase → calibrated cone hypotheses."""

from __future__ import annotations

import math

import numpy as np
import pytest
import soundfile as sf

import aoa_direction as ad

FS = 100_000
FREQ = 121_500_000.0


def _k(spacing: float, f: float = FREQ) -> float:
    return 2.0 * math.pi * spacing * f / ad.C_M_S


def _am_burst(seed: int = 3, quiet_s: float = 0.3, active_s: float = 1.0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    n_q, n_a = int(quiet_s * FS), int(active_s * FS)
    voice = np.convolve(rng.standard_normal(n_a), np.ones(60) / 60.0, mode="same")
    env = 1.0 + 0.6 * voice / max(float(np.max(np.abs(voice))), 1e-9)
    sig = env * np.exp(2j * np.pi * 1.2e3 * np.arange(n_a) / FS)
    x = 0.01 * (rng.standard_normal(n_q + n_a) + 1j * rng.standard_normal(n_q + n_a))
    x[n_q:] += sig
    return x


def _noise(n: int, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    return 0.01 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))


def _write(path, x: np.ndarray, peak: float) -> None:
    sf.write(str(path), np.stack((x.real, x.imag), axis=1) / peak * 0.5, FS, subtype="PCM_16")


def _pair(tmp_path, raw_phase: float, *, x2_gain: float = 1.0, seed: int = 9):
    x1 = _am_burst()
    x2 = x2_gain * x1 * np.exp(1j * raw_phase) + _noise(len(x1), seed)
    peak = max(float(np.max(np.abs(x1))), float(np.max(np.abs(x2))))
    p1, p2 = tmp_path / "a_channel.wav", tmp_path / "a_channel_rx2.wav"
    _write(p1, x1, peak)
    _write(p2, x2, peak)
    return str(p1), str(p2)


def _ifm(spacing: float = 0.9, **cal) -> dict:
    base = {"spacing_m": spacing, "baseline_azimuth_deg": 90.0, "baseline_tilt_deg": 0.0}
    base.update({"phase_sign": -1, "phase_offset_rad": 0.7, "phase_cal_sigma_rad": math.radians(4.0)})
    base.update(cal)
    return base


def _raw_for(theta_deg: float, ifm: dict, f: float = FREQ) -> float:
    k = _k(ifm["spacing_m"], f)
    geo = k * math.cos(math.radians(theta_deg))
    slope = ifm.get("phase_slope_rad_per_hz", 0.0)
    fref = ifm.get("phase_ref_freq_hz", f)
    return ifm["phase_sign"] * geo + ifm["phase_offset_rad"] + slope * (f - fref)


def test_recovers_cone_half_angle(tmp_path):
    ifm = _ifm()
    # Horizontal source at azimuth 30°: 60° off a baseline pointing east.
    rx1, rx2 = _pair(tmp_path, _raw_for(60.0, ifm))
    d, reasons = ad.direction_from_wavs(rx1, rx2, FREQ, ifm)
    assert d is not None, reasons
    assert d["version"] == 1 and d["algorithm"] == ad.ALGORITHM
    (h,) = d["hypotheses"]
    assert h["type"] == "cone" and h["axis_az_deg"] == 90.0 and h["weight"] == 1.0
    assert h["half_angle_deg"] == pytest.approx(60.0, abs=1.5)
    # σφ = hypot(3° floor, 4° cal) = 5°, stretched by 1/(k·sin θ) ≈ 0.5 → about 2.5°.
    assert 1.5 < h["sigma_deg"] < 6.0
    assert d["quality"]["coherence"] > 0.9
    assert d["sensor"]["type"] == "interferometer2"
    assert d["calibration"]["sigma_deg"] == pytest.approx(4.0)


def test_slope_correction_applied():
    ifm = _ifm(phase_slope_rad_per_hz=2 * math.pi * 1e-9, phase_ref_freq_hz=162.55e6)
    raw = _raw_for(75.0, ifm)
    phi = ad.geometric_phase_rad(ad._wrap(raw), FREQ, ifm)
    assert math.degrees(math.acos(phi / _k(0.9))) == pytest.approx(75.0, abs=1e-6)


def test_uncalibrated_reports_nothing(tmp_path):
    ifm = _ifm()
    rx1, rx2 = _pair(tmp_path, _raw_for(60.0, ifm))
    del ifm["phase_offset_rad"]
    assert ad.direction_from_wavs(rx1, rx2, FREQ, ifm) == (None, ["uncalibrated"])
    assert ad.direction_from_wavs(rx1, rx2, FREQ, None) == (None, ["uncalibrated"])


def test_noise_only_rejected(tmp_path):
    p1, p2 = tmp_path / "n1.wav", tmp_path / "n2.wav"
    _write(p1, _noise(FS, 1), 0.05)
    _write(p2, _noise(FS, 2), 0.05)
    d, reasons = ad.direction_from_wavs(str(p1), str(p2), FREQ, _ifm())
    assert d is None and "coherence_low" in reasons


def test_power_imbalance_rejected(tmp_path):
    ifm = _ifm()
    rx1, rx2 = _pair(tmp_path, _raw_for(60.0, ifm), x2_gain=0.2)
    d, reasons = ad.direction_from_wavs(rx1, rx2, FREQ, ifm)
    assert d is None and "power_imbalance" in reasons


def test_wide_spacing_gives_weighted_ambiguous_cones(tmp_path):
    ifm = _ifm(spacing=5.0)  # k ≈ 12.7 rad: φ, φ±2π (and more) are all geometrically possible
    rx1, rx2 = _pair(tmp_path, _raw_for(70.0, ifm))
    d, reasons = ad.direction_from_wavs(rx1, rx2, FREQ, ifm)
    assert d is not None, reasons
    hyps = d["hypotheses"]
    assert len(hyps) >= 3
    assert sum(h["weight"] for h in hyps) == pytest.approx(1.0)
    assert min(abs(h["half_angle_deg"] - 70.0) for h in hyps) < 1.0
    assert all(0.0 <= h["half_angle_deg"] <= 180.0 and 0.0 < h["sigma_deg"] <= 90.0 for h in hyps)


def test_cone_sigma_grows_toward_endfire():
    k = _k(0.9)
    broadside = ad.cone_sigma_deg(0.0, math.radians(10.0), k)
    near_end = ad.cone_sigma_deg(0.95 * k, math.radians(10.0), k)
    assert broadside == pytest.approx(math.degrees(math.radians(10.0) / k), rel=0.05)
    assert near_end > 2.0 * broadside
    assert ad.cone_sigma_deg(0.0, 50.0, k) == 90.0
