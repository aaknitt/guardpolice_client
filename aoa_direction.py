#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
Node-side direction estimate for a two-antenna (RX1/RX2) interferometer.

Turns the two channelized I/Q WAVs of one capture into the server's generic ``direction``
report: one ``cone`` hypothesis per phase-consistent angle off the RX1→RX2 baseline
(axis ``baseline_azimuth_deg`` / ``baseline_tilt_deg``). The server never sees phases or
array geometry. An uncalibrated array, or a capture failing the quality gates, reports nothing.

Calibration model (``aoa_calibrate.py``): ``raw = s·φ_geom + offset + slope·(f − f_ref)``
with ``φ_geom = k·cos(θ)``, ``k = 2π·d·f/c`` and θ the angle between the baseline and the source.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

C_M_S = 299_792_458.0
ALGORITHM = "ifm2-v1"
DIRECTION_VERSION = 1
MAX_HYPOTHESES = 16

BLOCK_S = 0.05
#: Block is "active" when its RX1 power exceeds the noise floor (low-percentile block power) by this.
ACTIVE_POWER_RATIO = 4.0
NOISE_PERCENTILE = 10.0
#: Effective independent samples per second of active signal for the coherence-based σ.
EFFECTIVE_SAMPLES_PER_S = 1000.0
MEASUREMENT_SIGMA_FLOOR_RAD = math.radians(3.0)

MIN_ACTIVE_S = 0.15
MIN_COHERENCE = 0.5
MAX_SUBWINDOW_CIRC_STD_RAD = math.radians(30.0)
MAX_ABS_IMBALANCE_DB = 6.0
MAX_IMBALANCE_STD_DB = 3.0
MAX_LENGTH_MISMATCH_FRAC = 0.01
#: Calibration σ assumed when the config predates ``phase_cal_sigma_rad``.
DEFAULT_CAL_SIGMA_RAD = math.radians(10.0)


def _wrap(x: float) -> float:
    return (float(x) + math.pi) % (2.0 * math.pi) - math.pi


def _circ_std(phases: np.ndarray) -> float:
    r = float(abs(np.mean(np.exp(1j * phases))))
    return math.pi if r <= 1e-12 else float(math.sqrt(max(0.0, -2.0 * math.log(r))))


def read_iq_wav(path: str) -> tuple[np.ndarray, int]:
    import soundfile as sf

    data, fs = sf.read(path, dtype="float64", always_2d=True)
    if data.shape[1] < 2:
        raise ValueError(f"{path}: not stereo I/Q")
    return data[:, 0] + 1j * data[:, 1], int(fs)


def measure_phase(x1: np.ndarray, x2: np.ndarray, fs: int) -> dict[str, Any]:
    """``phase_raw_rad = arg(Σ rx2·conj(rx1))`` over active blocks, with quality metrics and rejects."""
    n1, n2 = len(x1), len(x2)
    n = min(n1, n2)
    if n == 0:
        return {"usable": False, "reject_reasons": ["empty"]}
    if abs(n1 - n2) > MAX_LENGTH_MISMATCH_FRAC * max(n1, n2):
        return {"usable": False, "reject_reasons": ["length_mismatch"]}
    blk = max(16, int(round(BLOCK_S * fs)))
    n_blk = n // blk
    if n_blk < 1:
        return {"usable": False, "reject_reasons": ["window_too_short"]}
    a = x1[: n_blk * blk].reshape(n_blk, blk)
    b = x2[: n_blk * blk].reshape(n_blk, blk)
    p1 = np.mean(np.abs(a) ** 2, axis=1)
    p2 = np.mean(np.abs(b) ** 2, axis=1)
    c12 = np.mean(b * np.conj(a), axis=1)

    noise1 = float(np.percentile(p1, NOISE_PERCENTILE))
    noise2 = float(np.percentile(p2, NOISE_PERCENTILE))
    active = p1 > ACTIVE_POWER_RATIO * max(noise1, 1e-20)
    activity = "power_gate"
    if n_blk < 4:
        active = np.ones(n_blk, dtype=bool)
        activity = "short_window"
    elif not np.any(active):
        # Uniform power (window already sliced to the transmission, or pure noise): the low
        # percentile is not a noise floor. Use every block and let coherence decide.
        active = np.ones(n_blk, dtype=bool)
        activity = "uniform_window"
        noise1 = noise2 = 0.0
    n_act = int(np.count_nonzero(active))
    active_s = n_act * blk / float(fs)

    r11 = float(np.sum(p1[active]))
    r22 = float(np.sum(p2[active]))
    r12 = complex(np.sum(c12[active]))
    coherence = float(abs(r12) / max(math.sqrt(r11 * r22), 1e-30))
    n_eff = max(1.0, active_s * EFFECTIVE_SAMPLES_PER_S)
    g2 = min(max(coherence, 1e-6) ** 2, 1.0 - 1e-12)
    sigma_coh = float(math.sqrt((1.0 - g2) / (2.0 * n_eff * g2)))
    sub_std = _circ_std(np.angle(c12[active])) if n_act >= 3 else None

    imb_db = 10.0 * np.log10(np.maximum(p2[active] - noise2, 1e-30) / np.maximum(p1[active] - noise1, 1e-30))
    imb_mean = float(np.mean(imb_db))
    imb_std = float(np.std(imb_db)) if n_act >= 2 else 0.0

    reject: list[str] = []
    if active_s < MIN_ACTIVE_S:
        reject.append("window_too_short")
    if coherence < MIN_COHERENCE:
        reject.append("coherence_low")
    if sub_std is not None and sub_std > MAX_SUBWINDOW_CIRC_STD_RAD:
        reject.append("phase_unstable")
    if abs(imb_mean) > MAX_ABS_IMBALANCE_DB:
        reject.append("power_imbalance")
    if imb_std > MAX_IMBALANCE_STD_DB:
        reject.append("power_imbalance_unstable")
    return {
        "phase_raw_rad": float(np.angle(r12)),
        "coherence": coherence,
        "subwindow_circ_std_rad": sub_std,
        "activity_mode": activity,
        "active_s": float(active_s),
        "power_imbalance_db": imb_mean,
        "power_imbalance_std_db": imb_std,
        "measurement_sigma_rad": float(max(sigma_coh, sub_std or 0.0, MEASUREMENT_SIGMA_FLOOR_RAD)),
        "usable": not reject,
        "reject_reasons": reject,
    }


def is_calibrated(ifm: dict[str, Any] | None) -> bool:
    return bool(ifm) and ifm.get("phase_offset_rad") is not None and float(ifm.get("spacing_m") or 0) > 0


def geometric_phase_rad(phase_raw_rad: float, freq_hz: float, ifm: dict[str, Any]) -> float:
    """Invert the calibration model: ``φ_geom = s·wrap(raw − offset − slope·(f − f_ref))``."""
    sign = int(ifm.get("phase_sign") or 1)
    slope = float(ifm.get("phase_slope_rad_per_hz") or 0.0)
    fref = float(ifm.get("phase_ref_freq_hz") or freq_hz)
    return sign * _wrap(phase_raw_rad - float(ifm["phase_offset_rad"]) - slope * (float(freq_hz) - fref))


def cone_sigma_deg(phi_rad: float, sigma_phi_rad: float, k: float) -> float:
    """Half-angle σ from phase σ (bounds method: stretches toward endfire), capped at 90°."""
    c = max(-1.0, min(1.0, phi_rad / k))
    theta = math.acos(c)
    dc = sigma_phi_rad / k
    lo = math.acos(max(-1.0, min(1.0, c + dc)))
    hi = math.acos(max(-1.0, min(1.0, c - dc)))
    return float(min(90.0, max(math.degrees(max(abs(theta - lo), abs(hi - theta))), 0.1)))


def cone_hypotheses(phi_rad: float, sigma_phi_rad: float, freq_hz: float, ifm: dict[str, Any]) -> list[dict[str, Any]]:
    """
    One cone per ``φ + 2πn`` reachable by geometry (``|·| ≤ k``, with σ slack near endfire).

    ``d ≤ λ/2`` gives a single cone; wider spacing gives several, equally weighted.
    """
    k = 2.0 * math.pi * float(ifm["spacing_m"]) * float(freq_hz) / C_M_S
    n_max = int(math.ceil((k + sigma_phi_rad) / (2.0 * math.pi))) + 1
    phis = [
        phi_rad + 2.0 * math.pi * n
        for n in range(-n_max, n_max + 1)
        if abs(phi_rad + 2.0 * math.pi * n) <= k + sigma_phi_rad
    ]
    if not phis:
        return []
    axis_az = float(ifm["baseline_azimuth_deg"]) % 360.0
    axis_el = float(ifm.get("baseline_tilt_deg") or 0.0)
    w = 1.0 / len(phis)
    return [
        {
            "type": "cone",
            "axis_az_deg": axis_az,
            "axis_el_deg": axis_el,
            "half_angle_deg": math.degrees(math.acos(max(-1.0, min(1.0, p / k)))),
            "sigma_deg": cone_sigma_deg(p, sigma_phi_rad, k),
            "weight": w,
        }
        for p in phis
    ]


def build_direction(
    meas: dict[str, Any], freq_hz: float, ifm: dict[str, Any] | None
) -> tuple[dict[str, Any] | None, list[str]]:
    """``(direction report, [])`` or ``(None, reasons)``."""
    if not is_calibrated(ifm):
        return None, ["uncalibrated"]
    assert ifm is not None
    if not meas.get("usable"):
        return None, list(meas.get("reject_reasons") or ["unusable"])
    cal_sigma = float(ifm.get("phase_cal_sigma_rad") or DEFAULT_CAL_SIGMA_RAD)
    sigma_phi = math.hypot(float(meas["measurement_sigma_rad"]), cal_sigma)
    phi = geometric_phase_rad(float(meas["phase_raw_rad"]), freq_hz, ifm)
    hyps = cone_hypotheses(phi, sigma_phi, freq_hz, ifm)
    if not hyps:
        return None, ["phase_outside_geometry"]
    if len(hyps) > MAX_HYPOTHESES:
        return None, ["too_many_ambiguities"]
    sub = meas.get("subwindow_circ_std_rad")
    quality = {
        "coherence": round(float(meas["coherence"]), 4),
        "scatter_deg": round(math.degrees(sub), 2) if sub is not None else None,
        "active_s": round(float(meas["active_s"]), 3),
        "imbalance_db": round(float(meas["power_imbalance_db"]), 2),
        "activity_mode": meas.get("activity_mode"),
        "phase_raw_deg": round(math.degrees(float(meas["phase_raw_rad"])), 2),
        "phase_geom_deg": round(math.degrees(phi), 2),
        "phase_sigma_deg": round(math.degrees(sigma_phi), 2),
    }
    calibration = {"source": ifm.get("calibration_source") or "config", "sigma_deg": round(math.degrees(cal_sigma), 2)}
    if ifm.get("calibrated_at"):
        calibration["calibrated_at"] = str(ifm["calibrated_at"])
    sensor = {
        "type": "interferometer2",
        "spacing_m": float(ifm["spacing_m"]),
        "baseline_azimuth_deg": float(ifm["baseline_azimuth_deg"]) % 360.0,
        "baseline_tilt_deg": float(ifm.get("baseline_tilt_deg") or 0.0),
    }
    if ifm.get("antenna_model"):
        sensor["antenna_model"] = str(ifm["antenna_model"])
    return (
        {
            "version": DIRECTION_VERSION,
            "algorithm": ALGORITHM,
            "freq_hz": float(freq_hz),
            "hypotheses": hyps,
            "quality": {k: v for k, v in quality.items() if v is not None},
            "calibration": calibration,
            "sensor": sensor,
        },
        [],
    )


def direction_from_wavs(
    rx1_wav: str, rx2_wav: str, freq_hz: float, ifm: dict[str, Any] | None
) -> tuple[dict[str, Any] | None, list[str]]:
    if not is_calibrated(ifm):
        return None, ["uncalibrated"]
    x1, fs1 = read_iq_wav(rx1_wav)
    x2, fs2 = read_iq_wav(rx2_wav)
    if fs1 != fs2:
        return None, ["sample_rate_mismatch"]
    return build_direction(measure_phase(x1, x2, fs1), freq_hz, ifm)
