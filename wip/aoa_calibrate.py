#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
Ground-transmitter phase calibration for a dual-antenna (interferometer) node.

The server can only turn the RX2-vs-RX1 phase into a bearing after removing the node's
own fixed phase (RX1/RX2 cable length mismatch, front-end differences). This tool
measures that phase against transmitters at known locations (NOAA weather radio, other
fixed VHF/UHF sites) and writes the result into the ``interferometer`` block of
config.json, so the node reports its calibration with every capture.

  discover find FM broadcast (FCC) and ASOS/AWOS (FAA) transmitters near the node's GPS fix
  plan     which of your transmitters are usable for this antenna spacing
  capture  record each transmitter on RX1+RX2 (stop guardpolice_client.py first)
  solve    fit phase_sign / phase_offset_rad (and optionally slope / baseline azimuth)

Transmitters come from ``--tx NAME,FREQ_MHZ,LAT,LON[,ALT_M]`` (repeatable), ``--tx-file``
(JSON list of ``{"name", "freq_mhz", "lat", "lon", "alt_m"[, "pos_sigma_m"]}``; ``alt_m`` is
the antenna height above mean sea level and defaults to the node's altitude) and/or
``--discover`` (see ``aoa_tx_lookup``).

Example::

  python3 wip/aoa_calibrate.py discover
  python3 wip/aoa_calibrate.py plan --tx-file recordings/aoa_cal/transmitters_<stamp>.json
  python3 wip/aoa_calibrate.py capture --tx-file recordings/aoa_cal/transmitters_<stamp>.json --fit-azimuth --write-config
  python3 wip/aoa_calibrate.py solve recordings/aoa_cal/<stamp>/manifest.json --fit-azimuth
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import logging
import math
import os
import shutil
import sys
import time
from dataclasses import asdict, dataclass
from fractions import Fraction
from typing import Any, Iterable, Iterator

import numpy as np

_CLIENT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in (_CLIENT_DIR, os.path.join(_CLIENT_DIR, "lib")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from aoa_direction import MAX_ABS_IMBALANCE_DB
from aoa_offline_check import C_M_S, _circ_std, baseline_unit, enu_vector
from gp_config import CLIENT_DIR

_log = logging.getLogger("guardpolice.aoa_calibrate")

DEFAULT_BAND_MHZ = (118.0, 137.0)
NOAA_WX_MHZ = (162.400, 162.425, 162.450, 162.475, 162.500, 162.525, 162.550)
DEFAULT_VELOCITY_FACTOR = 0.66
#: Below this span the cable delay (phase slope) cannot be separated from noise.
MIN_SLOPE_SPAN_HZ = 5e6
#: Same bound as the server's learned calibration (CAL_MAX_DELAY_NS).
MAX_DELAY_S = 20e-9
SIGMA_FLOOR_DEG = 3.0
OUTLIER_MIN_DEG = 8.0
#: Above this corrected fit rms the model does not explain the data: nothing fitted is trusted.
MAX_FIT_RMS_DEG = 15.0
OUT_RATE_HZ = 50_000
#: Wide enough for NOAA FM (±5 kHz deviation) plus an undisciplined-XO offset.
CHANNEL_LPF_HZ = 12_000.0
MANIFEST_KIND = "guardpolice_aoa_ground_cal"
#: Empty-channel slices for the noise floor, relative to the transmitter: odd 100 kHz offsets sit
#: between US FM channels and clear of the neighbours' HD Radio sidebands (±129–198 kHz).
REF_OFFSETS_HZ = (-700e3, -500e3, -300e3, 300e3, 500e3, 700e3)
#: Signal over the empty-channel floor needed to trust a phase: a common background 15 dB down
#: still pulls the phase by up to arcsin(10^(-15/20)) ≈ 10°.
MIN_SNR_DB = 15.0
#: An AM transmitter (AWOS/ASOS) keeps most of its power in the carrier; flat noise does not.
MIN_CARRIER_FRAC = 0.3
#: A coherent empty channel means both inputs hear one nearby noise source.
COMMON_FLOOR_COHERENCE = 0.5
#: AD936x samples are 12-bit, sign-extended in 16.
FULL_SCALE_COUNTS = 2048.0
HEADROOM_WARN_DBFS = -1.0


def _wrap(x):
    return (np.asarray(x) + np.pi) % (2.0 * np.pi) - np.pi


# ── transmitters / node ───────────────────────────────────────────────────────


@dataclass(frozen=True)
class Transmitter:
    name: str
    freq_hz: float
    lat: float
    lon: float
    alt_m: float | None = None
    #: 1σ horizontal uncertainty of the listed position (down-weights e.g. AWOS sensor sites).
    pos_sigma_m: float = 0.0
    source: str | None = None

    def position(self, node: tuple[float, float, float]) -> tuple[float, float, float]:
        return (self.lat, self.lon, self.alt_m if self.alt_m is not None else node[2])


def _make_tx(
    name: str,
    freq_hz: float,
    lat: float,
    lon: float,
    alt_m: float | None,
    *,
    pos_sigma_m: float | None = None,
    source: str | None = None,
) -> Transmitter:
    if not name:
        raise ValueError("transmitter name is empty")
    if not (30e6 <= freq_hz <= 6e9):
        raise ValueError(f"{name}: frequency {freq_hz / 1e6:.3f} MHz outside 30–6000 MHz")
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError(f"{name}: bad lat/lon {lat},{lon}")
    ps = float(pos_sigma_m or 0.0)
    if not (0.0 <= ps <= 20_000.0):
        raise ValueError(f"{name}: pos_sigma_m {ps} outside 0–20000 m")
    return Transmitter(
        str(name),
        float(freq_hz),
        float(lat),
        float(lon),
        None if alt_m is None else float(alt_m),
        ps,
        None if source is None else str(source),
    )


def parse_tx(spec: str) -> Transmitter:
    """``NAME,FREQ_MHZ,LAT,LON[,ALT_M]``."""
    parts = [p.strip() for p in str(spec).split(",")]
    if len(parts) not in (4, 5):
        raise ValueError(f"--tx {spec!r}: expected NAME,FREQ_MHZ,LAT,LON[,ALT_M]")
    alt = float(parts[4]) if len(parts) == 5 and parts[4] else None
    return _make_tx(parts[0], float(parts[1]) * 1e6, float(parts[2]), float(parts[3]), alt)


def load_tx_file(path: str) -> list[Transmitter]:
    with open(path, encoding="utf-8") as f:
        obj = json.load(f)
    items = obj.get("transmitters") if isinstance(obj, dict) else obj
    if not isinstance(items, list):
        raise ValueError(f"{path}: expected a JSON list of transmitters")
    out = []
    for it in items:
        try:
            out.append(
                _make_tx(
                    str(it["name"]),
                    float(it["freq_mhz"]) * 1e6,
                    float(it["lat"]),
                    float(it["lon"]),
                    it.get("alt_m"),
                    pos_sigma_m=it.get("pos_sigma_m"),
                    source=it.get("source"),
                )
            )
        except (KeyError, TypeError) as e:
            raise ValueError(f"{path}: transmitter {it!r} needs name, freq_mhz, lat, lon") from e
    return out


def gather_transmitters(
    args: argparse.Namespace, node: tuple[float, float, float] | None = None
) -> list[Transmitter]:
    txs: list[Transmitter] = []
    if getattr(args, "tx_file", None):
        txs.extend(load_tx_file(args.tx_file))
    for spec in getattr(args, "tx", None) or []:
        txs.append(parse_tx(spec))
    if getattr(args, "discover", False):
        if node is None:
            raise ValueError("--discover needs the node position (GPS fix, --node or upload.dev_position)")
        rep = run_discover(args, node)
        txs.extend(
            _make_tx(c.name, c.freq_hz, c.lat, c.lon, c.alt_m, pos_sigma_m=c.pos_sigma_m, source=c.source)
            for c in rep["selected"]
        )
    names = [t.name for t in txs]
    dup = {n for n in names if names.count(n) > 1}
    if dup:
        raise ValueError(f"duplicate transmitter names: {', '.join(sorted(dup))}")
    return select_stations(txs, getattr(args, "only", None), getattr(args, "exclude", None), key=lambda t: t.name)


def _name_tokens(spec: str | None) -> list[str]:
    return [s.strip().upper() for s in str(spec or "").split(",") if s.strip()]


def _name_matches(name: str, token: str) -> bool:
    """``WHAD`` matches ``WHAD``; ``WTKM`` also matches ``WTKM-FM`` (call sign before a suffix)."""
    n = name.upper()
    return n == token or n.startswith(token + "-")


def select_stations(
    items: list[Any], only: str | None, exclude: str | None, *, key: Any, strict: bool = True
) -> list[Any]:
    """Keep ``--only`` names (all if unset), then drop ``--exclude`` names; unknown names are errors if ``strict``."""
    want, drop = _name_tokens(only), _name_tokens(exclude)
    names = [key(x) for x in items]
    unknown = [t for t in want + drop if not any(_name_matches(n, t) for n in names)]
    if unknown and strict:
        raise ValueError(f"--only/--exclude: no transmitter named {', '.join(unknown)} (have {', '.join(names)})")
    return [
        x
        for x in items
        if (not want or any(_name_matches(key(x), t) for t in want))
        and not any(_name_matches(key(x), t) for t in drop)
    ]


def parse_node(spec: str) -> tuple[float, float, float]:
    parts = [float(p) for p in str(spec).split(",")]
    if len(parts) != 3:
        raise ValueError(f"--node {spec!r}: expected LAT,LON,ALT_M")
    return parts[0], parts[1], parts[2]


def config_node(cfg: dict[str, Any]) -> tuple[float, float, float] | None:
    """Surveyed position from ``upload.dev_position`` (used even when not enabled for uploads)."""
    dp = (cfg.get("upload") or {}).get("dev_position")
    if not isinstance(dp, dict):
        return None
    try:
        return float(dp["lat"]), float(dp["lon"]), float(dp["alt_m"])
    except (KeyError, TypeError, ValueError):
        return None


def gps_node(cfg: dict[str, Any], *, timeout_s: float = 8.0) -> tuple[float, float, float] | None:
    from gp_config import gps_serial_port
    from gps_nmea import open_gps_serial, peek_gnrmc_fix

    port = gps_serial_port(cfg)
    if not port:
        return None
    try:
        ser = open_gps_serial(port, timeout=0.1)
    except Exception as e:
        _log.warning("GPS %s unavailable (%s)", port, e)
        return None
    try:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            fix = peek_gnrmc_fix(ser)
            if fix.get("status") == "A" and fix.get("lat") is not None and fix.get("alt_m") is not None:
                return float(fix["lat"]), float(fix["lon"]), float(fix["alt_m"])
            time.sleep(0.25)
    finally:
        ser.close()
    return None


# ── geometry / frequency planning ────────────────────────────────────────────


def tx_geometry(node: tuple, tx: Transmitter, ifm: dict[str, Any]) -> dict[str, float]:
    enu = enu_vector(node, tx.position(node))
    rng = max(float(np.linalg.norm(enu)), 1e-9)
    v = enu / rng
    az_b = float(ifm["baseline_azimuth_deg"])
    tilt = float(ifm.get("baseline_tilt_deg") or 0.0)
    k = 2.0 * math.pi * float(ifm["spacing_m"]) * tx.freq_hz / C_M_S
    cos_axis = float(np.dot(baseline_unit(az_b, tilt), v))
    a, t = math.radians(az_b), math.radians(tilt)
    d_base = np.array([math.cos(a) * math.cos(t), -math.sin(a) * math.cos(t), 0.0])
    return {
        "distance_km": rng / 1000.0,
        "bearing_deg": math.degrees(math.atan2(enu[0], enu[1])) % 360.0,
        "elevation_deg": math.degrees(math.atan2(enu[2], math.hypot(enu[0], enu[1]))),
        "off_axis_deg": math.degrees(math.acos(max(-1.0, min(1.0, cos_axis)))),
        "pred_phase_rad": k * cos_axis,
        # Degrees of predicted phase per degree of baseline-azimuth error.
        "az_sensitivity": abs(k * float(np.dot(d_base, v))),
    }


def mismatch_delay_s(cable_mismatch_m: float, velocity_factor: float) -> float:
    return abs(float(cable_mismatch_m)) / (float(velocity_factor) * C_M_S)


def extrapolation_err_deg(delay_s: float, df_hz: float) -> float:
    """Phase error from carrying a calibration ``df_hz`` away with an unknown ``delay_s``."""
    return 360.0 * float(delay_s) * abs(float(df_hz))


def worst_band_offset_hz(freq_hz: float, band_hz: tuple[float, float]) -> float:
    return max(abs(freq_hz - band_hz[0]), abs(freq_hz - band_hz[1]))


def cal_window_hz(
    band_hz: tuple[float, float], delay_s: float, max_err_deg: float
) -> tuple[float, float] | None:
    """Single-transmitter frequencies whose extrapolation error is ≤ max_err_deg over the whole band."""
    if delay_s <= 0:
        return (0.0, math.inf)
    w = float(max_err_deg) / (360.0 * delay_s)
    lo, hi = band_hz[1] - w, band_hz[0] + w
    return (lo, hi) if lo <= hi else None


def required_match_m(
    freq_hz: float, band_hz: tuple[float, float], velocity_factor: float, max_err_deg: float
) -> float:
    """Largest RX1/RX2 cable length mismatch that keeps ``freq_hz`` within ``max_err_deg``."""
    df = worst_band_offset_hz(freq_hz, band_hz)
    if df <= 0:
        return math.inf
    return float(max_err_deg) / (360.0 * df) * velocity_factor * C_M_S


def _sign_checkable(phases_rad: list[float]) -> bool:
    """Sign is observable when some pair's predicted phases differ by well away from 0 or 180°."""
    for i in range(len(phases_rad)):
        for j in range(i + 1, len(phases_rad)):
            if abs(math.sin(phases_rad[i] - phases_rad[j])) >= 0.5:
                return True
    return False


def plan_report(
    ifm: dict[str, Any],
    node: tuple[float, float, float] | None,
    txs: list[Transmitter],
    *,
    band_hz: tuple[float, float],
    cable_mismatch_m: float,
    velocity_factor: float,
    max_err_deg: float,
) -> dict[str, Any]:
    d = float(ifm["spacing_m"])
    f_unamb = C_M_S / (2.0 * d)
    f_mid = 0.5 * (band_hz[0] + band_hz[1])
    delay = mismatch_delay_s(cable_mismatch_m, velocity_factor)
    rep: dict[str, Any] = {
        "spacing_m": d,
        "band_hz": list(band_hz),
        "unambiguous_max_hz": f_unamb,
        "unambiguous_ok": f_unamb >= band_hz[1],
        "max_spacing_for_band_m": C_M_S / (2.0 * band_hz[1]),
        # Bearing error (deg) per degree of phase error, at broadside, mid-band.
        "bearing_per_phase_deg": 1.0 / (2.0 * math.pi * d * f_mid / C_M_S),
        "mismatch_delay_s": delay,
        "window_hz": cal_window_hz(band_hz, delay, max_err_deg),
        "noaa_worst_err_deg": max(
            extrapolation_err_deg(delay, worst_band_offset_hz(f * 1e6, band_hz)) for f in NOAA_WX_MHZ
        ),
        "noaa_match_m": min(
            required_match_m(f * 1e6, band_hz, velocity_factor, max_err_deg) for f in NOAA_WX_MHZ
        ),
        "transmitters": [],
    }
    freqs = [t.freq_hz for t in txs]
    rep["slope_fit_possible"] = len(txs) >= 3 and (max(freqs) - min(freqs) >= MIN_SLOPE_SPAN_HZ if freqs else False)
    phases = []
    for tx in txs:
        row: dict[str, Any] = {"name": tx.name, "freq_hz": tx.freq_hz}
        worst = extrapolation_err_deg(delay, worst_band_offset_hz(tx.freq_hz, band_hz))
        row["worst_extrapolation_deg"] = worst
        row["in_window"] = worst <= max_err_deg
        if node is not None:
            g = tx_geometry(node, tx, ifm)
            row.update(g)
            phases.append(g["pred_phase_rad"])
        rep["transmitters"].append(row)
    if node is not None:
        bearings = [r["bearing_deg"] for r in rep["transmitters"]]
        spread = 0.0
        for i in range(len(bearings)):
            for j in range(i + 1, len(bearings)):
                spread = max(spread, abs((bearings[i] - bearings[j] + 180.0) % 360.0 - 180.0))
        rep["bearing_spread_deg"] = spread
        rep["sign_checkable"] = _sign_checkable(phases)
        n_par = 2 + int(rep["slope_fit_possible"])
        rep["azimuth_fit_possible"] = len(txs) > n_par and spread >= 30.0
    return rep


def format_plan(rep: dict[str, Any], *, max_err_deg: float, cable_mismatch_m: float, velocity_factor: float) -> str:
    b0, b1 = (x / 1e6 for x in rep["band_hz"])
    out = [
        f"Antenna spacing {rep['spacing_m']:.3f} m, operating band {b0:.3f}–{b1:.3f} MHz",
        f"  Unambiguous bearings up to {rep['unambiguous_max_hz'] / 1e6:.1f} MHz"
        + (
            "  [OK for the whole band]"
            if rep["unambiguous_ok"]
            else f"  [WARNING: bearings are ambiguous above it — spacing ≤ {rep['max_spacing_for_band_m']:.3f} m "
            "covers the whole band]"
        ),
        f"  Bearing precision at broadside: 1° of phase error ≈ {rep['bearing_per_phase_deg']:.2f}° of bearing",
        "",
        "Calibration transmitter frequency:",
        "  Any frequency measures the hardware phase. The limit is carrying it to the operating band",
        "  while the RX1/RX2 cable delay difference is unknown (error = 360° × delay × frequency gap).",
        f"  Assumed cable mismatch {cable_mismatch_m * 100:.0f} cm at velocity factor {velocity_factor:.2f}"
        f" = {rep['mismatch_delay_s'] * 1e9:.2f} ns"
        f" = {extrapolation_err_deg(rep['mismatch_delay_s'], 10e6):.2f}° per 10 MHz",
    ]
    w = rep["window_hz"]
    if w is None:
        out.append(f"  No single frequency keeps the whole band within {max_err_deg:.1f}° — match the cables or use ≥3")
    elif math.isinf(w[1]):
        out.append("  Cables matched exactly: any frequency works")
    else:
        out.append(f"  One transmitter keeps the whole band within {max_err_deg:.1f}°: {w[0] / 1e6:.1f}–{w[1] / 1e6:.1f} MHz")
    out.append(
        f"  NOAA weather (162.400–162.550 MHz): worst case {rep['noaa_worst_err_deg']:.1f}° across the band; "
        f"within {max_err_deg:.1f}° if the cables match to {rep['noaa_match_m'] * 100:.1f} cm"
    )
    out.append(
        f"  Or use ≥3 transmitters spanning ≥{MIN_SLOPE_SPAN_HZ / 1e6:.0f} MHz: the cable delay is then measured, "
        "not assumed"
    )
    if rep["transmitters"]:
        out.append("")
        has_geo = "bearing_deg" in rep["transmitters"][0]
        hdr = f"  {'name':<14}{'MHz':>10}{'worst°':>8}"
        if has_geo:
            hdr += f"{'km':>8}{'brg°':>7}{'elev°':>7}{'offaxis°':>9}{'pred°':>8}{'°/°az':>7}"
        out.append(hdr)
        for r in rep["transmitters"]:
            line = f"  {r['name'][:13]:<14}{r['freq_hz'] / 1e6:>10.3f}{r['worst_extrapolation_deg']:>8.1f}"
            if has_geo:
                line += (
                    f"{r['distance_km']:>8.1f}{r['bearing_deg']:>7.1f}{r['elevation_deg']:>7.2f}"
                    f"{r['off_axis_deg']:>9.1f}{math.degrees(_wrap(r['pred_phase_rad'])):>8.1f}"
                    f"{r['az_sensitivity']:>7.2f}"
                )
            if not r["in_window"] and not rep["slope_fit_possible"]:
                line += "  (outside window)"
            if has_geo and r["distance_km"] < 1.0:
                line += "  (very close: near-field/building reflections)"
            out.append(line)
        out.append(
            "  worst° = far-band-edge error if the cable delay is assumed rather than measured; °/°az = phase error per degree of "
            "baseline_azimuth_deg error (0 at endfire, so endfire sites tolerate a rough azimuth)"
        )
        out.append("")
        out.append(f"  Measure cable delay (slope): {'yes' if rep['slope_fit_possible'] else 'no'}")
        if "sign_checkable" in rep:
            out.append(
                f"  Verify antenna order (sign): {'yes' if rep['sign_checkable'] else 'no — add a site at another bearing'}"
            )
            out.append(
                f"  Fit baseline azimuth (--fit-azimuth): "
                f"{'yes' if rep['azimuth_fit_possible'] else 'no — needs more sites (≥3, ≥4 with slope) spread ≥30° in bearing'}"
            )
        else:
            out.append("  (no node position: pass --node LAT,LON,ALT_M or set upload.dev_position for geometry)")
    return "\n".join(out)


# ── window measurement (capture) ─────────────────────────────────────────────


def _ci16_to_c64(raw: bytes) -> np.ndarray:
    a = np.frombuffer(raw, dtype="<i2").astype(np.float32) * np.float32(1.0 / 32768.0)
    return a.view(np.complex64)


class WindowAssembler:
    """Collects contiguous two-channel blocks into fixed-length windows; a gap restarts the window."""

    def __init__(self, n_samples: int) -> None:
        self.n = int(n_samples)
        self.gaps = 0
        self._x1: list[np.ndarray] = []
        self._x2: list[np.ndarray] = []
        self._have = 0
        self._next: int | None = None
        self._epoch: int | None = None

    def _reset(self) -> None:
        self._x1, self._x2, self._have = [], [], 0

    def feed(self, blk: Any) -> tuple[np.ndarray, np.ndarray] | None:
        if blk.iq_rx2 is None:
            raise RuntimeError("block has no RX2 samples — radio is not streaming channels=2")
        x1, x2 = _ci16_to_c64(blk.iq), _ci16_to_c64(blk.iq_rx2)
        if len(x1) != len(x2):
            raise RuntimeError("RX1/RX2 block length mismatch")
        if self._next is not None and (blk.epoch != self._epoch or blk.sample0 != self._next):
            self.gaps += 1
            self._reset()
        self._epoch = blk.epoch
        self._next = int(blk.sample0) + len(x1)
        self._x1.append(x1)
        self._x2.append(x2)
        self._have += len(x1)
        if self._have < self.n:
            return None
        a1, a2 = np.concatenate(self._x1), np.concatenate(self._x2)
        self._x1, self._x2 = [a1[self.n :]], [a2[self.n :]]
        self._have = len(a1) - self.n
        return a1[: self.n], a2[: self.n]


def _slice_spectra(
    x1: np.ndarray, x2: np.ndarray, fs: float, centers_hz: list[float], half_bw_hz: float
) -> list[dict[str, Any]] | None:
    """Per-slice RX1/RX2 power density, cross power and peak-bin share from averaged FFTs."""
    nfft = 1 << int(math.ceil(math.log2(fs / 100.0)))  # ~100 Hz bins resolve an AM carrier
    nseg = len(x1) // nfft
    if nseg < 1:
        return None
    win = np.hanning(nfft).astype(np.float32)
    s11, s22 = np.zeros(nfft), np.zeros(nfft)
    s12 = np.zeros(nfft, dtype=complex)
    for i in range(0, nseg, 16):
        j = min(nseg, i + 16)
        a = np.fft.fft(x1[i * nfft : j * nfft].reshape(-1, nfft) * win, axis=1)
        b = np.fft.fft(x2[i * nfft : j * nfft].reshape(-1, nfft) * win, axis=1)
        s11 += np.sum(np.abs(a) ** 2, axis=0)
        s22 += np.sum(np.abs(b) ** 2, axis=0)
        s12 += np.sum(np.conj(a) * b, axis=0)
    freqs = np.fft.fftfreq(nfft, 1.0 / fs)
    out = []
    for c in centers_hz:
        m = np.abs(freqs - c) <= half_bw_hz
        nb = max(int(np.count_nonzero(m)), 1)
        tot = s11[m] + s22[m]
        peak = float(np.max(np.convolve(tot, np.ones(3), "same"))) if nb >= 3 else float(np.sum(tot))
        out.append(
            {
                "p1": float(np.sum(s11[m])) / nb,
                "p2": float(np.sum(s22[m])) / nb,
                "r12": complex(np.sum(s12[m])) / nb,
                "peak_frac": peak / max(float(np.sum(tot)), 1e-30),
            }
        )
    return out


def _headroom(x: np.ndarray) -> tuple[float, int]:
    """Peak |I| or |Q| in ADC counts, and how many samples sit at full scale."""
    counts = np.maximum(np.abs(x.real), np.abs(x.imag)) * 32768.0
    return float(np.max(counts, initial=0.0)), int(np.count_nonzero(counts >= FULL_SCALE_COUNTS - 1.0))


def _floor_stats(
    x1: np.ndarray, x2: np.ndarray, *, fs: float, mix_hz: float, lpf_hz: float, ref_offsets_hz: Iterable[float]
) -> dict[str, float]:
    """Station SNR over the quietest empty-channel slice, that slice's coherence/phase, AM carrier share."""
    refs = [
        mix_hz + o
        for o in ref_offsets_hz
        if abs(mix_hz + o) + lpf_hz <= 0.45 * fs and abs(mix_hz + o) >= lpf_hz + 20e3
    ]
    sl = _slice_spectra(x1, x2, fs, [mix_hz, *refs], lpf_hz)
    if sl is None:
        return {}
    st = sl[0]
    out: dict[str, float] = {"carrier_frac": st["peak_frac"]}
    if len(sl) > 1:
        fl = min(sl[1:], key=lambda s: s["p1"] * s["p2"])
        excess = min(st["p1"] / max(fl["p1"], 1e-30), st["p2"] / max(fl["p2"], 1e-30)) - 1.0
        out["snr_db"] = 10.0 * math.log10(max(excess, 1e-6))
        out["floor_coherence"] = abs(fl["r12"]) / max(math.sqrt(fl["p1"] * fl["p2"]), 1e-30)
        out["floor_phase_rad"] = math.atan2(fl["r12"].imag, fl["r12"].real)
    return out


def measure_window(
    x1: np.ndarray,
    x2: np.ndarray,
    *,
    fs: float,
    mix_hz: float,
    out_rate: int = OUT_RATE_HZ,
    lpf_hz: float = CHANNEL_LPF_HZ,
    ref_offsets_hz: Iterable[float] = REF_OFFSETS_HZ,
) -> tuple[dict[str, float], np.ndarray, np.ndarray, int]:
    """Mix the transmitter to DC and channelize both inputs with the same filters."""
    from scipy.signal import firwin, lfilter, resample_poly

    fr = Fraction(int(out_rate), int(round(fs))).limit_denominator(4096)
    rate = float(fs) * fr.numerator / fr.denominator
    lo = np.exp(-2j * np.pi * float(mix_hz) * np.arange(len(x1)) / float(fs)).astype(np.complex64)
    taps = firwin(129, float(lpf_hz), fs=rate)
    edge = len(taps) + int(0.01 * rate)

    def chan(x: np.ndarray) -> np.ndarray:
        y = resample_poly(x * lo, fr.numerator, fr.denominator)
        return lfilter(taps, 1.0, y)[edge:-edge]

    y1, y2 = chan(x1), chan(x2)
    e1, e2 = float(np.sum(np.abs(y1) ** 2)), float(np.sum(np.abs(y2) ** 2))
    r12 = complex(np.vdot(y1, y2))
    stats = {
        "phase_rad": math.atan2(r12.imag, r12.real),
        "coherence": abs(r12) / max(math.sqrt(e1 * e2), 1e-30),
        "p1": e1 / max(len(y1), 1),
        "p2": e2 / max(len(y2), 1),
        "r12_re": r12.real,
        "r12_im": r12.imag,
    }
    for ch, x in (("1", x1), ("2", x2)):
        stats[f"peak{ch}"], stats[f"clip{ch}"] = _headroom(x)
    stats.update(_floor_stats(x1, x2, fs=fs, mix_hz=mix_hz, lpf_hz=lpf_hz, ref_offsets_hz=ref_offsets_hz))
    return stats, y1, y2, int(round(rate))


def measure_stream(
    blocks: Iterable[Any],
    *,
    fs: float,
    tx_freq_hz: float,
    lo_hz: float,
    window_s: float,
    n_windows: int,
    settle_s: float,
    out_rate: int = OUT_RATE_HZ,
    lpf_hz: float = CHANNEL_LPF_HZ,
) -> dict[str, Any]:
    """Measure ``n_windows`` contiguous windows of one transmitter from an iqwire block stream."""
    asm = WindowAssembler(int(round(window_s * fs)))
    settle_left = int(round(settle_s * fs))
    windows: list[dict[str, float]] = []
    y1s: list[np.ndarray] = []
    y2s: list[np.ndarray] = []
    rate = out_rate
    for blk in blocks:
        center = float(blk.center_freq_hz or 0.0)
        if center and abs(center - lo_hz) > 1_000.0:
            continue  # still draining the previous tune
        if settle_left > 0:
            settle_left -= int(blk.nsamples)
            continue
        win = asm.feed(blk)
        if win is None:
            continue
        mix = tx_freq_hz - (center or lo_hz)
        stats, y1, y2, rate = measure_window(win[0], win[1], fs=fs, mix_hz=mix, out_rate=out_rate, lpf_hz=lpf_hz)
        windows.append(stats)
        y1s.append(y1)
        y2s.append(y2)
        if len(windows) >= n_windows:
            break
    return {
        "windows": windows,
        "gaps": asm.gaps,
        "rate_hz": rate,
        "y1": np.concatenate(y1s) if y1s else np.zeros(0, np.complex128),
        "y2": np.concatenate(y2s) if y2s else np.zeros(0, np.complex128),
    }


def _headroom_summary(windows: list[dict[str, float]]) -> dict[str, Any]:
    peaks = [w[k] for w in windows for k in ("peak1", "peak2") if k in w]
    if not peaks:
        return {}
    peak = max(peaks)
    if peak > FULL_SCALE_COUNTS:  # not 12-bit sign-extended samples: full scale unknown, no clip count
        return {"peak_dbfs": 20.0 * math.log10(max(peak, 1e-9) / 32768.0)}
    return {
        "peak_dbfs": 20.0 * math.log10(max(peak, 1e-9) / FULL_SCALE_COUNTS),
        "clipped": int(sum(w.get("clip1", 0) + w.get("clip2", 0) for w in windows)),
    }


def summarize_windows(
    windows: list[dict[str, float]],
    *,
    min_coherence: float,
    min_snr_db: float | None = MIN_SNR_DB,
    need_carrier: bool = False,
) -> dict[str, Any]:
    """
    ``ok`` only when the windows are coherent, the slice clears the empty-channel floor by
    ``min_snr_db`` (a common background is coherent too) and, for AM, a carrier is present.
    """
    head = _headroom_summary(windows)
    good = [w for w in windows if w["coherence"] >= min_coherence]
    if not good:
        return {
            "status": "weak",
            "n_windows": len(windows),
            "max_coherence": max((w["coherence"] for w in windows), default=0.0),
            **head,
        }
    extra: dict[str, Any] = dict(head)
    snrs = [w["snr_db"] for w in good if "snr_db" in w]
    if snrs:
        extra["snr_db"] = float(np.median(snrs))
        fl = [w for w in good if "floor_coherence" in w]
        extra["floor_coherence"] = float(np.median([w["floor_coherence"] for w in fl]))
        extra["floor_phase_rad"] = float(np.angle(np.mean(np.exp(1j * np.array([w["floor_phase_rad"] for w in fl])))))
    carrier = [w["carrier_frac"] for w in good if "carrier_frac" in w]
    if carrier:
        extra["carrier_frac"] = float(np.median(carrier))
    if min_snr_db is not None and "snr_db" in extra and extra["snr_db"] < min_snr_db:
        return {"status": "noise", "n_windows": len(windows), "n_used": len(good), **extra}
    if need_carrier and "carrier_frac" in extra and extra["carrier_frac"] < MIN_CARRIER_FRAC:
        return {"status": "no_carrier", "n_windows": len(windows), "n_used": len(good), **extra}
    r = sum(complex(w["r12_re"], w["r12_im"]) for w in good)
    ph = np.array([w["phase_rad"] for w in good])
    scatter = _circ_std(ph) if len(good) > 1 else 0.0
    return {
        **extra,
        "status": "ok",
        "n_windows": len(windows),
        "n_used": len(good),
        "phase_rad": math.atan2(r.imag, r.real),
        "scatter_rad": scatter,
        "sigma_rad": max(scatter / math.sqrt(len(good)), math.radians(0.5)),
        "coherence": float(np.median([w["coherence"] for w in good])),
        "imbalance_db": 10.0
        * math.log10(sum(w["p2"] for w in good) / max(sum(w["p1"] for w in good), 1e-30)),
    }


# ── solve ────────────────────────────────────────────────────────────────────


@dataclass
class Observation:
    tx: Transmitter
    phase_rad: float
    sigma_rad: float
    n_passes: int = 1
    pass_spread_rad: float | None = None
    imbalance_db: float | None = None
    peak_dbfs: float | None = None


def observations_from_manifests(manifests: list[dict[str, Any]]) -> list[Observation]:
    """One observation per transmitter; repeated passes (retunes) are combined."""
    groups: dict[tuple[str, float], list[tuple[Transmitter, dict[str, Any]]]] = {}
    for man in manifests:
        for o in man.get("observations") or []:
            s = o.get("summary") or {}
            if s.get("status") != "ok":
                continue
            t = o["transmitter"]
            tx = _make_tx(
                t["name"],
                float(t["freq_hz"]),
                float(t["lat"]),
                float(t["lon"]),
                t.get("alt_m"),
                pos_sigma_m=t.get("pos_sigma_m"),
                source=t.get("source"),
            )
            groups.setdefault((tx.name, round(tx.freq_hz)), []).append((tx, s))
    out = []
    for items in groups.values():
        ph = np.array([s["phase_rad"] for _, s in items])
        mean = float(np.angle(np.mean(np.exp(1j * ph))))
        spread = _circ_std(ph) if len(items) > 1 else None
        # Retune-to-retune spread is not divided down: the next retune can land anywhere in it.
        sigma = max(max(float(s["sigma_rad"]) for _, s in items), spread or 0.0)
        imb = [float(s["imbalance_db"]) for _, s in items if s.get("imbalance_db") is not None]
        peaks = [float(s["peak_dbfs"]) for _, s in items if s.get("peak_dbfs") is not None]
        out.append(
            Observation(
                items[0][0],
                mean,
                sigma,
                len(items),
                spread,
                float(np.mean(imb)) if imb else None,
                max(peaks) if peaks else None,
            )
        )
    return out


def _fit_grid(
    m: np.ndarray,
    w: np.ndarray,
    df: np.ndarray,
    geo_for_az: np.ndarray,
    sign: int,
    taus: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Cost / offset / best tau index per azimuth row for one sign."""
    costs = np.empty(len(geo_for_az))
    offs = np.empty(len(geo_for_az))
    best_t = np.empty(len(geo_for_az), dtype=int)
    slope_term = 2.0 * np.pi * taus[:, None] * df[None, :]
    for i, geo in enumerate(geo_for_az):
        r = m[None, :] - sign * geo[None, :] - slope_term
        z = np.sum(w * np.exp(1j * r), axis=1)
        off = np.angle(z)
        c = np.sum(w * (1.0 - np.cos(r - off[:, None])), axis=1)
        j = int(np.argmin(c))
        costs[i], offs[i], best_t[i] = c[j], off[j], j
    return costs, offs, best_t


def _fit_once(
    obs: list[Observation],
    node: tuple[float, float, float],
    ifm: dict[str, Any],
    *,
    band_hz: tuple[float, float] = (DEFAULT_BAND_MHZ[0] * 1e6, DEFAULT_BAND_MHZ[1] * 1e6),
    fit_slope: bool | None = None,
    fit_azimuth: bool = False,
    sign: int | None = None,
    cable_mismatch_m: float = 0.1,
    velocity_factor: float = DEFAULT_VELOCITY_FACTOR,
    azimuth_uncertainty_deg: float = 2.0,
    az_step_deg: float = 0.5,
) -> dict[str, Any]:
    """
    Fit ``raw = s·φ_geom + offset + slope·(f − f_ref)`` (the server's calibration model) to
    measured RX2-vs-RX1 phases of transmitters at known positions.
    """
    n = len(obs)
    if n < 1:
        raise ValueError("no usable transmitter measurements")
    warnings: list[str] = []
    f = np.array([o.tx.freq_hz for o in obs])
    m = np.array([o.phase_rad for o in obs])
    tilt = float(ifm.get("baseline_tilt_deg") or 0.0)
    az0 = float(ifm["baseline_azimuth_deg"])
    k = 2.0 * np.pi * float(ifm["spacing_m"]) * f / C_M_S
    vecs, dists = [], []
    for o in obs:
        enu = enu_vector(node, o.tx.position(node))
        dists.append(max(float(np.linalg.norm(enu)), 1.0))
        vecs.append(enu / dists[-1])
    V = np.array(vecs)
    # Listed-position uncertainty moves the predicted phase by up to k·sin(θ)·σ_pos/range.
    sin_axis = np.sqrt(np.clip(1.0 - (V @ baseline_unit(az0, tilt)) ** 2, 0.0, 1.0))
    pos_sig = k * sin_axis * np.array([o.tx.pos_sigma_m for o in obs]) / np.array(dists)
    sig = np.hypot(np.array([max(o.sigma_rad, 1e-3) for o in obs]), pos_sig)
    w = 1.0 / sig**2
    w = w / np.sum(w)
    fref = float(np.sum(w * f))
    df = f - fref
    span = float(f.max() - f.min())
    slope_ok = n >= 3 and span >= MIN_SLOPE_SPAN_HZ
    if fit_slope is None:
        fit_slope = slope_ok
    elif fit_slope and not slope_ok:
        raise ValueError(f"slope fit needs ≥3 transmitters spanning ≥{MIN_SLOPE_SPAN_HZ / 1e6:.0f} MHz")
    n_par = 1 + int(fit_slope) + int(fit_azimuth)
    if fit_azimuth and n <= n_par:
        raise ValueError(f"--fit-azimuth needs ≥{n_par + 1} transmitters (have {n})")

    def geo(azs: np.ndarray) -> np.ndarray:
        B = np.array([baseline_unit(a, tilt) for a in azs])
        return k[None, :] * (B @ V.T)

    def search(s: int, azs: np.ndarray, taus: np.ndarray) -> tuple[float, float, float, float, np.ndarray]:
        costs, offs, bt = _fit_grid(m, w, df, geo(azs), s, taus)
        i = int(np.argmin(costs))
        return float(costs[i]), float(azs[i]), float(taus[bt[i]]), float(offs[i]), costs

    coarse_az = np.arange(0.0, 360.0, az_step_deg) if fit_azimuth else np.array([az0])
    coarse_tau = np.linspace(-MAX_DELAY_S, MAX_DELAY_S, 401) if fit_slope else np.array([0.0])
    fits: dict[int, dict[str, Any]] = {}
    # With a level baseline, reversed antennas at azimuth A predict exactly the same phases as
    # normal order at A+180°, so a fitted azimuth also fixes the order (sign stays +1).
    absorb_sign = fit_azimuth and not sign and abs(tilt) < 1e-9
    for s in [sign] if sign else ([1] if absorb_sign else [1, -1]):
        c, az, tau, off, az_costs = search(s, coarse_az, coarse_tau)
        if fit_azimuth or fit_slope:
            half = 1.5 * az_step_deg
            fine_az = np.arange(az - half, az + half + 0.01, 0.02) % 360.0 if fit_azimuth else np.array([az0])
            fine_tau = (
                np.linspace(tau - 0.2e-9, tau + 0.2e-9, 81) if fit_slope else np.array([0.0])
            )
            c, az, tau, off, _ = search(s, fine_az, fine_tau)
        resid = _wrap(m - s * geo(np.array([az]))[0] - 2.0 * np.pi * tau * df - off)
        fits[s] = {
            "sign": s,
            "cost": c,
            "azimuth_deg": az % 360.0,
            "tau_s": tau,
            "offset_rad": float(_wrap(off)),
            "resid": resid,
            "rms_rad": float(math.sqrt(np.sum(w * resid**2))),
            "az_costs": az_costs,
        }

    meas_sigma = float(math.sqrt(np.mean(sig**2)))
    need = max(3.0 * meas_sigma, math.radians(10.0))
    if sign:
        best = fits[sign]
        sign_status = "forced"
    elif absorb_sign:
        best = fits[1]
        sign_status = "from_azimuth"
    elif n < 2:
        best = fits[1]
        sign_status = "assumed"
        warnings.append(
            "phase_sign assumed +1 (RX1→RX2 points along baseline_azimuth_deg); one transmitter cannot "
            "verify antenna order — add a second site at a different bearing"
        )
    else:
        best, other = sorted(fits.values(), key=lambda x: x["rms_rad"])
        if other["rms_rad"] - best["rms_rad"] >= need:
            sign_status = "verified"
        else:
            sign_status = "ambiguous"
            warnings.append(
                f"phase_sign not clearly determined (rms {math.degrees(best['rms_rad']):.1f}° vs "
                f"{math.degrees(other['rms_rad']):.1f}° for the reverse order) — add a site at a different bearing"
            )

    dof = n - n_par
    rms_corr = best["rms_rad"] * math.sqrt(n / dof) if dof > 0 else None
    fit_ok = rms_corr is None or rms_corr <= math.radians(MAX_FIT_RMS_DEG)
    if not fit_ok:
        warnings.insert(
            0,
            f"residual {math.degrees(rms_corr):.1f}° rms: the model does not explain these measurements, so "
            "the fitted azimuth, antenna order and cable delay mean nothing — check that RX1 and RX2 are "
            "matched (antennas, cables, any filter/preamp), the spacing, and multipath near the antennas",
        )
    if sign_status == "from_azimuth" and fit_ok:
        off = abs((best["azimuth_deg"] - az0 + 180.0) % 360.0 - 180.0)
        if off > 90.0:
            warnings.append(
                f"fitted baseline azimuth {best['azimuth_deg']:.1f}° is {off:.0f}° from the configured "
                f"{az0:.1f}°; with RX1/RX2 swapped it is {(best['azimuth_deg'] + 180.0) % 360.0:.1f}° "
                f"({180.0 - off:.0f}° off), so the cables are probably the other way round (the fitted "
                "azimuth already accounts for it)"
            )

    az_ambiguous = False
    if fit_azimuth:
        az_costs = best["az_costs"]
        sep = np.abs(((coarse_az - best["azimuth_deg"]) + 180.0) % 360.0 - 180.0)
        far = sep > 10.0
        if np.any(far):
            alt_rms = math.sqrt(float(np.min(az_costs[far])) * 2.0)
            if alt_rms - best["rms_rad"] < need:
                az_ambiguous = True
                j = int(np.argmin(np.where(far, az_costs, np.inf)))
                if fit_ok:
                    warnings.append(
                        f"baseline azimuth ambiguous: {best['azimuth_deg']:.1f}° and {coarse_az[j]:.1f}° fit "
                        "about equally — add sites at other bearings or keep the measured azimuth"
                    )

    base = max(rms_corr or 0.0, meas_sigma, math.radians(SIGMA_FLOOR_DEG))
    geom = 0.0
    if dof <= 0 and not fit_azimuth:
        sens = [tx_geometry(node, o.tx, ifm)["az_sensitivity"] for o in obs]
        geom = math.radians(azimuth_uncertainty_deg) * float(np.mean(sens))
    edges = np.array(band_hz)
    if fit_slope:
        sxx = float(np.sum((f - f.mean()) ** 2))
        extrap = base * float(np.max(np.sqrt(1.0 / n + (edges - f.mean()) ** 2 / sxx)))
    else:
        extrap = math.radians(
            extrapolation_err_deg(
                mismatch_delay_s(cable_mismatch_m, velocity_factor), float(np.max(np.abs(edges - fref)))
            )
        )
    sigma = min(math.pi, math.sqrt(base**2 + geom**2 + extrap**2))

    for o in obs:
        if o.pass_spread_rad is not None and o.pass_spread_rad > math.radians(10.0):
            warnings.append(
                f"{o.tx.name}: phase moved {math.degrees(o.pass_spread_rad):.1f}° between retunes — the "
                "RX1/RX2 phase is not stable across tuning; calibration will not hold"
            )
    imb = [o.imbalance_db for o in obs if o.imbalance_db is not None]
    bad = [x for x in imb if abs(x) > MAX_ABS_IMBALANCE_DB]
    if bad:
        warnings.append(
            f"RX2/RX1 power differs by more than {MAX_ABS_IMBALANCE_DB:.0f} dB on {len(bad)}/{len(imb)} stations "
            f"({min(imb):+.1f} to {max(imb):+.1f} dB): the inputs are not matched, which lets leakage and "
            "reflections pull the weaker input's phase — check its antenna, cable and any filter/preamp "
            f"(live captures beyond {MAX_ABS_IMBALANCE_DB:.0f} dB get no direction)"
        )
    hot = [o.tx.name for o in obs if o.peak_dbfs is not None and o.peak_dbfs > HEADROOM_WARN_DBFS]
    if hot:
        warnings.append(
            f"{', '.join(hot)}: input within {-HEADROOM_WARN_DBFS:.0f} dB of full scale (or clipping) while "
            "measured — a strong station in the tuned window overloads the radio; lower --gain"
        )
    delay_bound = max(3.0 * mismatch_delay_s(cable_mismatch_m, velocity_factor), 2e-9)
    if fit_slope and fit_ok and abs(best["tau_s"]) > delay_bound:
        warnings.append(
            f"fitted cable delay {best['tau_s'] * 1e9:.1f} ns is "
            f"{abs(best['tau_s']) * velocity_factor * C_M_S:.1f} m of coax at velocity factor "
            f"{velocity_factor:.2f}; if the feedlines are matched (--cable-mismatch-m {cable_mismatch_m:g}) "
            "the fit is absorbing errors it cannot model (multipath, too few stations)"
        )

    geo_best = geo(np.array([best["azimuth_deg"]]))[0]
    rows = [
        {
            "name": o.tx.name,
            "freq_hz": o.tx.freq_hz,
            "measured_deg": math.degrees(o.phase_rad),
            "predicted_deg": math.degrees(float(_wrap(best["sign"] * geo_best[i]))),
            "residual_deg": math.degrees(float(best["resid"][i])),
            "sigma_deg": math.degrees(float(sig[i])),
            "pos_sigma_deg": math.degrees(float(pos_sig[i])),
            "bearing_deg": math.degrees(math.atan2(V[i][0], V[i][1])) % 360.0,
            "passes": o.n_passes,
        }
        for i, o in enumerate(obs)
    ]
    return {
        "phase_sign": int(best["sign"]),
        "sign_status": sign_status,
        "phase_offset_rad": best["offset_rad"],
        "phase_slope_rad_per_hz": 2.0 * math.pi * best["tau_s"] if fit_slope else 0.0,
        "delay_s": best["tau_s"] if fit_slope else None,
        "phase_ref_freq_hz": fref,
        "phase_cal_sigma_rad": sigma,
        "sigma_parts_deg": {
            "fit_or_measurement": math.degrees(base),
            "geometry": math.degrees(geom),
            "band_extrapolation": math.degrees(extrap),
        },
        "rms_deg": math.degrees(best["rms_rad"]),
        "dof": dof,
        "fit_slope": bool(fit_slope),
        "fit_azimuth": bool(fit_azimuth),
        "baseline_azimuth_deg": best["azimuth_deg"] if fit_azimuth else az0,
        "azimuth_ambiguous": az_ambiguous,
        "fit_ok": fit_ok,
        "n_transmitters": n,
        "residuals": rows,
        "warnings": warnings,
    }


def _residual_under(res: dict[str, Any], o: Observation, node: tuple, ifm: dict[str, Any]) -> float:
    """Measured minus predicted phase of ``o`` under a fitted calibration."""
    enu = enu_vector(node, o.tx.position(node))
    v = enu / max(float(np.linalg.norm(enu)), 1.0)
    b = baseline_unit(res["baseline_azimuth_deg"], float(ifm.get("baseline_tilt_deg") or 0.0))
    geo = 2.0 * np.pi * float(ifm["spacing_m"]) * o.tx.freq_hz / C_M_S * float(b @ v)
    pred = (
        res["phase_sign"] * geo
        + res["phase_offset_rad"]
        + res["phase_slope_rad_per_hz"] * (o.tx.freq_hz - res["phase_ref_freq_hz"])
    )
    return float(_wrap(o.phase_rad - pred))


def _outlier_limit_deg(sigma_deg: float, scatter_deg: float = 0.0) -> float:
    return max(3.0 * math.hypot(sigma_deg, SIGMA_FLOOR_DEG, scatter_deg), OUTLIER_MIN_DEG)


def fit_calibration(
    obs: list[Observation],
    node: tuple[float, float, float],
    ifm: dict[str, Any],
    *,
    reject_outliers: bool = True,
    **kw: Any,
) -> dict[str, Any]:
    """
    ``_fit_once`` plus outlier rejection. A station can look clean (coherent, steady) yet be
    biased: a reflection off a house dominating one direction, or a station running from its
    auxiliary site. A few such stations pull the plain fit into a compromise that spreads their
    error over everyone, so the worst residual does not identify them. Instead stations are
    removed one at a time (whichever removal fits the rest best) until every remaining residual
    is within ``_outlier_limit_deg``. Removed stations within that limit of the clean fit, widened
    by the clean fit's own scatter, are put back (so a uniformly noisy site loses nothing).
    Up to a third of the stations may go with ≥2 spare kept; with enough stations, up to half,
    as long as the core keeps ≥3 spare. Losing more than a third marks the result ``core_only``
    (the site, not a few stations, is suspect). If no clean core exists nothing is removed.
    """
    res = _fit_once(obs, node, ifm, **kw)
    if not reject_outliers:
        return {**res, "dropped": []}
    if kw.get("fit_slope") is None:
        kw["fit_slope"] = res["fit_slope"]
    sig_deg = {id(o): r["sigma_deg"] for o, r in zip(obs, res["residuals"])}
    n_par = 1 + int(kw["fit_slope"]) + int(kw.get("fit_azimuth", False))

    def clean(r: dict[str, Any]) -> bool:
        return all(abs(x["residual_deg"]) <= _outlier_limit_deg(x["sigma_deg"]) for x in r["residuals"])

    def fit(sub: list[Observation], quick: bool) -> dict[str, Any] | None:
        try:
            return _fit_once(sub, node, ifm, **kw, **({"az_step_deg": 2.0} if quick else {}))
        except ValueError:
            return None

    keep, cur = list(obs), res
    n = len(obs)
    max_drop = max(min(n // 3, n - n_par - 2), n - max(n_par + 3, (n + 1) // 2))
    while not clean(cur) and n - len(keep) < max_drop:
        trials = [(j, fit(keep[:j] + keep[j + 1 :], True)) for j in range(len(keep))]
        trials = [(j, t) for j, t in trials if t is not None]
        if not trials:
            break
        j, cur = min(trials, key=lambda jt: jt[1]["rms_deg"])
        keep = keep[:j] + keep[j + 1 :]
    if len(keep) == len(obs) or not clean(cur):
        return {**res, "dropped": []}
    final = fit(keep, False)
    if final is None:
        return {**res, "dropped": []}
    kept = {id(o) for o in keep}
    scatter = final["sigma_parts_deg"]["fit_or_measurement"]
    back = {
        id(o)
        for o in obs
        if id(o) not in kept
        and math.degrees(abs(_residual_under(final, o, node, ifm))) <= _outlier_limit_deg(sig_deg[id(o)], scatter)
    }
    if back:
        kept |= back
        final = fit([o for o in obs if id(o) in kept], False) or final
    dropped = []
    for o in obs:
        if id(o) in kept:
            continue
        miss = math.degrees(_residual_under(final, o, node, ifm))
        dropped.append(
            {
                "name": o.tx.name,
                "freq_hz": o.tx.freq_hz,
                "measured_deg": math.degrees(o.phase_rad),
                "miss_deg": miss,
                "sigma_deg": sig_deg[id(o)],
                "bearing_deg": tx_geometry(node, o.tx, ifm)["bearing_deg"],
                "passes": o.n_passes,
            }
        )
    final["dropped"] = dropped
    final["core_only"] = len(dropped) > n // 3
    if not dropped:
        return final
    names = ", ".join(f"{d['name']} ({d['bearing_deg']:.0f}°, {abs(d['miss_deg']):.0f}° off)" for d in dropped)
    final["warnings"].append(
        f"left out {len(dropped)} station(s) the others disagree with: {names} — multipath "
        "(nearby buildings/terrain in that direction) or a transmitter not at its listed site"
    )
    if final["core_only"]:
        final["warnings"].append(
            f"the fit rests on {n - len(dropped)} of {n} stations: this site distorts too many directions "
            "to trust (move the antennas clear of buildings), or pin trusted stations with --only"
        )
    return final


def config_block(result: dict[str, Any], *, now: dt.datetime | None = None) -> dict[str, Any]:
    now = now or dt.datetime.now(dt.timezone.utc)
    block = {
        "phase_sign": result["phase_sign"],
        "phase_offset_rad": round(result["phase_offset_rad"], 5),
        "phase_slope_rad_per_hz": float(f"{result['phase_slope_rad_per_hz']:.6e}"),
        "phase_ref_freq_hz": round(result["phase_ref_freq_hz"], 1),
        "phase_cal_sigma_rad": round(result["phase_cal_sigma_rad"], 4),
        "calibration_source": f"ground_tx:{result['n_transmitters']}",
        "calibrated_at": now.replace(microsecond=0).isoformat().replace("+00:00", "Z"),
    }
    if result.get("fit_azimuth"):
        block["baseline_azimuth_deg"] = round(result["baseline_azimuth_deg"], 2)
    return block


def write_config(path: str, block: dict[str, Any]) -> str:
    """Merge ``block`` into ``interferometer`` (replacing any old calibration); returns the backup path."""
    from gp_config import INTERFEROMETER_CAL_KEYS

    with open(path, encoding="utf-8") as f:
        cfg = json.load(f)
    ifm = cfg.get("interferometer")
    if not isinstance(ifm, dict):
        raise ValueError(f"{path} has no interferometer block")
    stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    backup = f"{path}.bak-{stamp}"
    shutil.copy2(path, backup)
    for key in INTERFEROMETER_CAL_KEYS:
        ifm.pop(key, None)
    ifm.update(block)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)
    return backup


def format_solution(result: dict[str, Any], block: dict[str, Any]) -> str:
    out = [f"  {'name':<14}{'MHz':>10}{'brg°':>6}{'meas°':>8}{'pred°':>8}{'resid°':>8}{'σ°':>6}{'passes':>7}"]
    for r in result["residuals"]:
        out.append(
            f"  {r['name'][:13]:<14}{r['freq_hz'] / 1e6:>10.3f}{r['bearing_deg']:>6.0f}{r['measured_deg']:>8.1f}"
            f"{r['predicted_deg']:>8.1f}{r['residual_deg']:>8.1f}{r['sigma_deg']:>6.1f}{r['passes']:>7d}"
        )
    for d in result.get("dropped") or []:
        out.append(
            f"  {d['name'][:13]:<14}{d['freq_hz'] / 1e6:>10.3f}{d['bearing_deg']:>6.0f}{d['measured_deg']:>8.1f}"
            f"{'':>8}{d['miss_deg']:>8.1f}{d['sigma_deg']:>6.1f}{d['passes']:>7d}  left out"
        )
    p = result["sigma_parts_deg"]
    out += [
        "",
        f"  phase_sign {result['phase_sign']:+d} ({result['sign_status']}), "
        f"offset {math.degrees(result['phase_offset_rad']):.1f}°, "
        + (
            f"cable delay {result['delay_s'] * 1e9:.2f} ns (fitted)"
            if result["fit_slope"]
            else "slope 0 (not measurable from these sites)"
        ),
        f"  fit rms {result['rms_deg']:.1f}° with {result['dof']} degrees of freedom",
        f"  phase_cal_sigma {math.degrees(result['phase_cal_sigma_rad']):.1f}° = fit/measurement "
        f"{p['fit_or_measurement']:.1f}° ⊕ geometry {p['geometry']:.1f}° ⊕ band extrapolation "
        f"{p['band_extrapolation']:.1f}°",
    ]
    if result["fit_azimuth"]:
        out.append(f"  fitted baseline_azimuth_deg {result['baseline_azimuth_deg']:.2f}")
    for wmsg in result["warnings"]:
        out.append(f"  WARNING: {wmsg}")
    out += ["", '"interferometer" calibration keys:', json.dumps(block, indent=2)]
    return "\n".join(out)


# ── CLI ──────────────────────────────────────────────────────────────────────


def _band_hz(spec: str) -> tuple[float, float]:
    lo, hi = (float(x) * 1e6 for x in str(spec).split(","))
    if not (0 < lo < hi):
        raise ValueError(f"--band-mhz {spec!r}: expected LO,HI")
    return lo, hi


def _load_cfg(args: argparse.Namespace) -> tuple[dict[str, Any], str]:
    from gp_config import apply_config_arg

    path = apply_config_arg(args)
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f), path
    except OSError:
        return {}, path


def _layout(cfg: dict[str, Any], args: argparse.Namespace) -> dict[str, Any]:
    from gp_config import INTERFEROMETER_CAL_KEYS, interferometer_section

    ifm = dict(interferometer_section(cfg) or {})
    if getattr(args, "spacing_m", None) is not None:
        ifm["spacing_m"] = float(args.spacing_m)
    if getattr(args, "baseline_azimuth_deg", None) is not None:
        ifm["baseline_azimuth_deg"] = float(args.baseline_azimuth_deg) % 360.0
    ifm.setdefault("baseline_tilt_deg", 0.0)
    if "spacing_m" not in ifm or "baseline_azimuth_deg" not in ifm:
        raise ValueError(
            "no interferometer layout: set interferometer.spacing_m and baseline_azimuth_deg in config.json "
            "(or pass --spacing-m and --baseline-azimuth-deg)"
        )
    for key in INTERFEROMETER_CAL_KEYS:
        ifm.pop(key, None)
    return ifm


def _add_common(p: argparse.ArgumentParser) -> None:
    p.add_argument("--config", help="config.json (default: GUARDPOLICE_CONFIG or next to this script)")
    p.add_argument("--node", help="node LAT,LON,ALT_M (default: live GPS fix, then upload.dev_position)")
    p.add_argument("--band-mhz", default=f"{DEFAULT_BAND_MHZ[0]},{DEFAULT_BAND_MHZ[1]}", help="operating band")
    p.add_argument("--cable-mismatch-m", type=float, default=0.1, help="RX1/RX2 feedline length difference bound")
    p.add_argument("--velocity-factor", type=float, default=DEFAULT_VELOCITY_FACTOR)
    p.add_argument("--max-extrapolation-deg", type=float, default=5.0)
    p.add_argument("--spacing-m", type=float, help="override interferometer.spacing_m")
    p.add_argument("--baseline-azimuth-deg", type=float, help="override interferometer.baseline_azimuth_deg")


def _add_tx(p: argparse.ArgumentParser) -> None:
    p.add_argument("--tx", action="append", help="NAME,FREQ_MHZ,LAT,LON[,ALT_M] (repeatable)")
    p.add_argument("--tx-file", help="JSON list of {name, freq_mhz, lat, lon, alt_m[, pos_sigma_m]}")
    p.add_argument(
        "--discover", action="store_true", help="add FM (FCC) and ASOS/AWOS (FAA) transmitters near the node"
    )
    _add_discover_opts(p)
    _add_select_opts(p)


def _add_select_opts(p: argparse.ArgumentParser) -> None:
    p.add_argument("--only", help="comma-separated call signs/names to use (e.g. WHAD,WTKM,WHQG)")
    p.add_argument("--exclude", help="comma-separated call signs/names to leave out")


def _add_discover_opts(p: argparse.ArgumentParser) -> None:
    p.add_argument("--no-fm", dest="fm", action="store_false", help="skip the FCC FM lookup")
    p.add_argument("--no-awos", dest="awos", action="store_false", help="skip the FAA ASOS/AWOS lookup")
    p.add_argument("--radius-km", type=float, default=100.0, help="FM search radius")
    p.add_argument("--min-km", type=float, default=10.0, help="skip closer FM sites (overload, near field)")
    p.add_argument("--max-fm", type=int, default=10, help="FM stations to select (spread over bearing)")
    p.add_argument("--max-awos", type=int, default=3)
    p.add_argument(
        "--awos-pos-sigma-m",
        type=float,
        default=300.0,
        help="assumed error of an AWOS position (sensor vs transmitter antenna); down-weights it in the fit",
    )
    p.add_argument("--allow-horizontal", action="store_true", help="also use horizontally polarized FM stations")
    p.add_argument("--refresh", action="store_true", help="re-download the FAA frequency file even if this cycle is cached")


def _lookup_cache_dir() -> str:
    return os.path.join(CLIENT_DIR, "recordings", "aoa_cal", "tx_cache")


def run_discover(args: argparse.Namespace, node: tuple[float, float, float]) -> dict[str, Any]:
    from aoa_tx_lookup import discover, format_report

    rep = discover(
        node,
        _lookup_cache_dir(),
        fm=args.fm,
        awos=args.awos,
        radius_km=args.radius_km,
        min_km=args.min_km,
        n_fm=args.max_fm,
        n_awos=args.max_awos,
        awos_pos_sigma_m=args.awos_pos_sigma_m,
        allow_horizontal=args.allow_horizontal,
        refresh=args.refresh,
    )
    print(format_report(rep))
    print("")
    if not rep["selected"]:
        raise ValueError("no usable transmitters found near the node: " + "; ".join(rep["errors"] or ["none in range"]))
    return rep


def _add_solve_opts(p: argparse.ArgumentParser) -> None:
    p.add_argument("--fit-azimuth", action="store_true", help="also fit baseline_azimuth_deg (≥3 sites)")
    slope = p.add_mutually_exclusive_group()
    slope.add_argument("--fit-slope", dest="fit_slope", action="store_true", default=None)
    slope.add_argument("--no-fit-slope", dest="fit_slope", action="store_false")
    p.add_argument("--sign", type=int, choices=(1, -1), help="force phase_sign instead of fitting it")
    p.add_argument("--azimuth-uncertainty-deg", type=float, default=2.0, help="used when the fit has no spare dof")
    p.add_argument("--write-config", action="store_true", help="write the result into config.json (backup kept)")
    p.add_argument("--json", action="store_true", help="print the full result as JSON")


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[1] if __doc__ else None)
    ap.add_argument("--log-level", default="INFO", choices=("DEBUG", "INFO", "WARNING", "ERROR"))
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("discover", help="find FM and ASOS/AWOS calibration transmitters near the node")
    _add_common(p)
    _add_discover_opts(p)
    p.add_argument("--out", help="tx file to write (default recordings/aoa_cal/transmitters_<UTC stamp>.json)")
    p.add_argument("--verbose", action="store_true", help="also list rejected stations and why")

    p = sub.add_parser("plan", help="usable transmitter frequencies and geometry for this antenna spacing")
    _add_common(p)
    _add_tx(p)

    p = sub.add_parser("capture", help="record each transmitter on RX1+RX2, then solve")
    _add_common(p)
    _add_tx(p)
    _add_solve_opts(p)
    p.add_argument("--windows", type=int, default=10, help="1-second windows per transmitter per pass")
    p.add_argument("--window-s", type=float, default=1.0)
    p.add_argument("--settle-s", type=float, default=0.5, help="discard after each tune")
    p.add_argument("--repeat", type=int, default=2, help="passes over the list (retune stability check)")
    p.add_argument("--min-coherence", type=float, default=0.8, help="reject weaker windows")
    p.add_argument(
        "--min-snr-db",
        type=float,
        default=MIN_SNR_DB,
        help="reject a station not this far above the empty-channel floor (a common background is coherent too)",
    )
    p.add_argument("--gain", type=float, help="RX gain dB (default pluto.gain_db)")
    p.add_argument("--sample-rate", type=int, help="default pluto.sample_rate_hz")
    p.add_argument("--out-dir", help="default recordings/aoa_cal/<UTC stamp>")
    p.add_argument("--no-solve", action="store_true")

    p = sub.add_parser("solve", help="fit calibration from capture manifest(s)")
    _add_common(p)
    _add_solve_opts(p)
    _add_select_opts(p)
    p.add_argument("manifests", nargs="+", help="manifest.json from capture")
    return ap


def sidecar_node(cfg: dict[str, Any], *, max_age_s: float = 86400.0) -> tuple[float, float, float] | None:
    """NMEA fix stamped into the newest capture ``_rx.json`` (the trap owns the GPS port while running)."""
    from gp_channel_plan import captures_dir

    d = captures_dir(cfg)
    try:
        sides = [os.path.join(d, n) for n in os.listdir(d) if n.endswith("_rx.json")]
    except OSError:
        return None
    now = time.time()
    for path in sorted(sides, key=os.path.getmtime, reverse=True):
        if now - os.path.getmtime(path) > max_age_s:
            break
        try:
            with open(path, encoding="utf-8") as f:
                obj = json.load(f)
            return float(obj["lat"]), float(obj["lon"]), float(obj["alt_m"])
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return None


def _resolve_node(args: argparse.Namespace, cfg: dict[str, Any], *, live_gps: bool) -> tuple[tuple, str] | None:
    if args.node:
        return parse_node(args.node), "cli"
    if live_gps:
        pos = gps_node(cfg)
        if pos is not None:
            return pos, "gps"
        pos = sidecar_node(cfg)
        if pos is not None:
            return pos, "gps (latest capture)"
    pos = config_node(cfg)
    if pos is not None:
        return pos, "config"
    return None


def cmd_discover(args: argparse.Namespace) -> int:
    from aoa_tx_lookup import write_tx_file

    cfg, _ = _load_cfg(args)
    node_src = _resolve_node(args, cfg, live_gps=True)
    if node_src is None:
        print("no node position: GPS has no 3D fix and upload.dev_position is unset — pass --node", file=sys.stderr)
        return 2
    node, node_from = node_src
    print(f"node {node[0]:.5f},{node[1]:.5f} {node[2]:.0f} m ({node_from})")
    rep = run_discover(args, node)
    if args.verbose:
        print("rejected:")
        for s in rep["skipped"]:
            print(f"  {s}")
        print("")
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out = args.out or os.path.join(CLIENT_DIR, "recordings", "aoa_cal", f"transmitters_{stamp}.json")
    write_tx_file(out, rep)
    print(f"wrote {out}\nnext: python3 wip/aoa_calibrate.py plan --tx-file {out}")
    return 0


def cmd_plan(args: argparse.Namespace) -> int:
    cfg, _ = _load_cfg(args)
    ifm = _layout(cfg, args)
    node = _resolve_node(args, cfg, live_gps=bool(args.discover))
    txs = gather_transmitters(args, node[0] if node else None)
    rep = plan_report(
        ifm,
        node[0] if node else None,
        txs,
        band_hz=_band_hz(args.band_mhz),
        cable_mismatch_m=args.cable_mismatch_m,
        velocity_factor=args.velocity_factor,
        max_err_deg=args.max_extrapolation_deg,
    )
    print(
        format_plan(
            rep,
            max_err_deg=args.max_extrapolation_deg,
            cable_mismatch_m=args.cable_mismatch_m,
            velocity_factor=args.velocity_factor,
        )
    )
    return 0


def _solve_and_report(
    args: argparse.Namespace, manifests: list[dict[str, Any]], cfg_path: str
) -> int:
    man0 = manifests[0]
    ifm = dict(man0["interferometer"])
    if args.baseline_azimuth_deg is not None:
        ifm["baseline_azimuth_deg"] = float(args.baseline_azimuth_deg) % 360.0
    if args.spacing_m is not None:
        ifm["spacing_m"] = float(args.spacing_m)
    node = parse_node(args.node) if args.node else tuple(man0["node"][k] for k in ("lat", "lon", "alt_m"))
    obs = select_stations(
        observations_from_manifests(manifests),
        getattr(args, "only", None),
        getattr(args, "exclude", None),
        key=lambda o: o.tx.name,
        strict=args.cmd == "solve",
    )
    if not obs:
        print("no usable transmitter measurements (all weak?) — nothing to solve", file=sys.stderr)
        return 1
    result = fit_calibration(
        obs,
        node,
        ifm,
        band_hz=_band_hz(args.band_mhz),
        fit_slope=args.fit_slope,
        fit_azimuth=args.fit_azimuth,
        sign=args.sign,
        cable_mismatch_m=args.cable_mismatch_m,
        velocity_factor=args.velocity_factor,
        azimuth_uncertainty_deg=args.azimuth_uncertainty_deg,
        reject_outliers=not getattr(args, "only", None),
    )
    block = config_block(result)
    if args.json:
        print(json.dumps({**result, "config": block}, indent=2))
    else:
        print(format_solution(result, block))
    if args.write_config:
        if not result["fit_ok"]:
            print("not writing config: the fit does not explain the measurements (see warnings)", file=sys.stderr)
            return 1
        if result["sign_status"] == "ambiguous" or result["azimuth_ambiguous"]:
            print("not writing config: the fit is ambiguous (see warnings)", file=sys.stderr)
            return 1
        if result.get("core_only"):
            print(
                "not writing config: most stations disagree with the fit (see warnings); "
                "pin the ones you trust with --only to write it anyway",
                file=sys.stderr,
            )
            return 1
        backup = write_config(cfg_path, block)
        print(f"\nwrote {cfg_path} (previous saved as {backup}); restart guardpolice_client.py to use it")
    return 0


def cmd_solve(args: argparse.Namespace) -> int:
    _, cfg_path = _load_cfg(args)
    manifests = []
    for path in args.manifests:
        with open(path, encoding="utf-8") as f:
            man = json.load(f)
        if man.get("kind") != MANIFEST_KIND:
            raise ValueError(f"{path} is not an aoa_calibrate capture manifest")
        manifests.append(man)
    return _solve_and_report(args, manifests, cfg_path)


def format_capture_line(
    p: int, tx: Transmitter, s: dict[str, Any], *, min_coherence: float, min_snr_db: float | None
) -> str:
    head = f"pass {p} {tx.name:<14} {tx.freq_hz / 1e6:9.3f} MHz  "
    parts: list[str] = []
    if "snr_db" in s:
        parts.append(f"snr {s['snr_db']:4.1f} dB")
    if "peak_dbfs" in s:
        parts.append(f"peak {s['peak_dbfs']:5.1f} dBFS" + (f" CLIPPED x{s['clipped']}" if s.get("clipped") else ""))
    if not _in_fm_band(tx.freq_hz) and s.get("floor_coherence", 0.0) >= COMMON_FLOOR_COHERENCE:
        parts.append(f"common background (coherence {s['floor_coherence']:.2f})")
    tail = ("  " + "  ".join(parts)) if parts else ""
    st = s["status"]
    if st == "ok":
        return (
            head + f"phase {math.degrees(s['phase_rad']):7.1f}°  scatter {math.degrees(s['scatter_rad']):5.1f}°  "
            f"coherence {s['coherence']:.3f}  imbalance {s['imbalance_db']:+.1f} dB  ({s['n_used']}/{s['n_windows']})"
            + tail
        )
    if st == "noise":
        return head + f"rejected: not above the empty-channel floor (snr < {min_snr_db:g} dB)" + tail
    if st == "no_carrier":
        return head + f"rejected: no AM carrier (carrier {s.get('carrier_frac', 0.0):.0%} of slice power)" + tail
    return head + f"too weak (best coherence {s['max_coherence']:.2f} < {min_coherence})" + tail


def _in_fm_band(freq_hz: float) -> bool:
    """In the FM band the quietest "empty" slice may still hold a neighbour's skirt, which is coherent."""
    return 87.5e6 <= freq_hz <= 108.0e6


def common_background_note(observations: list[dict[str, Any]]) -> str | None:
    """One warning when empty channels outside the FM band are coherent: a noise source near the antennas."""
    fl = [
        o["summary"]
        for o in observations
        if "floor_coherence" in o["summary"] and not _in_fm_band(float(o["transmitter"]["freq_hz"]))
    ]
    hot = [s for s in fl if s["floor_coherence"] >= COMMON_FLOOR_COHERENCE]
    if not hot:
        return None
    return (
        f"empty channels are coherent between RX1 and RX2 on {len(hot)}/{len(fl)} measurements: both antennas "
        "hear one nearby broadband noise source (computer, USB/Ethernet, power supply, LED driver); "
        "it fills empty channels and pulls weak stations' phases — move it away from the antennas or shield it"
    )


def _safe_name(name: str) -> str:
    return "".join(c if c.isalnum() or c in "-_" else "_" for c in name)[:40] or "tx"


def cmd_capture(args: argparse.Namespace) -> int:
    import zmq

    from get_ch_bw_from_wav import write_stereo_iq_wav
    from gp_config import pluto_ctl_port, pluto_gain_db, pluto_rx_channels
    from iqwire import parse_iqw_message, split_rx2
    from pluto_ctl import _pluto_cfg, _zmq_req, ping_ctl
    from receivers.pluto import local_bind_ip_for, stream_start, stream_stop

    cfg, cfg_path = _load_cfg(args)
    ifm = _layout(cfg, args)
    node_src = _resolve_node(args, cfg, live_gps=True)
    if node_src is None:
        print("no node position: GPS has no 3D fix and upload.dev_position is unset — pass --node", file=sys.stderr)
        return 2
    node, node_from = node_src
    txs = gather_transmitters(args, node)
    if not txs:
        print("no transmitters: pass --tx, --tx-file and/or --discover", file=sys.stderr)
        return 2
    pcfg = _pluto_cfg(cfg)
    if pluto_rx_channels(pcfg) != 2:
        _log.warning("pluto.rx_channels is not 2 in config — requesting channels=2 for calibration anyway")
    fs = int(args.sample_rate or pcfg.get("sample_rate_hz") or pcfg.get("stream_sample_rate_hz", 2_048_000))
    gain = float(args.gain if args.gain is not None else pluto_gain_db(cfg, pcfg, default=30.0))
    tune_offset = float(cfg.get("tune_offset_hz", 400_000))
    if abs(tune_offset) + CHANNEL_LPF_HZ > 0.45 * fs:
        print(f"tune_offset_hz {tune_offset:.0f} does not fit fs={fs}", file=sys.stderr)
        return 2

    host = pcfg.get("host") or "192.168.2.1"
    bind_ip = pcfg.get("bind") or local_bind_ip_for(str(host))
    pull_port = int(pcfg.get("pull_port", 5563))
    connect = f"tcp://{bind_ip}:{pull_port}"
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out_dir = args.out_dir or os.path.join(CLIENT_DIR, "recordings", "aoa_cal", stamp)
    os.makedirs(out_dir, exist_ok=True)

    ctl = _zmq_req(str(host), pluto_ctl_port(pcfg), rcv_ms=20_000)
    try:
        ping_ctl(ctl)
    except Exception as e:
        print(f"pluto_ctld at {host} not answering ({e})", file=sys.stderr)
        return 2
    pull = zmq.Context.instance().socket(zmq.PULL)
    pull.RCVTIMEO = 1000
    pull.RCVHWM = 400
    pull.bind(connect)

    def blocks(deadline: float) -> Iterator[Any]:
        last = time.monotonic()
        while True:
            if time.monotonic() > deadline:
                raise TimeoutError("capture took too long (dropped blocks or a stalled stream)")
            try:
                parts = pull.recv_multipart()
            except zmq.Again:
                if time.monotonic() - last > 5.0:
                    raise RuntimeError("no IQ for 5 s — radio stream stalled") from None
                continue
            if len(parts) != 2:
                continue
            last = time.monotonic()
            yield split_rx2(parse_iqw_message(parts[0], parts[1]))

    def drain() -> None:
        time.sleep(0.3)
        while True:
            try:
                pull.recv_multipart(flags=zmq.NOBLOCK)
            except zmq.Again:
                return

    manifest: dict[str, Any] = {
        "kind": MANIFEST_KIND,
        "version": 1,
        "created_at": stamp,
        "node": {"lat": node[0], "lon": node[1], "alt_m": node[2], "source": node_from},
        "interferometer": ifm,
        "sample_rate_hz": fs,
        "gain_db": gain,
        "tune_offset_hz": tune_offset,
        "channel_lpf_hz": CHANNEL_LPF_HZ,
        "observations": [],
    }
    man_path = os.path.join(out_dir, "manifest.json")
    print(f"node {node[0]:.5f},{node[1]:.5f} {node[2]:.0f} m ({node_from}); writing {out_dir}")
    try:
        for p in range(1, max(1, args.repeat) + 1):
            for tx in txs:
                lo = tx.freq_hz - tune_offset
                resp: dict[str, Any] = {}
                for _attempt in range(5):
                    resp = stream_start(
                        ctl,
                        connect=connect,
                        freq_hz=int(round(lo)),
                        sample_rate_hz=fs,
                        gain_db=gain,
                        block_ms=100,
                        blocks=8,
                        channels=2,
                    )
                    err = str(resp.get("error", ""))
                    if not err or "pps" not in err.lower():
                        break
                    time.sleep(1.2)
                if resp.get("error"):
                    print(
                        f"stream_start failed: {resp['error']}\n"
                        "  (stop guardpolice_client.py / its service first; the radio serves one stream; "
                        "channels=2 needs a 2R2T radio)",
                        file=sys.stderr,
                    )
                    return 2
                actual_fs = float((resp.get("stream") or {}).get("sample_rate_hz") or fs)
                try:
                    res = measure_stream(
                        blocks(time.monotonic() + args.settle_s + 3.0 * args.window_s * args.windows + 20.0),
                        fs=actual_fs,
                        tx_freq_hz=tx.freq_hz,
                        lo_hz=lo,
                        window_s=args.window_s,
                        n_windows=args.windows,
                        settle_s=args.settle_s,
                    )
                finally:
                    stream_stop(ctl)
                    drain()
                summary = summarize_windows(
                    res["windows"],
                    min_coherence=args.min_coherence,
                    min_snr_db=args.min_snr_db,
                    need_carrier=tx.source == "faa_awos",
                )
                base = os.path.join(out_dir, f"p{p}_{_safe_name(tx.name)}_{int(round(tx.freq_hz / 1e3))}k")
                files = {}
                if len(res["y1"]):
                    peak = float(max(np.max(np.abs(res["y1"].real)), np.max(np.abs(res["y1"].imag))))
                    files["rx1"] = write_stereo_iq_wav(base + "_channel.wav", res["y1"], res["rate_hz"], subtype="PCM_16")
                    files["rx2"] = write_stereo_iq_wav(
                        base + "_channel_rx2.wav", res["y2"], res["rate_hz"], subtype="PCM_16", peak_ref=peak
                    )
                manifest["observations"].append(
                    {
                        "pass": p,
                        "transmitter": asdict(tx),
                        "lo_hz": lo,
                        "gaps": res["gaps"],
                        "windows": res["windows"],
                        "summary": summary,
                        "files": files,
                    }
                )
                with open(man_path, "w", encoding="utf-8") as f:
                    json.dump(manifest, f, indent=2)
                print(format_capture_line(p, tx, summary, min_coherence=args.min_coherence, min_snr_db=args.min_snr_db))
    finally:
        pull.close(0)
        ctl.close(0)
    print(f"manifest: {man_path}")
    note = common_background_note(manifest["observations"])
    if note:
        print(f"WARNING: {note}")
    if args.no_solve:
        return 0
    print("")
    return _solve_and_report(args, [manifest], cfg_path)


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    logging.basicConfig(level=getattr(logging, args.log_level), format="%(levelname)s %(message)s")
    try:
        return {"discover": cmd_discover, "plan": cmd_plan, "capture": cmd_capture, "solve": cmd_solve}[args.cmd](
            args
        )
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
