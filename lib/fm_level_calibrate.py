#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
Automated FM-broadcast received-level calibration for coarse aircraft range estimates.

Measures nearby licensed, non-directional FM broadcast stations that have a vertical
polarization component (circular, elliptical, or vertical — using the FCC's vertical ERP
``erp_v_kw`` directly). For each station, compares measured wideband channel power
(±100 kHz, in absolute AD936x ADC dBFS minus RX gain) against the predicted isotropic power
at the receive antenna to solve a single site constant::

    site_constant_db = (meas_dbfs - gain_db) - (eirp_v_dbm - fspl_db - terrain_db)

``terrain_db`` is the Longley-Rice median loss beyond free space over the USGS elevation
profile (OpenTopoData, no key). Aircraft are above the terrain, so without this term the
constant is too low and every aircraft looks too close. Buildings and trees are not modelled.

Writes the result into the top-level ``level_calibration`` block of ``config.json`` so
``guardpolice_upload.py`` can attach a coarse slant-range estimate to every upload.

Subcommands::

  discover  list usable non-directional FM stations around the node's position
  capture   tune the Pluto/LibreSDR through the stations, fit, and optionally --write-config
  solve     refit a saved capture manifest.json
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
import urllib.request
from dataclasses import asdict, dataclass
from typing import Any, Callable, Iterable

import numpy as np

from aoa_tx_lookup import (
    CO_CHANNEL_MIN_RATIO_DB,
    distance_bearing,
    lookup_fcc_fm,
)
from gp_config import CLIENT_DIR

if CLIENT_DIR not in sys.path:  # for ``receivers`` when run as a script
    sys.path.insert(0, CLIENT_DIR)

_log = logging.getLogger("guardpolice.fm_level_calibrate")

MANIFEST_KIND = "guardpolice_fm_level_cal"
#: AD936x 12-bit ADC full scale in ci16 counts.
FULL_SCALE_COUNTS = 2048.0
#: Half-bandwidth for wideband FM total-power integration (±100 kHz = 200 kHz channel).
FM_HALF_BW_HZ = 100_000.0
#: Empty-channel reference slices at odd 100 kHz offsets (between US FM channels).
REF_OFFSETS_HZ = (-700e3, -500e3, -300e3, 300e3, 500e3, 700e3)
REF_HALF_BW_HZ = 15_000.0
#: Minimum SNR above the quietest reference slice to trust a power measurement.
#: Noise is subtracted, so 10 dB costs well under 1 dB of level accuracy.
MIN_SNR_DB = 10.0
#: Dipole gain over isotropic (ERP -> EIRP).
DIPOLE_GAIN_DBI = 2.15
#: Default assumed aircraft comm transmitter ERP (W) — midpoint of GA (5–16 W) and airliner (25 W).
DEFAULT_AIRCRAFT_ERP_W = 10.0
#: Default aircraft-side + FM-to-airband transfer uncertainty (1σ, dB).
DEFAULT_AIRCRAFT_SIGMA_DB = 8.0
#: Buildings and trees near the antenna only lose signal, so the strongest stations relative to
#: free space are the least obstructed. Their median resists one anomalously strong station.
CLEAR_STATIONS = 3
#: Floor on the spread of the clear stations (dB); three values can agree by chance.
MIN_FM_SIGMA_DB = 3.0
#: Default capture gain. A clipped station is retried CLIP_RETRY_DB lower.
DEFAULT_CAL_GAIN_DB = 35.0
CLIP_RETRY_DB = 20.0

#: Antenna height above ground for the terrain model. Not taken from GPS: a single fix wanders by
#: 10 m or more in altitude, which moves the predicted loss by several dB.
DEFAULT_ANTENNA_HEIGHT_M = 6.0

ELEVATION_URL = "https://api.opentopodata.org/v1/ned10m"
#: The free API allows 100 points per request and one request per second.
ELEVATION_BATCH = 100
ELEVATION_INTERVAL_S = 1.2
PROFILE_POINTS = 200


@dataclass(frozen=True)
class FmStation:
    name: str
    freq_hz: float
    lat: float
    lon: float
    alt_m: float | None
    erp_v_kw: float
    erp_h_kw: float | None
    haat_m: float | None
    distance_km: float
    bearing_deg: float
    polarization: str


def _polarization(erp_h: float | None, erp_v: float | None) -> str:
    h, v = erp_h or 0.0, erp_v or 0.0
    if v <= 0:
        return "horizontal"
    if h <= 0:
        return "vertical"
    return "circular" if abs(10.0 * math.log10(v / h)) <= 1.0 else "elliptical"


def _rel_power(erp_kw: float, dist_km: float) -> float:
    return erp_kw / max(dist_km, 1.0) ** 2


def fspl_db(freq_hz: float, slant_km: float) -> float:
    """Free-space path loss in dB."""
    f_mhz = max(float(freq_hz) / 1e6, 1e-6)
    d_km = max(float(slant_km), 1e-6)
    return 32.4478 + 20.0 * math.log10(f_mhz) + 20.0 * math.log10(d_km)


def slant_range_km(
    node: tuple[float, float, float],
    lat: float,
    lon: float,
    alt_m: float | None,
) -> float:
    horiz_km, _ = distance_bearing(node[0], node[1], lat, lon)
    if alt_m is None:
        return horiz_km
    dalt_km = (float(alt_m) - float(node[2])) / 1000.0
    return math.hypot(horiz_km, dalt_km)


def predicted_iso_rx_dbm(
    node: tuple[float, float, float],
    station: FmStation,
) -> tuple[float, float, float]:
    """Return ``(slant_km, fspl_db, pred_iso_rx_dbm)`` for a vertical RX antenna."""
    d_km = slant_range_km(node, station.lat, station.lon, station.alt_m)
    loss_db = fspl_db(station.freq_hz, d_km)
    eirp_v_dbm = 60.0 + 10.0 * math.log10(station.erp_v_kw) + DIPOLE_GAIN_DBI
    return d_km, loss_db, eirp_v_dbm - loss_db


# ── terrain ──────────────────────────────────────────────────────────────────


def fetch_elevations(points: list[tuple[float, float]]) -> list[float]:
    """Ground elevation (m) for up to ``ELEVATION_BATCH`` lat/lon points."""
    body = json.dumps({"locations": "|".join(f"{la:.6f},{lo:.6f}" for la, lo in points)}).encode()
    req = urllib.request.Request(
        ELEVATION_URL,
        data=body,
        headers={"Content-Type": "application/json", "User-Agent": "guardpolice-fm-level-calibrate/1"},
    )
    with urllib.request.urlopen(req, timeout=40) as resp:
        results = json.load(resp)["results"]
    time.sleep(ELEVATION_INTERVAL_S)
    return [r["elevation"] for r in results]


def terrain_profile(
    tx: tuple[float, float],
    rx: tuple[float, float],
    cache_path: str | None = None,
    *,
    fetch: Any = fetch_elevations,
) -> list[float]:
    """Evenly spaced ground elevations from transmitter to receiver, cached on disk."""
    # Receiver rounded to ~10 m so GPS wander reuses the cached profile.
    key = f"{tx[0]:.4f},{tx[1]:.4f}|{rx[0]:.4f},{rx[1]:.4f}|{PROFILE_POINTS}"
    cache: dict[str, list[float]] = {}
    if cache_path:
        try:
            with open(cache_path, encoding="utf-8") as f:
                cache = json.load(f)
        except (OSError, ValueError):
            cache = {}
    if key in cache:
        return cache[key]
    # Straight lat/lon interpolation: within ~100 m of the great circle at these ranges.
    steps = [i / (PROFILE_POINTS - 1) for i in range(PROFILE_POINTS)]
    pts = [(tx[0] + (rx[0] - tx[0]) * t, tx[1] + (rx[1] - tx[1]) * t) for t in steps]
    z: list[float] = []
    try:
        for i in range(0, len(pts), ELEVATION_BATCH):
            z += fetch(pts[i : i + ELEVATION_BATCH])
    except (OSError, ValueError, KeyError) as e:
        raise ValueError(f"terrain lookup failed ({e}); retry later with: solve <manifest.json>") from e
    if len(z) != len(pts) or any(v is None for v in z):
        raise ValueError(f"no terrain data for part of the path {key} (USGS data covers the US only)")
    if cache_path:
        cache[key] = z
        os.makedirs(os.path.dirname(cache_path), exist_ok=True)
        with open(cache_path, "w", encoding="utf-8") as f:
            json.dump(cache, f)
    return z


def longley_rice_excess_db(
    profile_m: list[float], dist_km: float, freq_hz: float, tx_agl_m: float, rx_agl_m: float
) -> float:
    """Median Longley-Rice loss beyond free space (dB), vertical polarization, average ground."""
    try:
        from itmlogic.preparatory_subroutines.qlrpfl import qlrpfl
        from itmlogic.statistics.avar import avar
    except ImportError as e:
        raise ValueError("the itmlogic package is missing: pip install -r requirements.txt") from e

    n = len(profile_m) - 1
    f_mhz = float(freq_hz) / 1e6
    eps, sgm = 15.0, 0.005  # average ground
    p: dict[str, Any] = {
        "fmhz": f_mhz, "d": dist_km, "hg": [tx_agl_m, rx_agl_m], "ipol": 1, "eps": eps, "sgm": sgm,
        "klim": 5, "ens0": 314, "lvar": 5, "gma": 157e-9, "kwx": 0, "klimx": 0, "mdvarx": 11,
    }
    p["pfl"] = [n, dist_km * 1000.0 / n, *profile_m]
    p["wn"] = f_mhz / 47.7
    p["ens"] = p["ens0"] * math.exp(-float(np.mean(profile_m)) / 9460.0)
    p["gme"] = p["gma"] * (1 - 0.04665 * math.exp(p["ens"] / 179.3))
    zq = complex(eps, 376.62 * sgm / p["wn"])
    p["zgnd"] = np.sqrt(zq - 1) / zq
    p = qlrpfl(p)
    excess, _ = avar(0.0, 0.0, 0.0, p)
    return float(excess)


def terrain_excess_db(
    node: tuple[float, float, float],
    station: FmStation,
    cache_path: str | None = None,
    *,
    antenna_height_m: float = DEFAULT_ANTENNA_HEIGHT_M,
) -> float:
    """Predicted loss beyond free space from ``station`` to the node's antenna."""
    z = terrain_profile((station.lat, station.lon), (node[0], node[1]), cache_path)
    tx_agl = station.alt_m - z[0] if station.alt_m is not None else (station.haat_m or 0.0)
    dist_km, _ = distance_bearing(node[0], node[1], station.lat, station.lon)
    return longley_rice_excess_db(z, dist_km, station.freq_hz, max(tx_agl, 10.0), max(antenna_height_m, 1.0))


def select_fm_stations(
    rows: list[dict[str, Any]],
    node: tuple[float, float, float],
    *,
    min_km: float = 10.0,
    max_km: float = 80.0,
    max_stations: int = 12,
    sectors: int = 8,
    allow_directional: bool = False,
) -> tuple[list[FmStation], list[str]]:
    """Filter FCC FM Query rows to usable non-directional stations with vertical ERP."""
    live = []
    for r in rows:
        if r.get("status") != "LIC":
            continue
        r = dict(r)
        r["distance_km"], r["bearing_deg"] = distance_bearing(node[0], node[1], r["lat"], r["lon"])
        r["erp_max_kw"] = max(r.get("erp_h_kw") or 0.0, r.get("erp_v_kw") or 0.0)
        live.append(r)

    main: dict[tuple[str, str], dict[str, Any]] = {}
    for r in live:
        if r.get("service") == "FM":
            key = (str(r["facility_id"]), f"{r['freq_hz']:.0f}")
            if key not in main or r["erp_max_kw"] > main[key]["erp_max_kw"]:
                main[key] = r

    usable: list[FmStation] = []
    skipped: list[str] = []
    for r in main.values():
        tag = f"{r['call']} {r['freq_hz'] / 1e6:.1f}"
        if not (min_km <= r["distance_km"] <= max_km):
            skipped.append(f"{tag}: {r['distance_km']:.1f} km outside {min_km:.0f}–{max_km:.0f} km")
            continue
        if r.get("da") == "DA" and not allow_directional:
            skipped.append(f"{tag}: directional antenna (DA)")
            continue
        erp_v = r.get("erp_v_kw")
        if erp_v is None or erp_v <= 0.0:
            skipped.append(f"{tag}: no vertical ERP (horizontal only)")
            continue
        me = _rel_power(erp_v, r["distance_km"])
        rivals = [
            o
            for o in live
            if o["facility_id"] != r["facility_id"]
            and abs(o["freq_hz"] - r["freq_hz"]) < 1e3
            and o["erp_max_kw"] > 0
            and 10.0 * math.log10(me / _rel_power(o["erp_max_kw"], o["distance_km"])) < CO_CHANNEL_MIN_RATIO_DB
        ]
        if rivals:
            skipped.append(f"{tag}: co-channel with {', '.join(sorted({o['call'] for o in rivals}))}")
            continue
        usable.append(
            FmStation(
                name=r["call"],
                freq_hz=float(r["freq_hz"]),
                lat=float(r["lat"]),
                lon=float(r["lon"]),
                alt_m=r.get("rcamsl_m"),
                erp_v_kw=float(erp_v),
                erp_h_kw=r.get("erp_h_kw"),
                haat_m=r.get("haat_m"),
                distance_km=float(r["distance_km"]),
                bearing_deg=float(r["bearing_deg"]),
                polarization=_polarization(r.get("erp_h_kw"), erp_v),
            )
        )

    # Spread across bearing sectors, strongest vertical signal first in each sector.
    width = 360.0 / sectors
    bins: dict[int, list[FmStation]] = {}
    for st in sorted(usable, key=lambda s: -_rel_power(s.erp_v_kw, s.distance_km)):
        bins.setdefault(int(st.bearing_deg // width) % sectors, []).append(st)

    picked: list[FmStation] = []
    sites: dict[tuple[float, float], int] = {}
    while len(picked) < max_stations and any(bins.values()):
        for k in sorted(bins):
            while bins[k]:
                st = bins[k].pop(0)
                site = (round(st.lat, 2), round(st.lon, 2))
                if sites.get(site, 0) >= 2:
                    continue
                sites[site] = sites.get(site, 0) + 1
                picked.append(st)
                break
            if len(picked) >= max_stations:
                break
    return picked, skipped


# ── wideband power measurement ───────────────────────────────────────────────


def _ci16_to_adc_fs(raw: bytes) -> np.ndarray:
    """Convert interleaved int16 IQ to complex64 normalized to AD936x 12-bit full scale (2048)."""
    a = np.frombuffer(raw, dtype="<i2").astype(np.float32) * np.float32(1.0 / FULL_SCALE_COUNTS)
    return a.view(np.complex64)


def measure_fm_power(
    x: np.ndarray,
    *,
    fs: float,
    mix_hz: float,
    half_bw_hz: float = FM_HALF_BW_HZ,
    ref_offsets_hz: Iterable[float] = REF_OFFSETS_HZ,
    ref_half_bw_hz: float = REF_HALF_BW_HZ,
) -> dict[str, Any]:
    """
    Measure wideband FM channel power in absolute AD936x ADC dBFS.

    Uses averaged Hann-windowed FFTs (Parseval-normalized so a full-scale complex tone
    measures 0.0 dBFS), subtracts the quietest empty-channel reference floor, and reports
    ADC headroom / clipping.
    """
    x = np.asarray(x, dtype=np.complex64)
    if x.size == 0:
        return {"status": "empty"}
    peak_fs = float(max(np.max(np.abs(x.real)), np.max(np.abs(x.imag))))
    clipped_samples = int(
        np.count_nonzero(np.maximum(np.abs(x.real), np.abs(x.imag)) >= (FULL_SCALE_COUNTS - 1.0) / FULL_SCALE_COUNTS)
    )
    peak_dbfs = 20.0 * math.log10(max(peak_fs, 1e-12))

    # ~500 Hz bins: plenty of resolution for ±100 kHz FM and ±15 kHz reference slices.
    nfft = 1 << max(10, int(math.ceil(math.log2(fs / 500.0))))
    nseg = x.size // nfft
    if nseg < 1:
        return {"status": "short", "peak_dbfs": peak_dbfs, "clipped": clipped_samples}

    win = np.hanning(nfft).astype(np.float32)
    norm = float(nseg) * float(nfft) * float(np.sum(win.astype(np.float64) ** 2))
    psd = np.zeros(nfft, dtype=np.float64)
    for i in range(0, nseg, 16):
        j = min(nseg, i + 16)
        segs = x[i * nfft : j * nfft].reshape(-1, nfft) * win
        spec = np.fft.fft(segs, axis=1)
        psd += np.sum(np.abs(spec) ** 2, axis=0)
    psd /= norm  # sum over all bins == mean(|x|^2) in (ADC full scale)^2

    freqs = np.fft.fftfreq(nfft, 1.0 / float(fs))
    sig_mask = np.abs(freqs - float(mix_hz)) <= float(half_bw_hz)
    n_sig = int(np.count_nonzero(sig_mask))
    if n_sig < 1:
        return {"status": "out_of_band", "peak_dbfs": peak_dbfs, "clipped": clipped_samples}
    sig_total = float(np.sum(psd[sig_mask]))

    ref_per_bin: list[float] = []
    for off in ref_offsets_hz:
        c = float(mix_hz) + float(off)
        if abs(c) + ref_half_bw_hz > 0.45 * float(fs):
            continue
        if abs(c) < ref_half_bw_hz + 20e3:  # stay clear of DC
            continue
        m = np.abs(freqs - c) <= float(ref_half_bw_hz)
        nb = int(np.count_nonzero(m))
        if nb >= 4:
            ref_per_bin.append(float(np.sum(psd[m])) / nb)

    noise_in_sig = min(ref_per_bin) * n_sig if ref_per_bin else 0.0
    sig_excess = max(sig_total - noise_in_sig, 1e-30)
    snr_db = 10.0 * math.log10(max(sig_excess / max(noise_in_sig, 1e-30), 1e-6)) if noise_in_sig > 0 else 99.0
    channel_dbfs = 10.0 * math.log10(max(sig_excess, 1e-30))
    noise_dbfs = 10.0 * math.log10(max(noise_in_sig, 1e-30)) if noise_in_sig > 0 else -150.0

    return {
        "status": "ok",
        "channel_dbfs": channel_dbfs,
        "noise_dbfs": noise_dbfs,
        "snr_db": snr_db,
        "peak_dbfs": peak_dbfs,
        "clipped": clipped_samples,
        "n_segments": nseg,
    }


# ── fitting ──────────────────────────────────────────────────────────────────


def fit_fm_calibration(
    observations: list[dict[str, Any]],
    node: tuple[float, float, float],
    *,
    min_snr_db: float = MIN_SNR_DB,
    aircraft_erp_w: float = DEFAULT_AIRCRAFT_ERP_W,
    aircraft_sigma_db: float = DEFAULT_AIRCRAFT_SIGMA_DB,
    clear_stations: int = CLEAR_STATIONS,
    terrain_db: Callable[[FmStation], float] | None = None,
) -> dict[str, Any]:
    """
    Fit the site constant from the FM stations received best relative to free space.

    ``terrain_db`` returns the predicted loss beyond free space for a station; it is asked only
    for usable stations. ``None`` fits free space alone.
    """
    rows: list[dict[str, Any]] = []
    skipped: list[dict[str, Any]] = []
    for obs in observations:
        st_d = obs["station"]
        m = obs["measurement"]
        gain_db = float(obs["gain_db"])
        st = FmStation(
            name=st_d["name"],
            freq_hz=float(st_d["freq_hz"]),
            lat=float(st_d["lat"]),
            lon=float(st_d["lon"]),
            alt_m=st_d.get("alt_m"),
            erp_v_kw=float(st_d["erp_v_kw"]),
            erp_h_kw=st_d.get("erp_h_kw"),
            haat_m=st_d.get("haat_m"),
            distance_km=float(st_d["distance_km"]),
            bearing_deg=float(st_d["bearing_deg"]),
            polarization=str(st_d.get("polarization") or ""),
        )
        if m.get("status") != "ok":
            skipped.append({"name": st.name, "reason": m.get("status", "failed")})
            continue
        if int(m.get("clipped") or 0) > 0:
            skipped.append({"name": st.name, "reason": f"clipped ({m['clipped']} samples)"})
            continue
        if float(m.get("snr_db") or 0.0) < min_snr_db:
            skipped.append({"name": st.name, "reason": f"low snr ({m.get('snr_db', 0.0):.1f} dB)"})
            continue
        d_km, loss_db, pred_dbm = predicted_iso_rx_dbm(node, st)
        level_corr_dbfs = float(m["channel_dbfs"]) - gain_db
        free_space_const = level_corr_dbfs - pred_dbm
        excess_db = float(terrain_db(st)) if terrain_db is not None else 0.0
        rows.append(
            {
                "name": st.name,
                "freq_mhz": st.freq_hz / 1e6,
                "distance_km": d_km,
                "bearing_deg": st.bearing_deg,
                "erp_v_kw": st.erp_v_kw,
                "polarization": st.polarization,
                "gain_db": gain_db,
                "channel_dbfs": float(m["channel_dbfs"]),
                "snr_db": float(m["snr_db"]),
                "peak_dbfs": float(m["peak_dbfs"]),
                "fspl_db": loss_db,
                "pred_iso_rx_dbm": pred_dbm - excess_db,
                "terrain_db": excess_db,
                "free_space_constant_db": free_space_const,
                "site_constant_db": free_space_const + excess_db,
            }
        )

    if not rows:
        return {
            "ok": False,
            "error": "no usable unclipped FM observations above SNR threshold",
            "skipped": skipped,
        }

    rows.sort(key=lambda r: -r["free_space_constant_db"])
    n_clear = max(1, int(clear_stations))
    kept, dropped = rows[:n_clear], rows[n_clear:]
    kept_vals = np.array([r["site_constant_db"] for r in kept], dtype=float)
    site_const_db = float(np.median(kept_vals))
    spread_db = float(np.std(kept_vals, ddof=1)) if kept_vals.size >= 2 else 10.0
    fm_sigma_db = max(MIN_FM_SIGMA_DB, spread_db)
    total_sigma_db = float(math.hypot(fm_sigma_db, float(aircraft_sigma_db)))
    for r in rows:
        r["residual_db"] = r["site_constant_db"] - site_const_db

    warnings: list[str] = []
    if len(kept) < n_clear:
        warnings.append(f"only {len(kept)} usable station(s), wanted {n_clear}: poorly constrained")
    if fm_sigma_db > 6.0:
        warnings.append(
            f"the {len(kept)} strongest stations disagree (sigma={fm_sigma_db:.1f} dB): "
            "some may be blocked by something the terrain model cannot see"
        )

    return {
        "ok": True,
        "site_constant_db": site_const_db,
        "fm_sigma_db": fm_sigma_db,
        "aircraft_sigma_db": float(aircraft_sigma_db),
        "total_sigma_db": total_sigma_db,
        "assumed_aircraft_erp_w": float(aircraft_erp_w),
        "n_stations": len(kept),
        "n_dropped": len(dropped),
        "n_skipped": len(skipped),
        "terrain_model": "longley_rice" if terrain_db is not None else "none",
        "kept": kept,
        "dropped": dropped,
        "skipped": skipped,
        "warnings": warnings,
    }


def config_block(result: dict[str, Any], *, now: dt.datetime | None = None) -> dict[str, Any]:
    now = now or dt.datetime.now(dt.timezone.utc)
    return {
        "source": "fm_broadcast",
        "site_constant_db": round(float(result["site_constant_db"]), 2),
        "fm_sigma_db": round(float(result["fm_sigma_db"]), 2),
        "aircraft_sigma_db": round(float(result["aircraft_sigma_db"]), 2),
        "total_sigma_db": round(float(result["total_sigma_db"]), 2),
        "assumed_aircraft_erp_w": round(float(result["assumed_aircraft_erp_w"]), 2),
        "n_stations": int(result["n_stations"]),
        "terrain_model": str(result["terrain_model"]),
        "calibrated_at": now.replace(microsecond=0).isoformat().replace("+00:00", "Z"),
    }


NM_PER_M = 1852.0
#: Farthest range uploaded. A weaker signal is more likely blocked or low power than farther away,
#: so its level says nothing about range and no guess is sent.
MAX_RANGE_NM = 200.0


def range_guess_from_fm_cal(
    cal: dict[str, Any] | None,
    *,
    rms_dbfs: float,
    gain_db: float,
    freq_mhz: float,
    clipped: bool = False,
) -> dict[str, Any] | None:
    """
    Invert a ``config.json`` ``level_calibration`` (FM broadcast) block into a coarse slant-range guess.

    ``None`` beyond ``MAX_RANGE_NM``; the high limit stops there.
    """
    if clipped or not isinstance(cal, dict):
        return None
    if cal.get("source") != "fm_broadcast":
        return None
    try:
        site_const_db = float(cal["site_constant_db"])
        erp_w = float(cal.get("assumed_aircraft_erp_w", DEFAULT_AIRCRAFT_ERP_W))
        sigma_db = float(cal.get("total_sigma_db", DEFAULT_AIRCRAFT_SIGMA_DB))
        f_mhz = float(freq_mhz)
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(site_const_db) and erp_w > 0.0 and f_mhz > 0.0):
        return None

    eirp_dbm = 30.0 + 10.0 * math.log10(erp_w) + DIPOLE_GAIN_DBI
    level_db = float(rms_dbfs) - float(gain_db)
    # level_db = site_const_db + eirp_dbm - (32.4478 + 20*log10(f_mhz) + 20*log10(d_km))
    log10_d_km = (site_const_db + eirp_dbm - 32.4478 - 20.0 * math.log10(f_mhz) - level_db) / 20.0
    if not math.isfinite(log10_d_km):
        return None
    slant_m = (10.0 ** log10_d_km) * 1000.0
    if not math.isfinite(slant_m) or not 0.0 < slant_m <= MAX_RANGE_NM * NM_PER_M:
        return None
    factor = 10.0 ** (max(sigma_db, 0.0) / 20.0)
    lo_m = slant_m / factor
    hi_m = min(slant_m * factor, MAX_RANGE_NM * NM_PER_M)
    return {
        "range_guess_source": "fm_broadcast",
        "range_guess_m": float(slant_m),
        "range_guess_nm": float(slant_m) / NM_PER_M,
        "range_guess_lo_nm": float(lo_m) / NM_PER_M,
        "range_guess_hi_nm": float(hi_m) / NM_PER_M,
        "range_guess_level_db": float(level_db),
        "channel_rms_dbfs": float(rms_dbfs),
        "rx_gain_db": float(gain_db),
    }


def write_config(path: str, block: dict[str, Any]) -> str:
    """Write ``level_calibration`` into ``config.json`` (keeping a timestamped backup)."""
    with open(path, encoding="utf-8") as f:
        cfg = json.load(f)
    stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    backup = f"{path}.bak-{stamp}"
    shutil.copy2(path, backup)
    cfg["level_calibration"] = block
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    shutil.copymode(path, tmp)  # the config holds the upload token
    os.replace(tmp, path)
    return backup


def format_solution(result: dict[str, Any], block: dict[str, Any] | None = None) -> str:
    if not result.get("ok"):
        return f"FIT FAILED: {result.get('error')}"
    out = [
        f"  {'station':<12}{'MHz':>7}{'km':>6}{'brg°':>6}{'ERPv':>7}{'pol':<5}"
        f"{'meas':>8}{'gain':>6}{'terr':>6}{'pred':>8}{'C':>8}{'resid':>7}{'SNR':>6}",
        f"  {'':<12}{'':>7}{'':>6}{'':>6}{'(kW)':>7}{'':<5}"
        f"{'(dBFS)':>8}{'(dB)':>6}{'(dB)':>6}{'(dBm)':>8}{'(dB)':>8}{'(dB)':>7}{'(dB)':>6}",
    ]
    for r in result["kept"]:
        out.append(
            f"  {r['name'][:11]:<12}{r['freq_mhz']:>7.1f}{r['distance_km']:>6.1f}{r['bearing_deg']:>6.0f}"
            f"{r['erp_v_kw']:>7.1f}{r['polarization'][:4]:<5}"
            f"{r['channel_dbfs']:>8.1f}{r['gain_db']:>6.0f}{r['terrain_db']:>6.1f}{r['pred_iso_rx_dbm']:>8.1f}"
            f"{r['site_constant_db']:>8.1f}{r['residual_db']:>+7.1f}{r['snr_db']:>6.1f}"
        )
    for r in result["dropped"]:
        out.append(
            f"  {r['name'][:11]:<12}{r['freq_mhz']:>7.1f}{r['distance_km']:>6.1f}{r['bearing_deg']:>6.0f}"
            f"{r['erp_v_kw']:>7.1f}{r['polarization'][:4]:<5}"
            f"{r['channel_dbfs']:>8.1f}{r['gain_db']:>6.0f}{r['terrain_db']:>6.1f}{r['pred_iso_rx_dbm']:>8.1f}"
            f"{r['site_constant_db']:>8.1f}{r['residual_db']:>+7.1f}{r['snr_db']:>6.1f}  not used (weaker path)"
        )
    for s in result["skipped"]:
        out.append(f"  {s['name'][:11]:<12}  skipped: {s['reason']}")
    out.append("")
    out.append(
        f"  site_constant_db = {result['site_constant_db']:+.2f} dB  "
        f"(FM sigma = {result['fm_sigma_db']:.2f} dB over n={result['n_stations']})"
    )
    out.append(
        f"  total_sigma_db   = {result['total_sigma_db']:.2f} dB  "
        f"(FM {result['fm_sigma_db']:.1f} dB ⊕ aircraft {result['aircraft_sigma_db']:.1f} dB; "
        f"1σ range factor {10.0 ** (result['total_sigma_db'] / 20.0):.2f}×)"
    )
    for w in result.get("warnings") or []:
        out.append(f"  WARNING: {w}")
    if block is not None:
        out += ["", '"level_calibration" config block:', json.dumps(block, indent=2)]
    return "\n".join(out)


# ── radio capture ────────────────────────────────────────────────────────────


def _capture_station(
    ctl: Any,
    pull: Any,
    *,
    connect: str,
    station: FmStation,
    fs: int,
    gain_db: float,
    tune_offset_hz: float,
    duration_s: float,
    settle_s: float,
    rx_port: int,
) -> dict[str, Any]:
    from iqwire import parse_iqw_message
    from receivers.pluto import stream_start, stream_stop
    import zmq

    lo = station.freq_hz - tune_offset_hz
    resp: dict[str, Any] = {}
    for _ in range(5):
        resp = stream_start(
            ctl,
            connect=connect,
            freq_hz=int(round(lo)),
            sample_rate_hz=fs,
            gain_db=gain_db,
            block_ms=100,
            blocks=8,
            channels=1,
            rx_port=rx_port,
        )
        err = str(resp.get("error", ""))
        if not err or "pps" not in err.lower():
            break
        time.sleep(1.2)
    if resp.get("error"):
        raise RuntimeError(f"stream_start failed: {resp['error']}")
    actual_fs = float((resp.get("stream") or {}).get("sample_rate_hz") or fs)
    settle_left = int(round(settle_s * actual_fs))
    want_samples = int(round(duration_s * actual_fs))
    chunks: list[np.ndarray] = []
    have = 0
    deadline = time.monotonic() + settle_s + duration_s + 15.0
    actual_lo = lo
    try:
        while have < want_samples:
            if time.monotonic() > deadline:
                raise TimeoutError("timed out waiting for IQ blocks")
            try:
                parts = pull.recv_multipart()
            except zmq.Again:
                continue
            if len(parts) != 2:
                continue
            blk = parse_iqw_message(parts[0], parts[1])
            center = float(blk.center_freq_hz or 0.0)
            if center and abs(center - lo) > 1_000.0:
                continue
            if center:
                actual_lo = center
            if settle_left > 0:
                settle_left -= int(blk.nsamples)
                continue
            arr = _ci16_to_adc_fs(blk.iq)
            chunks.append(arr)
            have += arr.size
    finally:
        stream_stop(ctl)
        time.sleep(0.25)
        while True:
            try:
                pull.recv_multipart(flags=zmq.NOBLOCK)
            except zmq.Again:
                break

    iq = np.concatenate(chunks)[:want_samples] if chunks else np.zeros(0, dtype=np.complex64)
    return measure_fm_power(iq, fs=actual_fs, mix_hz=station.freq_hz - actual_lo)


# ── CLI ──────────────────────────────────────────────────────────────────────


def _lookup_cache_dir() -> str:
    return os.path.join(CLIENT_DIR, "recordings", "aoa_cal", "tx_cache")


def _terrain_model(
    args: argparse.Namespace, node: tuple[float, float, float]
) -> Callable[[FmStation], float] | None:
    if args.no_terrain:
        return None
    cache = os.path.join(CLIENT_DIR, "recordings", "fm_level_cal", "terrain_cache.json")
    return lambda st: terrain_excess_db(node, st, cache, antenna_height_m=args.antenna_height_m)


def _load_cfg(args: argparse.Namespace) -> tuple[dict[str, Any], str]:
    from gp_config import apply_config_arg

    path = apply_config_arg(args)
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f), path
    except OSError:
        return {}, path


def _parse_node(spec: str) -> tuple[float, float, float]:
    parts = [float(p) for p in str(spec).split(",")]
    if len(parts) != 3:
        raise ValueError(f"--node {spec!r}: expected LAT,LON,ALT_M")
    return parts[0], parts[1], parts[2]


def _gps_node(cfg: dict[str, Any], *, timeout_s: float = 8.0) -> tuple[float, float, float] | None:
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


def _config_node(cfg: dict[str, Any]) -> tuple[float, float, float] | None:
    dp = (cfg.get("upload") or {}).get("dev_position")
    try:
        return float(dp["lat"]), float(dp["lon"]), float(dp["alt_m"])
    except (KeyError, TypeError, ValueError):
        return None


def _resolve_node(args: argparse.Namespace, cfg: dict[str, Any]) -> tuple[tuple[float, float, float], str]:
    if args.node:
        return _parse_node(args.node), "cli"
    pos = _gps_node(cfg)
    if pos is not None:
        return pos, "gps"
    pos = _config_node(cfg)
    if pos is not None:
        return pos, "config"
    raise ValueError("no node position: no GPS fix (is the client still running?) and no upload.dev_position; pass --node")


def cmd_discover(args: argparse.Namespace) -> int:
    cfg, _ = _load_cfg(args)
    node, src = _resolve_node(args, cfg)
    print(f"node {node[0]:.5f},{node[1]:.5f} {node[2]:.0f} m ({src})")
    rows, fcc_src = lookup_fcc_fm(node, _lookup_cache_dir(), radius_km=args.radius_km)
    stations, skipped = select_fm_stations(
        rows,
        node,
        min_km=args.min_km,
        max_km=args.radius_km,
        max_stations=args.max_stations,
        allow_directional=args.allow_directional,
    )
    print(f"FCC FM ({fcc_src}): selected {len(stations)} non-directional vertical-component stations")
    print(f"  {'station':<12}{'MHz':>7}{'km':>7}{'brg°':>6}{'ERPv kW':>9}{'pol':<11}{'pred dBm':>10}")
    for st in stations:
        d_km, _, pred_dbm = predicted_iso_rx_dbm(node, st)
        print(
            f"  {st.name[:11]:<12}{st.freq_hz / 1e6:>7.1f}{d_km:>7.1f}{st.bearing_deg:>6.0f}"
            f"{st.erp_v_kw:>9.1f}{st.polarization:<11}{pred_dbm:>10.1f}"
        )
    if args.verbose and skipped:
        print("\nskipped:")
        for s in skipped:
            print(f"  {s}")
    return 0


def cmd_capture(args: argparse.Namespace) -> int:
    import zmq

    from gp_config import pluto_ctl_port, pluto_rx_port
    from pluto_ctl import _pluto_cfg, _zmq_req, ping_ctl
    from receivers.pluto import local_bind_ip_for

    cfg, cfg_path = _load_cfg(args)
    node, node_src = _resolve_node(args, cfg)
    rows, fcc_src = lookup_fcc_fm(node, _lookup_cache_dir(), radius_km=args.radius_km)
    stations, _ = select_fm_stations(
        rows,
        node,
        min_km=args.min_km,
        max_km=args.radius_km,
        max_stations=args.max_stations,
        allow_directional=args.allow_directional,
    )
    if not stations:
        print("no usable FM stations found near this node", file=sys.stderr)
        return 2

    pcfg = _pluto_cfg(cfg)
    fs = int(args.sample_rate or pcfg.get("sample_rate_hz") or 2_048_000)
    rx_port = int(args.rx_port if args.rx_port is not None else pluto_rx_port(pcfg))
    gain = float(args.gain)
    tune_offset = float(cfg.get("tune_offset_hz", 400_000))
    host = pcfg.get("host") or "192.168.2.1"
    bind_ip = pcfg.get("bind") or local_bind_ip_for(str(host))
    pull_port = int(pcfg.get("pull_port", 5563))
    connect = f"tcp://{bind_ip}:{pull_port}"

    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out_dir = args.out_dir or os.path.join(CLIENT_DIR, "recordings", "fm_level_cal", stamp)
    os.makedirs(out_dir, exist_ok=True)
    man_path = os.path.join(out_dir, "manifest.json")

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

    manifest: dict[str, Any] = {
        "kind": MANIFEST_KIND,
        "version": 1,
        "created_at": stamp,
        "fcc_source": fcc_src,
        "node": {"lat": node[0], "lon": node[1], "alt_m": node[2], "source": node_src},
        "sample_rate_hz": fs,
        "rx_port": rx_port,
        "tune_offset_hz": tune_offset,
        "observations": [],
    }
    print(f"node {node[0]:.5f},{node[1]:.5f} {node[2]:.0f} m ({node_src}); capturing {len(stations)} FM stations at gain={gain:g} dB")
    try:
        for st in stations:
            cur_gain = gain
            meas = _capture_station(
                ctl,
                pull,
                connect=connect,
                station=st,
                fs=fs,
                gain_db=cur_gain,
                tune_offset_hz=tune_offset,
                duration_s=args.duration_s,
                settle_s=args.settle_s,
                rx_port=rx_port,
            )
            if int(meas.get("clipped") or 0) > 0 and cur_gain > 0.0:
                cur_gain = max(0.0, cur_gain - CLIP_RETRY_DB)
                meas = _capture_station(
                    ctl,
                    pull,
                    connect=connect,
                    station=st,
                    fs=fs,
                    gain_db=cur_gain,
                    tune_offset_hz=tune_offset,
                    duration_s=args.duration_s,
                    settle_s=args.settle_s,
                    rx_port=rx_port,
                )
            obs = {"station": asdict(st), "gain_db": cur_gain, "measurement": meas}
            manifest["observations"].append(obs)
            with open(man_path, "w", encoding="utf-8") as f:
                json.dump(manifest, f, indent=2)
            print(
                f"  {st.name:<12} {st.freq_hz/1e6:5.1f} MHz  {st.distance_km:5.1f} km  "
                f"gain={cur_gain:4.0f} dB  ch={meas.get('channel_dbfs', float('nan')):6.1f} dBFS  "
                f"snr={meas.get('snr_db', 0.0):4.1f} dB  peak={meas.get('peak_dbfs', float('nan')):5.1f} dBFS"
                + (f"  CLIPPED({meas['clipped']})" if meas.get("clipped") else "")
            )
    finally:
        pull.close(0)
        ctl.close(0)

    print(f"\nmanifest: {man_path}\n")
    result = fit_fm_calibration(
        manifest["observations"],
        node,
        min_snr_db=args.min_snr_db,
        aircraft_erp_w=args.aircraft_erp_w,
        aircraft_sigma_db=args.aircraft_sigma_db,
        terrain_db=_terrain_model(args, node),
    )
    block = config_block(result) if result.get("ok") else None
    if args.json:
        print(json.dumps({**result, "config": block}, indent=2))
    else:
        print(format_solution(result, block))
    if args.write_config:
        if not result.get("ok") or block is None:
            print("not writing config: fit failed", file=sys.stderr)
            return 1
        backup = write_config(cfg_path, block)
        print(f"\nwrote {cfg_path} (backup: {backup})")
    return 0


def cmd_solve(args: argparse.Namespace) -> int:
    _, cfg_path = _load_cfg(args)
    with open(args.manifest, encoding="utf-8") as f:
        man = json.load(f)
    if man.get("kind") != MANIFEST_KIND:
        raise ValueError(f"{args.manifest} is not an fm_level_calibrate manifest")
    node = (float(man["node"]["lat"]), float(man["node"]["lon"]), float(man["node"]["alt_m"]))
    result = fit_fm_calibration(
        man["observations"],
        node,
        min_snr_db=args.min_snr_db,
        aircraft_erp_w=args.aircraft_erp_w,
        aircraft_sigma_db=args.aircraft_sigma_db,
        terrain_db=_terrain_model(args, node),
    )
    block = config_block(result) if result.get("ok") else None
    if args.json:
        print(json.dumps({**result, "config": block}, indent=2))
    else:
        print(format_solution(result, block))
    if args.write_config:
        if not result.get("ok") or block is None:
            print("not writing config: fit failed", file=sys.stderr)
            return 1
        backup = write_config(cfg_path, block)
        print(f"\nwrote {cfg_path} (backup: {backup})")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="FM-broadcast received-level calibration for coarse range estimation")
    ap.add_argument("--log-level", default="INFO", choices=("DEBUG", "INFO", "WARNING", "ERROR"))
    sub = ap.add_subparsers(dest="cmd", required=True)

    def add_common(p: argparse.ArgumentParser) -> None:
        p.add_argument("-c", "--config", help="config.json path")
        p.add_argument("--node", help="override node LAT,LON,ALT_M")

    def add_discover(p: argparse.ArgumentParser) -> None:
        p.add_argument("--radius-km", type=float, default=80.0, help="FM search radius (default 80 km)")
        p.add_argument("--min-km", type=float, default=10.0, help="minimum station distance (default 10 km)")
        p.add_argument("--max-stations", type=int, default=12, help="stations to select (default 12)")
        p.add_argument("--allow-directional", action="store_true", help="include DA stations")

    def add_fit(p: argparse.ArgumentParser) -> None:
        p.add_argument("--min-snr-db", type=float, default=MIN_SNR_DB)
        p.add_argument("--aircraft-erp-w", type=float, default=DEFAULT_AIRCRAFT_ERP_W)
        p.add_argument("--aircraft-sigma-db", type=float, default=DEFAULT_AIRCRAFT_SIGMA_DB)
        p.add_argument("--antenna-height-m", type=float, default=DEFAULT_ANTENNA_HEIGHT_M,
                       help="antenna height above ground (default 6 m)")
        p.add_argument("--no-terrain", action="store_true", help="free-space fit only (aircraft usually look too close)")
        p.add_argument("--write-config", action="store_true", help="write level_calibration into config.json")
        p.add_argument("--json", action="store_true", help="print result as JSON")

    p = sub.add_parser("discover", help="find usable FM stations near the node")
    add_common(p)
    add_discover(p)
    p.add_argument("--verbose", action="store_true")

    p = sub.add_parser("capture", help="capture FM stations, fit site constant, optionally write config.json")
    add_common(p)
    add_discover(p)
    add_fit(p)
    p.add_argument("--gain", type=float, default=DEFAULT_CAL_GAIN_DB, help="RX gain dB (default 35)")
    p.add_argument("--duration-s", type=float, default=2.0, help="seconds per station (default 2.0)")
    p.add_argument("--settle-s", type=float, default=0.4, help="discard after each tune (default 0.4)")
    p.add_argument("--sample-rate", type=int, default=None)
    p.add_argument("--rx-port", type=int, choices=(1, 2), default=None)
    p.add_argument("--out-dir", default=None)

    p = sub.add_parser("solve", help="refit from a saved manifest.json")
    add_common(p)
    add_fit(p)
    p.add_argument("manifest", help="manifest.json from capture")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    logging.basicConfig(level=getattr(logging, args.log_level), format="%(levelname)s %(message)s")
    try:
        return {"discover": cmd_discover, "capture": cmd_capture, "solve": cmd_solve}[args.cmd](args)
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
