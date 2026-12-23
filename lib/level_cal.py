#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Per-site received-level calibration: session store, measurements, and fit.

Each node calibrates alone. A session parks on one frequency at a time,
records transmissions with an ADS-B snapshot, then fits gain-corrected
channel level against slant range from labeled aircraft.
"""

from __future__ import annotations

import json
import math
import os
import tempfile
import time
from datetime import datetime, timezone
from typing import Any

import numpy as np
import soundfile as sf

from channel_level import measure_channel_wav
from guardpolice_upload import dump1090_json_to_adsb_snapshot
from opensky_adsb import fetch_opensky_adsb_snapshot

KIND = "guardpolice_level_cal"
DEFAULT_MIN_TRANSMISSIONS = 12
DEFAULT_MIN_LEVEL_SPAN_DB = 12.0
DEFAULT_MIN_LEVEL_BINS = 3
DEFAULT_LEVEL_BIN_DB = 6.0
DEFAULT_MAX_DWELL_S = 900.0
MIN_FIT_LABELS = 4
CLIP_LEVEL = 0.99  # fraction of ADC full scale; kept for callers that still name it
GAIN_MIN_DB = 0.0
GAIN_MAX_DB = 70.0
GAIN_STEP_DB = 3.0
GAIN_TARGET_PEAK_DBFS = -8.0
GAIN_HOT_PEAK_DBFS = -3.0
GAIN_COLD_PEAK_DBFS = -18.0
GAIN_DECIDE_AFTER = 3

_CLIENT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def utc_now_iso() -> str:
    return (
        datetime.now(timezone.utc)
        .isoformat(timespec="seconds")
        .replace("+00:00", "Z")
    )


def default_sessions_root() -> str:
    return os.path.join(_CLIENT_DIR, "recordings_level_cal")


def atomic_write_json(path: str, obj: Any) -> None:
    directory = os.path.dirname(os.path.abspath(path)) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".tmp-", suffix=".json", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(obj, f, indent=2, sort_keys=False)
            f.write("\n")
        os.replace(tmp, path)
    except Exception:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def load_json(path: str) -> Any:
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def session_path(session_dir: str) -> str:
    return os.path.join(session_dir, "session.json")


def calibration_path(session_dir: str) -> str:
    return os.path.join(session_dir, "calibration.json")


def new_session(
    *,
    session_dir: str,
    freqs_mhz: list[float],
    config_path: str,
    node_id: str,
    gain_db: float,
    adsb_path: str | None,
    min_transmissions: int = DEFAULT_MIN_TRANSMISSIONS,
    min_level_span_db: float = DEFAULT_MIN_LEVEL_SPAN_DB,
    max_dwell_s: float = DEFAULT_MAX_DWELL_S,
    site: dict[str, Any] | None = None,
) -> dict[str, Any]:
    os.makedirs(session_dir, exist_ok=True)
    os.makedirs(os.path.join(session_dir, "recordings", "captures"), exist_ok=True)
    session = {
        "kind": KIND,
        "created_at": utc_now_iso(),
        "updated_at": utc_now_iso(),
        "session_dir": os.path.abspath(session_dir),
        "config_path": os.path.abspath(config_path),
        "node_id": node_id,
        "gain_db": float(gain_db),
        "site": site,
        "adsb_path": adsb_path,
        "freqs_mhz": [float(f) for f in freqs_mhz],
        "settings": {
            "min_transmissions": int(min_transmissions),
            "min_level_span_db": float(min_level_span_db),
            "min_level_bins": DEFAULT_MIN_LEVEL_BINS,
            "level_bin_db": DEFAULT_LEVEL_BIN_DB,
            "max_dwell_s": float(max_dwell_s),
            "auto_gain": False,
        },
        "state": "idle",
        "current_freq_mhz": None,
        "freq_started_unix": None,
        "freqs": [
            {
                "mhz": float(f),
                "status": "waiting",
                "n": 0,
                "level_span_db": 0.0,
                "level_bins": 0,
                "message": "",
            }
            for f in freqs_mhz
        ],
        "transmissions": [],
        "log": [],
        "calibration": None,
        "error": None,
    }
    save_session(session)
    return session


def save_session(session: dict[str, Any]) -> None:
    session["updated_at"] = utc_now_iso()
    atomic_write_json(session_path(session["session_dir"]), session)


def load_session(session_dir: str) -> dict[str, Any]:
    session = load_json(session_path(session_dir))
    if not isinstance(session, dict) or session.get("kind") != KIND:
        raise ValueError(f"not a level-cal session: {session_dir}")
    session["session_dir"] = os.path.abspath(session_dir)
    return session


def append_log(session: dict[str, Any], message: str) -> None:
    session.setdefault("log", []).append({"t": utc_now_iso(), "message": message})
    if len(session["log"]) > 400:
        session["log"] = session["log"][-400:]


def local_adsb_available(adsb_path: str | None) -> bool:
    if not adsb_path or not os.path.isfile(adsb_path):
        return False
    rows = dump1090_json_to_adsb_snapshot(adsb_path)
    return bool(rows)


def snapshot_adsb(
    adsb_path: str | None,
    dest_path: str,
    *,
    site: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Snapshot local dump1090 JSON, or OpenSky when the local file is unavailable."""
    captured_at = time.time()
    result: dict[str, Any] = {
        "captured_at_unix": captured_at,
        "source_path": adsb_path,
        "source": None,
        "aircraft": [],
        "error": None,
        "raw_copied": False,
    }
    local_error = None
    rows: list[dict[str, Any]] = []
    if adsb_path and os.path.isfile(adsb_path):
        try:
            raw = load_json(adsb_path)
        except (OSError, json.JSONDecodeError) as e:
            local_error = f"ADS-B file unreadable: {e}"
        else:
            raw_copy = os.path.splitext(dest_path)[0] + "_raw.json"
            try:
                atomic_write_json(raw_copy, raw)
                result["raw_copied"] = True
                result["raw_path"] = raw_copy
            except OSError as e:
                local_error = f"could not copy ADS-B file: {e}"
            rows = dump1090_json_to_adsb_snapshot(adsb_path) or []
            for row in rows:
                row.setdefault("adsb_source", "local")
            if rows:
                result["source"] = "local"
                result["aircraft"] = rows
                atomic_write_json(dest_path, result)
                return result
            local_error = "local ADS-B file contained no aircraft"
    elif not adsb_path:
        local_error = "no local ADS-B JSON path configured"
    else:
        local_error = f"ADS-B file missing: {adsb_path}"

    site_lat = site_lon = None
    if isinstance(site, dict):
        try:
            site_lat = float(site["lat"])
            site_lon = float(site["lon"])
        except (KeyError, TypeError, ValueError):
            site_lat = site_lon = None
    if site_lat is None or site_lon is None:
        result["error"] = f"{local_error}; OpenSky needs a receiver lat/lon"
        atomic_write_json(dest_path, result)
        return result

    web_rows = fetch_opensky_adsb_snapshot(site_lat, site_lon)
    result["source"] = "opensky"
    result["source_path"] = "opensky"
    result["local_error"] = local_error
    result["aircraft"] = web_rows
    if not web_rows:
        result["error"] = f"{local_error}; OpenSky returned no aircraft"
    atomic_write_json(dest_path, result)
    return result


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(min(1.0, math.sqrt(a)))


def slant_range_and_elevation(
    site: dict[str, Any] | None, aircraft: dict[str, Any] | None
) -> tuple[float | None, float | None]:
    if not site or not aircraft:
        return None, None
    try:
        slat = float(site["lat"])
        slon = float(site["lon"])
        salt = float(site.get("alt_m") or 0.0)
        alat = float(aircraft["lat"])
        alon = float(aircraft["lon"])
        aalt = float(aircraft["alt_m"])
    except (KeyError, TypeError, ValueError):
        return None, None
    horiz = haversine_m(slat, slon, alat, alon)
    dalt = aalt - salt
    slant = math.hypot(horiz, dalt)
    elev = math.degrees(math.atan2(dalt, max(horiz, 1.0)))
    return slant, elev


def annotate_aircraft(
    aircraft: list[dict[str, Any]], site: dict[str, Any] | None
) -> list[dict[str, Any]]:
    rows = []
    for ac in aircraft:
        row = dict(ac)
        slant, elev = slant_range_and_elevation(site, ac)
        row["slant_range_m"] = slant
        row["elevation_deg"] = elev
        rows.append(row)
    rows.sort(
        key=lambda r: (
            r.get("slant_range_m") is None,
            r.get("slant_range_m") if r.get("slant_range_m") is not None else 0.0,
            str(r.get("tail") or r.get("hex") or ""),
        )
    )
    return rows


def measure_channel_level(
    path: str,
    *,
    channel_iq_peak: float | None = None,
) -> dict[str, Any]:
    """Absolute ADC dBFS. PCM16 channel files need the pre-write peak."""
    return measure_channel_wav(path, channel_iq_peak=channel_iq_peak)


def _level_from_processed(meta: dict[str, Any], channel: str) -> dict[str, Any]:
    """Prefer levels measured before PCM16 normalization."""
    if meta.get("level_absolute") and meta.get("channel_peak_dbfs") is not None:
        return {
            "peak_dbfs": float(meta["channel_peak_dbfs"]),
            "rms_dbfs": float(meta["channel_rms_dbfs"]),
            "noise_dbfs": float(meta.get("channel_noise_dbfs") or meta["channel_rms_dbfs"]),
            "clip_fraction": float(meta.get("channel_clip_fraction") or 0.0),
            "clipped": bool(meta.get("channel_clipped")),
            "duration_s": float(meta.get("channel_active_duration_s") or 0.0),
            "level_absolute": True,
            "level_ref": meta.get("level_ref") or "adc_dbfs",
        }
    peak = meta.get("channel_iq_peak")
    level = measure_channel_level(
        channel,
        channel_iq_peak=float(peak) if peak is not None else None,
    )
    if not level.get("duration_s") and meta.get("channel_active_duration_s") is not None:
        level["duration_s"] = float(meta["channel_active_duration_s"])
    return level


def coverage_from_levels(
    levels_dbfs: list[float],
    *,
    min_transmissions: int,
    min_level_span_db: float,
    min_level_bins: int = DEFAULT_MIN_LEVEL_BINS,
    level_bin_db: float = DEFAULT_LEVEL_BIN_DB,
) -> dict[str, Any]:
    n = len(levels_dbfs)
    if n == 0:
        span = 0.0
        bins = 0
    else:
        span = float(max(levels_dbfs) - min(levels_dbfs))
        bins = len({int(math.floor(v / level_bin_db)) for v in levels_dbfs})
    enough_n = n >= int(min_transmissions)
    enough_span = span >= float(min_level_span_db)
    enough_bins = bins >= int(min_level_bins)
    return {
        "n": n,
        "level_span_db": span,
        "level_bins": bins,
        "enough": bool(enough_n and enough_span and enough_bins),
        "need_n": max(0, int(min_transmissions) - n),
        "need_span_db": max(0.0, float(min_level_span_db) - span),
        "need_bins": max(0, int(min_level_bins) - bins),
    }


def freq_levels(session: dict[str, Any], freq_mhz: float) -> list[float]:
    levels = []
    for tx in session.get("transmissions") or []:
        if abs(float(tx.get("freq_mhz") or 0.0) - float(freq_mhz)) > 1e-6:
            continue
        if tx.get("level_gain_corr_db") is not None:
            levels.append(float(tx["level_gain_corr_db"]))
        elif tx.get("rms_dbfs") is not None:
            levels.append(float(tx["rms_dbfs"]))
    return levels


def refresh_freq_coverage(session: dict[str, Any], freq_mhz: float) -> dict[str, Any]:
    settings = session.get("settings") or {}
    cov = coverage_from_levels(
        freq_levels(session, freq_mhz),
        min_transmissions=int(settings.get("min_transmissions", DEFAULT_MIN_TRANSMISSIONS)),
        min_level_span_db=float(settings.get("min_level_span_db", DEFAULT_MIN_LEVEL_SPAN_DB)),
        min_level_bins=int(settings.get("min_level_bins", DEFAULT_MIN_LEVEL_BINS)),
        level_bin_db=float(settings.get("level_bin_db", DEFAULT_LEVEL_BIN_DB)),
    )
    for row in session.get("freqs") or []:
        if abs(float(row["mhz"]) - float(freq_mhz)) < 1e-6:
            row["n"] = cov["n"]
            row["level_span_db"] = cov["level_span_db"]
            row["level_bins"] = cov["level_bins"]
            break
    return cov


def site_from_rx(rx: dict[str, Any] | None) -> dict[str, Any] | None:
    if not isinstance(rx, dict):
        return None
    try:
        return {
            "lat": float(rx["lat"]),
            "lon": float(rx["lon"]),
            "alt_m": float(rx["alt_m"]) if rx.get("alt_m") is not None else None,
        }
    except (KeyError, TypeError, ValueError):
        return None


def _safe_load(path: str | None) -> dict[str, Any] | None:
    if not path or not os.path.isfile(path):
        return None
    try:
        obj = load_json(path)
    except (OSError, json.JSONDecodeError):
        return None
    return obj if isinstance(obj, dict) else None


def ingest_processed_json(session: dict[str, Any], json_path: str) -> dict[str, Any] | None:
    meta = _safe_load(json_path)
    if not meta:
        return None
    audio = meta.get("audio_filename")
    channel = meta.get("channel_filename")
    if not audio or not os.path.isfile(audio):
        return None
    if not channel or not os.path.isfile(channel):
        return None
    tx_id = os.path.splitext(os.path.basename(json_path))[0]
    for existing in session.get("transmissions") or []:
        if existing.get("id") == tx_id:
            return None
    rx_path = meta.get("rx_sidecar")
    rx = _safe_load(rx_path)
    site = site_from_rx(rx) or session.get("site")
    stem = None
    if isinstance(meta.get("iq_timing"), dict):
        stem = meta["iq_timing"].get("full_rate_capture_basename_no_ext")
    if not stem and rx_path:
        stem = os.path.basename(rx_path).replace("_rx.json", "")
    adsb_path = None
    adsb_snap: dict[str, Any] = {"aircraft": [], "error": "no ADS-B snapshot"}
    if stem:
        adsb_path = os.path.join(
            session["session_dir"], "recordings", "captures", f"{stem}_adsb.json"
        )
        loaded = _safe_load(adsb_path)
        if loaded:
            adsb_snap = loaded
        elif session.get("adsb_path"):
            adsb_snap = snapshot_adsb(session.get("adsb_path"), adsb_path, site=site)
            adsb_snap["late"] = True
    level = _level_from_processed(meta, channel)
    if meta.get("rx_gain_db") is not None:
        gain_db = float(meta["rx_gain_db"])
    elif adsb_snap.get("gain_db") is not None:
        gain_db = float(adsb_snap["gain_db"])
    else:
        gain_db = float(session.get("gain_db") or 0.0)
    freq_hz = meta.get("channel_freq_hz")
    freq_mhz = float(freq_hz) / 1e6 if freq_hz is not None else None
    aircraft = annotate_aircraft(list(adsb_snap.get("aircraft") or []), site)
    tx = {
        "id": tx_id,
        "freq_mhz": freq_mhz,
        "t_unix": meta.get("file_start_time"),
        "audio_path": audio,
        "channel_path": channel,
        "json_path": json_path,
        "rx_path": rx_path,
        "adsb_path": adsb_path,
        "adsb_error": adsb_snap.get("error"),
        "adsb_source": adsb_snap.get("source"),
        "adsb_late": bool(adsb_snap.get("late")),
        "aircraft": aircraft,
        "site": site,
        "gain_db": gain_db,
        "peak_dbfs": level["peak_dbfs"] if level.get("level_absolute") else None,
        "rms_dbfs": level["rms_dbfs"] if level.get("level_absolute") else None,
        "noise_dbfs": level["noise_dbfs"] if level.get("level_absolute") else None,
        "clip_fraction": level["clip_fraction"] if level.get("level_absolute") else None,
        "clipped": bool(level["clipped"]) if level.get("level_absolute") else False,
        "duration_s": level["duration_s"],
        "level_absolute": bool(level.get("level_absolute")),
        "level_ref": level.get("level_ref") or "adc_dbfs",
        "level_gain_corr_db": (
            float(level["rms_dbfs"]) - gain_db if level.get("level_absolute") else None
        ),
        "snr_peak_db": meta.get("snr_peak_db"),
        "label": None,
    }
    session.setdefault("transmissions", []).append(tx)
    if freq_mhz is not None:
        refresh_freq_coverage(session, freq_mhz)
    if freq_mhz is None:
        note = f"recorded {tx_id}"
    elif level.get("level_absolute"):
        note = f"recorded {tx_id} on {freq_mhz:.3f} MHz  rms {level['rms_dbfs']:.1f} dBFS"
    else:
        note = (
            f"recorded {tx_id} on {freq_mhz:.3f} MHz  "
            "level unavailable (channel WAV is peak-normalized)"
        )
    append_log(session, note)
    return tx


def scan_processed(session: dict[str, Any]) -> int:
    root = os.path.join(session["session_dir"], "recordings")
    added = 0
    if not os.path.isdir(root):
        return 0
    for name in sorted(os.listdir(root)):
        folder = os.path.join(root, name)
        if not os.path.isdir(folder) or name == "captures":
            continue
        for fn in sorted(os.listdir(folder)):
            if not fn.endswith(".json"):
                continue
            if ingest_processed_json(session, os.path.join(folder, fn)):
                added += 1
    return added


def snapshot_new_captures(session: dict[str, Any]) -> int:
    cap_dir = os.path.join(session["session_dir"], "recordings", "captures")
    if not os.path.isdir(cap_dir):
        return 0
    n = 0
    for fn in sorted(os.listdir(cap_dir)):
        if not fn.endswith("_rx.json"):
            continue
        stem = fn[: -len("_rx.json")]
        dest = os.path.join(cap_dir, f"{stem}_adsb.json")
        if os.path.isfile(dest):
            continue
        rx = _safe_load(os.path.join(cap_dir, fn))
        site = site_from_rx(rx) or session.get("site")
        snap = snapshot_adsb(session.get("adsb_path"), dest, site=site)
        snap["gain_db"] = float(session.get("gain_db") or 0.0)
        atomic_write_json(dest, snap)
        n += 1
        src = snap.get("source") or "none"
        append_log(session, f"ADS-B snapshot for {stem} via {src} ({len(snap.get('aircraft') or [])} aircraft)")
    return n


def import_recordings(session: dict[str, Any], recordings_dir: str) -> int:
    """Ingest already-processed products and snapshot ADS-B if a live file exists."""
    recordings_dir = os.path.abspath(recordings_dir)
    added = 0
    for name in sorted(os.listdir(recordings_dir)):
        folder = os.path.join(recordings_dir, name)
        if not os.path.isdir(folder) or name == "captures":
            continue
        for fn in sorted(os.listdir(folder)):
            if not fn.endswith(".json"):
                continue
            json_path = os.path.join(folder, fn)
            meta = _safe_load(json_path)
            if not meta:
                continue
            rx_path = meta.get("rx_sidecar")
            stem = None
            if isinstance(meta.get("iq_timing"), dict):
                stem = meta["iq_timing"].get("full_rate_capture_basename_no_ext")
            if not stem and rx_path:
                stem = os.path.basename(str(rx_path)).replace("_rx.json", "")
            if stem:
                dest = os.path.join(
                    session["session_dir"], "recordings", "captures", f"{stem}_adsb.json"
                )
                if not os.path.isfile(dest):
                    rx = _safe_load(str(rx_path) if rx_path else None)
                    snap = snapshot_adsb(
                        session.get("adsb_path"),
                        dest,
                        site=site_from_rx(rx) or session.get("site"),
                    )
                    snap["gain_db"] = float(session.get("gain_db") or 0.0)
                    atomic_write_json(dest, snap)
            if ingest_processed_json(session, json_path):
                added += 1
    append_log(session, f"imported {added} transmissions from {recordings_dir}")
    save_session(session)
    return added


def find_transmission(session: dict[str, Any], tx_id: str) -> dict[str, Any] | None:
    for tx in session.get("transmissions") or []:
        if tx.get("id") == tx_id:
            return tx
    return None


def apply_label(
    session: dict[str, Any],
    tx_id: str,
    *,
    hex_id: str | None = None,
    unmatched: bool = False,
) -> dict[str, Any]:
    tx = find_transmission(session, tx_id)
    if tx is None:
        raise KeyError(tx_id)
    if not tx.get("site"):
        tx["site"] = session.get("site")
        tx["aircraft"] = annotate_aircraft(list(tx.get("aircraft") or []), tx.get("site"))
    if unmatched:
        tx["label"] = {"unmatched": True, "hex": None, "tail": None}
        save_session(session)
        return tx
    if not hex_id:
        raise ValueError("hex is required unless unmatched")
    match = None
    for ac in tx.get("aircraft") or []:
        if str(ac.get("hex") or "").lower() == str(hex_id).lower():
            match = ac
            break
    if match is None:
        raise ValueError(f"aircraft {hex_id} is not in this snapshot")
    slant, elev = slant_range_and_elevation(tx.get("site"), match)
    tx["label"] = {
        "unmatched": False,
        "hex": match.get("hex"),
        "tail": match.get("tail"),
        "lat": match.get("lat"),
        "lon": match.get("lon"),
        "alt_m": match.get("alt_m"),
        "slant_range_m": slant,
        "elevation_deg": elev,
    }
    save_session(session)
    return tx


def _mad(values: np.ndarray) -> float:
    if values.size == 0:
        return 0.0
    med = float(np.median(values))
    return float(np.median(np.abs(values - med)))


def _fit_linear(x: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    a = np.column_stack([np.ones_like(x), x])
    coef, *_ = np.linalg.lstsq(a, y, rcond=None)
    pred = a @ coef
    return coef, y - pred


def fit_level_model(session: dict[str, Any]) -> dict[str, Any]:
    rows = []
    for tx in session.get("transmissions") or []:
        label = tx.get("label") or {}
        if not label or label.get("unmatched"):
            continue
        slant = label.get("slant_range_m")
        if slant is None or float(slant) < 100.0:
            continue
        if tx.get("clipped"):
            continue
        rows.append(
            {
                "id": tx["id"],
                "freq_mhz": tx.get("freq_mhz"),
                "level_db": float(tx["level_gain_corr_db"]),
                "rms_dbfs": float(tx["rms_dbfs"]),
                "gain_db": float(tx.get("gain_db") or 0.0),
                "slant_range_m": float(slant),
                "elevation_deg": label.get("elevation_deg"),
                "level_absolute": bool(tx.get("level_absolute")),
                "hex": label.get("hex"),
                "tail": label.get("tail"),
            }
        )
    if len(rows) < MIN_FIT_LABELS:
        result = {
            "ok": False,
            "error": f"need at least {MIN_FIT_LABELS} labeled unclipped transmissions with aircraft position",
            "n_labels": len(rows),
            "fitted_at": utc_now_iso(),
        }
        session["calibration"] = result
        save_session(session)
        return result

    x = np.log10(np.array([r["slant_range_m"] / 1000.0 for r in rows], dtype=float))
    y = np.array([r["level_db"] for r in rows], dtype=float)
    coef, resid = _fit_linear(x, y)
    keep = np.ones(len(rows), dtype=bool)
    if len(rows) >= 6:
        mad = _mad(resid)
        thresh = max(6.0, 2.5 * 1.4826 * mad)
        keep = np.abs(resid) <= thresh
        if int(np.count_nonzero(keep)) >= MIN_FIT_LABELS:
            coef, resid_kept = _fit_linear(x[keep], y[keep])
            resid = np.full(len(rows), np.nan)
            resid[keep] = resid_kept
        else:
            keep[:] = True
    used = [rows[i] for i in range(len(rows)) if keep[i]]
    resid_used = resid[keep]
    sigma = max(1.0, 1.4826 * _mad(resid_used)) if resid_used.size else 1.0
    ranges = [r["slant_range_m"] for r in used]
    model = {
        "kind": "gain_corrected_level_vs_log_range",
        "intercept_db": float(coef[0]),
        "slope_db_per_decade": float(coef[1]),
        "residual_sigma_db": float(sigma),
        "n": int(len(used)),
        "n_rejected": int(len(rows) - len(used)),
        "range_m_min": float(min(ranges)),
        "range_m_max": float(max(ranges)),
        "formula": "level_dbfs - gain_db = intercept_db + slope_db_per_decade * log10(slant_km)",
    }
    elevs = [
        float(r["elevation_deg"])
        for r in used
        if r.get("elevation_deg") is not None
    ]
    if len(elevs) == len(used) and (max(elevs) - min(elevs)) >= 15.0 and len(used) >= 8:
        xe = np.sin(np.radians(np.array(elevs, dtype=float)))
        a = np.column_stack([np.ones(len(used)), x[keep], xe])
        coef_e, *_ = np.linalg.lstsq(a, y[keep], rcond=None)
        pred = a @ coef_e
        resid_e = y[keep] - pred
        sigma_e = max(1.0, 1.4826 * _mad(resid_e))
        if sigma_e + 0.5 < sigma:
            model["elevation_coeff_db"] = float(coef_e[2])
            model["intercept_db"] = float(coef_e[0])
            model["slope_db_per_decade"] = float(coef_e[1])
            model["residual_sigma_db"] = float(sigma_e)
            model["formula"] = (
                "level_dbfs - gain_db = intercept_db + slope_db_per_decade * log10(slant_km)"
                " + elevation_coeff_db * sin(elevation)"
            )

    result = {
        "ok": True,
        "kind": KIND,
        "node_id": session.get("node_id"),
        "level_ref": "adc_dbfs" if used and all(r.get("level_absolute") for r in used) else None,
        "gain_db": session.get("gain_db"),
        "fitted_at": utc_now_iso(),
        "session_dir": session.get("session_dir"),
        "freqs_mhz": session.get("freqs_mhz"),
        "model": model,
        "labels": used,
        "rejected_ids": [rows[i]["id"] for i in range(len(rows)) if not keep[i]],
    }
    session["calibration"] = result
    session["state"] = "fitted"
    atomic_write_json(calibration_path(session["session_dir"]), result)
    labels_csv = os.path.join(session["session_dir"], "labels.csv")
    with open(labels_csv, "w", encoding="utf-8") as f:
        f.write("id,freq_mhz,tail,hex,rms_dbfs,gain_db,level_gain_corr_db,slant_range_m,elevation_deg\n")
        for r in used:
            f.write(
                f"{r['id']},{r.get('freq_mhz')},{r.get('tail') or ''},{r.get('hex') or ''},"
                f"{r['rms_dbfs']:.3f},{r['gain_db']:.2f},{r['level_db']:.3f},"
                f"{r['slant_range_m']:.1f},{'' if r.get('elevation_deg') is None else format(r['elevation_deg'], '.2f')}\n"
            )
    append_log(
        session,
        f"fit n={model['n']} slope={model['slope_db_per_decade']:.2f} dB/decade "
        f"sigma={model['residual_sigma_db']:.2f} dB",
    )
    save_session(session)
    return result


NM_PER_M = 1852.0
MIN_RANGE_SLOPE_DB = -1.0


def calibration_usable_for_range(cal: dict[str, Any] | None) -> bool:
    """A range guess needs an absolute-level fit whose level falls with distance."""
    if not isinstance(cal, dict) or not cal.get("ok"):
        return False
    if cal.get("level_ref") != "adc_dbfs":
        return False
    model = cal.get("model") or {}
    try:
        slope = float(model["slope_db_per_decade"])
        float(model["intercept_db"])
    except (KeyError, TypeError, ValueError):
        return False
    return slope <= MIN_RANGE_SLOPE_DB


def range_guess_from_level(
    cal: dict[str, Any],
    *,
    rms_dbfs: float,
    gain_db: float,
    freq_mhz: float | None = None,
    clipped: bool = False,
) -> dict[str, Any] | None:
    """Invert the site level fit into a slant-range guess. Solution engines ignore this."""
    if clipped or not calibration_usable_for_range(cal):
        return None
    freqs = cal.get("freqs_mhz") or []
    if freq_mhz is not None and freqs:
        if not any(abs(float(freq_mhz) - float(f)) < 0.002 for f in freqs):
            return None
    model = cal["model"]
    slope = float(model["slope_db_per_decade"])
    intercept = float(model["intercept_db"])
    level_db = float(rms_dbfs) - float(gain_db)
    log_km = (level_db - intercept) / slope
    if not math.isfinite(log_km):
        return None
    slant_m = (10.0 ** log_km) * 1000.0
    if not math.isfinite(slant_m) or slant_m <= 0.0:
        return None
    sigma = float(model.get("residual_sigma_db") or 0.0)
    factor = 10.0 ** (sigma / abs(slope)) if sigma > 0.0 else 1.0
    lo_m = slant_m / factor
    hi_m = slant_m * factor
    span_min = model.get("range_m_min")
    span_max = model.get("range_m_max")
    outside = False
    if span_min is not None and slant_m < float(span_min):
        outside = True
    if span_max is not None and slant_m > float(span_max):
        outside = True
    out = {
        "range_guess_m": float(slant_m),
        "range_guess_nm": float(slant_m) / NM_PER_M,
        "range_guess_lo_nm": float(lo_m) / NM_PER_M,
        "range_guess_hi_nm": float(hi_m) / NM_PER_M,
        "range_guess_outside_cal": outside,
        "range_guess_level_db": float(level_db),
        "channel_rms_dbfs": float(rms_dbfs),
        "rx_gain_db": float(gain_db),
    }
    if model.get("elevation_coeff_db") is not None:
        out["range_guess_elevation"] = "unapplied"
    return out


def _calibration_candidates(node_id: str | None) -> list[str]:
    root = default_sessions_root()
    if not os.path.isdir(root):
        return []
    paths = []
    prefix = f"{node_id}_" if node_id else ""
    for name in os.listdir(root):
        if prefix and not name.startswith(prefix):
            continue
        path = os.path.join(root, name, "calibration.json")
        if os.path.isfile(path):
            paths.append(path)
    paths.sort(key=lambda p: os.path.getmtime(p), reverse=True)
    return paths


def load_range_calibration(cfg: dict[str, Any]) -> dict[str, Any] | None:
    """Explicit ``upload.level_calibration``, else the newest usable fit for this node."""
    up = cfg.get("upload") if isinstance(cfg.get("upload"), dict) else {}
    explicit = str((up or {}).get("level_calibration") or "").strip()
    paths: list[str] = []
    if explicit:
        path = explicit if os.path.isabs(explicit) else os.path.join(_CLIENT_DIR, explicit)
        paths = [path]
    else:
        paths = _calibration_candidates(str((up or {}).get("node_id") or "") or None)
    for path in paths:
        if not os.path.isfile(path):
            continue
        try:
            cal = load_json(path)
        except (OSError, json.JSONDecodeError):
            continue
        if calibration_usable_for_range(cal):
            cal = dict(cal)
            cal["_path"] = path
            return cal
    return None


def write_session_config(
    base_cfg: dict[str, Any],
    *,
    dest_path: str,
    recordings_dir: str,
    freq_mhz: float,
    gain_db: float,
    adsb_path: str | None,
) -> str:
    cfg = json.loads(json.dumps(base_cfg))
    cfg["recordings_dir"] = os.path.abspath(recordings_dir)
    cfg["freqs_mhz"] = [float(freq_mhz)]
    cfg["freq"] = float(freq_mhz)
    cfg["dump1090_json_file"] = adsb_path
    upload = cfg.setdefault("upload", {})
    if not isinstance(upload, dict):
        upload = {}
        cfg["upload"] = upload
    upload["enabled"] = False
    cleanup = cfg.setdefault("cleanup", {})
    if not isinstance(cleanup, dict):
        cleanup = {}
        cfg["cleanup"] = cleanup
    cleanup["delete_full_rate_iq_wav"] = True
    cleanup["delete_channel_iq_wav"] = False
    cleanup["delete_demod_audio_wav"] = False
    cleanup["delete_output_json"] = False
    pluto = cfg.setdefault("pluto", {})
    if not isinstance(pluto, dict):
        pluto = {}
        cfg["pluto"] = pluto
    pluto["gain_db"] = float(gain_db)
    cfg["gain"] = float(gain_db)
    atomic_write_json(dest_path, cfg)
    return dest_path


def audio_to_pcm16_wav(src_path: str) -> bytes:
    data, sr = sf.read(src_path, dtype="float32", always_2d=True)
    mono = data[:, 0]
    peak = float(np.max(np.abs(mono))) if mono.size else 0.0
    if peak > 1.0:
        mono = mono / peak
    pcm = np.clip(np.round(mono * 32767.0), -32768, 32767).astype("<i2")
    import io
    import wave

    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sr))
        w.writeframes(pcm.tobytes())
    return buf.getvalue()


def _median(values: list[float]) -> float:
    ordered = sorted(values)
    mid = len(ordered) // 2
    if len(ordered) % 2:
        return float(ordered[mid])
    return 0.5 * (float(ordered[mid - 1]) + float(ordered[mid]))


def suggest_gain_change(
    transmissions: list[dict[str, Any]],
    current_gain_db: float,
    *,
    min_gain_db: float = GAIN_MIN_DB,
    max_gain_db: float = GAIN_MAX_DB,
) -> dict[str, Any] | None:
    """Raise or lower RX gain when recent peaks are clipped, hot, or too weak."""
    recent = [
        tx
        for tx in transmissions
        if tx.get("peak_dbfs") is not None
        and abs(float(tx.get("gain_db") or current_gain_db) - float(current_gain_db)) < 0.05
    ][-GAIN_DECIDE_AFTER:]
    if len(recent) < GAIN_DECIDE_AFTER:
        return None
    peaks = [float(tx["peak_dbfs"]) for tx in recent]
    median_peak = _median(peaks)
    clipped = any(bool(tx.get("clipped")) or float(tx["peak_dbfs"]) >= -0.5 for tx in recent)
    gain = float(current_gain_db)
    if clipped or median_peak >= GAIN_HOT_PEAK_DBFS:
        drop = max(GAIN_STEP_DB, min(12.0, math.ceil((median_peak - GAIN_TARGET_PEAK_DBFS) / GAIN_STEP_DB) * GAIN_STEP_DB))
        new_gain = max(float(min_gain_db), gain - drop)
        if new_gain < gain - 0.05:
            return {
                "gain_db": new_gain,
                "reason": (
                    f"recent peaks median {median_peak:.1f} dBFS"
                    + (" with clipping" if clipped else "")
                    + f"; lowering gain {gain:g} → {new_gain:g} dB"
                ),
            }
        return None
    if median_peak <= GAIN_COLD_PEAK_DBFS:
        rise = max(GAIN_STEP_DB, min(12.0, math.ceil((GAIN_TARGET_PEAK_DBFS - median_peak) / GAIN_STEP_DB) * GAIN_STEP_DB))
        new_gain = min(float(max_gain_db), gain + rise)
        if new_gain > gain + 0.05:
            return {
                "gain_db": new_gain,
                "reason": (
                    f"recent peaks median {median_peak:.1f} dBFS; "
                    f"raising gain {gain:g} → {new_gain:g} dB"
                ),
            }
    return None


def public_state(session: dict[str, Any] | None, extra: dict[str, Any] | None = None) -> dict[str, Any]:
    out = {"session": session, "now": time.time()}
    if extra:
        out.update(extra)
    return out
