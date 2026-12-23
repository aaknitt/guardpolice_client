#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""OpenSky Network bbox query → GuardPolice ADS-B snapshot rows.

Same web capture the ingest server uses when a node has no local dump1090
picture: ±100 statute miles around the receiver, mapped to hex/tail/lat/lon/
alt_m/heading/speed. Optional OAuth via GUARDPOLICE_OPENSKY_CLIENT_ID and
GUARDPOLICE_OPENSKY_CLIENT_SECRET.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Any

_DEFAULT_RADIUS_MI = 100.0
_MI_TO_M = 1609.344
_M_PER_DEG_LAT = 111_320.0
_OPENSKY_STATES_URL = "https://opensky-network.org/api/states/all"
_MS_TO_KNOTS = 1.943844

_cache_lock = threading.Lock()
_cache: dict[tuple[Any, ...], tuple[float, list[dict[str, Any]]]] = {}


def opensky_enabled() -> bool:
    raw = os.environ.get("GUARDPOLICE_OPENSKY_ENABLED", "1").strip().lower()
    return raw not in ("0", "false", "no", "off")


def opensky_radius_mi() -> float:
    raw = os.environ.get("GUARDPOLICE_OPENSKY_RADIUS_MI", "").strip()
    if not raw:
        return _DEFAULT_RADIUS_MI
    try:
        v = float(raw)
    except ValueError:
        return _DEFAULT_RADIUS_MI
    return v if math.isfinite(v) and v > 0 else _DEFAULT_RADIUS_MI


def bbox_around_receiver(
    lat: float,
    lon: float,
    *,
    radius_mi: float | None = None,
) -> tuple[float, float, float, float]:
    r_mi = float(opensky_radius_mi() if radius_mi is None else radius_mi)
    r_m = r_mi * _MI_TO_M
    dlat = r_m / _M_PER_DEG_LAT
    cos_lat = max(abs(math.cos(math.radians(lat))), 1e-6)
    dlon = r_m / (_M_PER_DEG_LAT * cos_lat)
    return (
        max(-90.0, lat - dlat),
        max(-180.0, lon - dlon),
        min(90.0, lat + dlat),
        min(180.0, lon + dlon),
    )


def opensky_states_to_adsb_snapshot(states: list[Any] | None) -> list[dict[str, Any]]:
    if not states:
        return []
    rows: list[dict[str, Any]] = []
    for sv in states:
        if not isinstance(sv, (list, tuple)) or len(sv) < 11:
            continue
        icao24 = sv[0]
        callsign = sv[1]
        lon = sv[5]
        lat = sv[6]
        baro_alt_m = sv[7]
        velocity_ms = sv[9]
        true_track = sv[10]
        geo_alt_m = sv[13] if len(sv) > 13 else None

        hex_id = str(icao24).strip().lower() if icao24 else None
        if hex_id == "":
            hex_id = None
        tail = callsign.strip() or None if isinstance(callsign, str) else None
        try:
            lat_f = float(lat) if lat is not None else None
        except (TypeError, ValueError):
            lat_f = None
        try:
            lon_f = float(lon) if lon is not None else None
        except (TypeError, ValueError):
            lon_f = None
        alt_m: float | None = None
        for cand in (baro_alt_m, geo_alt_m):
            if cand is None:
                continue
            try:
                alt_m = float(cand)
                break
            except (TypeError, ValueError):
                continue
        try:
            heading_deg = float(true_track) if true_track is not None else None
        except (TypeError, ValueError):
            heading_deg = None
        try:
            speed_knots = float(velocity_ms) * _MS_TO_KNOTS if velocity_ms is not None else None
        except (TypeError, ValueError):
            speed_knots = None
        row = {
            "hex": hex_id,
            "tail": tail,
            "lat": lat_f,
            "lon": lon_f,
            "alt_m": alt_m,
            "heading_deg": heading_deg,
            "speed_knots": speed_knots,
            "adsb_source": "opensky",
        }
        if any(row.get(k) is not None for k in ("hex", "tail", "lat", "lon")):
            rows.append(row)
    return rows


def _opensky_auth_header() -> dict[str, str] | None:
    client_id = os.environ.get("GUARDPOLICE_OPENSKY_CLIENT_ID", "").strip()
    client_secret = os.environ.get("GUARDPOLICE_OPENSKY_CLIENT_SECRET", "").strip()
    if not client_id or not client_secret:
        return None
    token_url = os.environ.get(
        "GUARDPOLICE_OPENSKY_TOKEN_URL",
        "https://auth.opensky-network.org/auth/realms/opensky-network/protocol/openid-connect/token",
    )
    body = urllib.parse.urlencode(
        {
            "grant_type": "client_credentials",
            "client_id": client_id,
            "client_secret": client_secret,
        }
    ).encode("utf-8")
    req = urllib.request.Request(
        token_url,
        data=body,
        headers={"Content-Type": "application/x-www-form-urlencoded"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=15) as resp:
        payload = json.loads(resp.read().decode("utf-8"))
    token = payload.get("access_token")
    if not token:
        return None
    return {"Authorization": f"Bearer {token}"}


def _cache_ttl_s() -> float:
    raw = os.environ.get("GUARDPOLICE_OPENSKY_CACHE_TTL_S", "15").strip()
    try:
        v = float(raw)
    except ValueError:
        return 15.0
    return v if math.isfinite(v) and v >= 0 else 15.0


def fetch_opensky_adsb_snapshot(
    lat: float,
    lon: float,
    *,
    radius_mi: float | None = None,
    timeout_s: float = 12.0,
) -> list[dict[str, Any]]:
    """GET OpenSky states around the receiver. Failures return []."""
    if not opensky_enabled():
        return []
    r_mi = float(opensky_radius_mi() if radius_mi is None else radius_mi)
    cache_key = (round(lat, 2), round(lon, 2), round(r_mi, 1))
    ttl = _cache_ttl_s()
    now = time.monotonic()
    if ttl > 0:
        with _cache_lock:
            hit = _cache.get(cache_key)
            if hit is not None and (now - hit[0]) <= ttl:
                return [dict(r) for r in hit[1]]

    lamin, lomin, lamax, lomax = bbox_around_receiver(lat, lon, radius_mi=r_mi)
    qs = urllib.parse.urlencode(
        {
            "lamin": f"{lamin:.6f}",
            "lomin": f"{lomin:.6f}",
            "lamax": f"{lamax:.6f}",
            "lomax": f"{lomax:.6f}",
        }
    )
    url = f"{_OPENSKY_STATES_URL}?{qs}"
    headers = {"Accept": "application/json", "User-Agent": "GuardPolice-level-cal/1.0"}
    try:
        auth = _opensky_auth_header()
        if auth:
            headers.update(auth)
    except Exception:
        pass
    req = urllib.request.Request(url, headers=headers, method="GET")
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw = json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, urllib.error.HTTPError, TimeoutError, json.JSONDecodeError, OSError):
        return []
    except Exception:
        return []
    states = raw.get("states") if isinstance(raw, dict) else None
    rows = opensky_states_to_adsb_snapshot(states if isinstance(states, list) else None)
    if ttl > 0:
        with _cache_lock:
            _cache[cache_key] = (time.monotonic(), rows)
    return [dict(r) for r in rows]
