#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
Find calibration transmitters near the node for ``aoa_calibrate.py``.

Sources (US government public data, one request per lookup, cached on disk):

* FM broadcast — FCC FM Query, pipe-delimited list output (``transition.fcc.gov/fcc-bin/fmq``).
  Coordinates are NAD 83 (≈ WGS 84 at this scale); antenna height is the radiation centre AMSL.
* ASOS/AWOS — FAA 28-day NASR subscription, ``FRQ.csv`` (``FACILITY_TYPE == ASOS_AWOS``).
  The listed position is the weather sensor, which is not always where the VHF transmitter
  antenna is, so these carry a larger position σ and are down-weighted by the fit.

If a source cannot be reached, the most recent cached lookup for a nearby position is used.
Third-party station sites (radio-locator.com, radiolookup.com, …) are deliberately not used:
their terms prohibit or restrict automated access.
"""

from __future__ import annotations

import csv
import datetime as dt
import io
import json
import logging
import math
import os
import zipfile
from dataclasses import asdict, dataclass, field
from typing import Any, Callable
from urllib.request import Request, urlopen

_log = logging.getLogger("guardpolice.aoa_tx_lookup")

FCC_FMQ_URL = "https://transition.fcc.gov/fcc-bin/fmq"
FAA_FRQ_URL = "https://nfdc.faa.gov/webContent/28DaySub/extra/{cycle}_FRQ_CSV.zip"
#: Any known 28-day NASR cycle effective date; later cycles follow every 28 days.
NASR_ANCHOR = dt.date(2026, 11, 26)
USER_AGENT = "guardpolice-aoa-calibrate/1 (receiver calibration; https://theguardpolice.com/about)"

#: FCC coordinates are published to the whole second (≈ 30 m).
FCC_POS_SIGMA_M = 30.0
DEFAULT_AWOS_POS_SIGMA_M = 300.0
#: Another licensed station on the same frequency within this power ratio spoils the measurement.
#: An uncorrelated co-channel signal P_i/P_s below biases the phase by at most ≈ P_i/P_s rad (1.8° at 15 dB).
CO_CHANNEL_MIN_RATIO_DB = 15.0

Fetch = Callable[[str, float], bytes]


@dataclass
class Candidate:
    name: str
    freq_hz: float
    lat: float
    lon: float
    alt_m: float | None
    source: str
    distance_km: float
    bearing_deg: float
    pos_sigma_m: float
    erp_kw: float | None = None
    polarization: str | None = None
    notes: list[str] = field(default_factory=list)

    def tx_entry(self) -> dict[str, Any]:
        """``--tx-file`` entry (see ``aoa_calibrate.load_tx_file``)."""
        out = {
            "name": self.name,
            "freq_mhz": round(self.freq_hz / 1e6, 6),
            "lat": round(self.lat, 6),
            "lon": round(self.lon, 6),
            "alt_m": None if self.alt_m is None else round(self.alt_m, 1),
            "source": self.source,
            "pos_sigma_m": self.pos_sigma_m,
        }
        if self.erp_kw is not None:
            out["erp_kw"] = self.erp_kw
        if self.polarization:
            out["polarization"] = self.polarization
        return out


# ── geometry ─────────────────────────────────────────────────────────────────


def distance_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple[float, float]:
    """Great-circle distance (km) and initial bearing (deg true) from point 1 to point 2."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    d = 2 * 6371.0088 * math.asin(min(1.0, math.sqrt(a)))
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return d, math.degrees(math.atan2(y, x)) % 360.0


def _dms(value: float) -> tuple[int, int, float]:
    v = abs(float(value))
    d = int(v)
    m = int((v - d) * 60)
    s = round((v - d - m / 60.0) * 3600.0, 1)
    if s >= 60.0:
        m, s = m + 1, 0.0
    if m >= 60:
        d, m = d + 1, 0
    return d, m, s


# ── fetching / cache ────────────────────────────────────────────────────────


def http_get(url: str, timeout_s: float) -> bytes:
    # The FCC edge returns 403 to requests without ordinary Accept/Accept-Language headers.
    req = Request(
        url,
        headers={"User-Agent": USER_AGENT, "Accept": "text/html,text/plain,*/*", "Accept-Language": "en-US,en"},
    )
    with urlopen(req, timeout=timeout_s) as resp:
        return resp.read()


def _write_cache(path: str, data: bytes) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(data)


# ── FCC FM ───────────────────────────────────────────────────────────────────


def fcc_fm_url(lat: float, lon: float, radius_km: float) -> str:
    from urllib.parse import urlencode

    la, lo = _dms(lat), _dms(lon)
    q = {
        "list": "4",
        "dist": f"{radius_km:.0f}",
        "dlat2": la[0],
        "mlat2": la[1],
        "slat2": f"{la[2]:.1f}",
        "NS": "N" if lat >= 0 else "S",
        "dlon2": lo[0],
        "mlon2": lo[1],
        "slon2": f"{lo[2]:.1f}",
        "EW": "W" if lon < 0 else "E",
        "freq": "87.7",
        "fre2": "108.0",
        "size": "9",
    }
    return FCC_FMQ_URL + "?" + urlencode(q)


def _num(s: str) -> float | None:
    s = str(s).strip().split(" ")[0]
    if not s or s == "-":
        return None
    try:
        return float(s)
    except ValueError:
        return None


def parse_fcc_fm(text: str) -> list[dict[str, Any]]:
    """Rows of the FM Query pipe-delimited list (field order: fcc.gov/media/radio/am-fm-tv-textlist-key)."""
    rows = []
    for line in text.splitlines():
        if not line.startswith("|"):
            continue
        f = [x.strip() for x in line.split("|")]
        if len(f) < 37:
            continue
        try:
            lat = (int(f[20]) + int(f[21]) / 60.0 + float(f[22]) / 3600.0) * (-1 if f[19] == "S" else 1)
            lon = (int(f[24]) + int(f[25]) / 60.0 + float(f[26]) / 3600.0) * (-1 if f[23] == "W" else 1)
            freq = float(f[2].split()[0]) * 1e6
        except (ValueError, IndexError):
            continue
        rows.append(
            {
                "call": f[1] if f[1] not in ("", "-") else f"FAC{f[18]}",
                "freq_hz": freq,
                "service": f[3],
                "da": f[5],
                "status": f[9],
                "city": f[10],
                "state": f[11],
                "erp_h_kw": _num(f[14]),
                "erp_v_kw": _num(f[15]),
                "haat_m": _num(f[17]) or _num(f[16]),
                "facility_id": f[18],
                "lat": lat,
                "lon": lon,
                "rcamsl_m": _num(f[32]) or _num(f[31]),
            }
        )
    return rows


def _polarization(erp_h: float | None, erp_v: float | None) -> str:
    h, v = erp_h or 0.0, erp_v or 0.0
    if v <= 0:
        return "horizontal"
    if h <= 0:
        return "vertical"
    return "circular" if abs(10 * math.log10(v / h)) <= 1.0 else "elliptical"


def _rel_power(erp_kw: float, dist_km: float) -> float:
    return erp_kw / max(dist_km, 1.0) ** 2


def fm_candidates(
    rows: list[dict[str, Any]],
    node: tuple[float, float, float],
    *,
    min_km: float = 10.0,
    max_km: float = 100.0,
    services: tuple[str, ...] = ("FM",),
    allow_horizontal: bool = False,
) -> tuple[list[Candidate], list[str]]:
    """
    Licensed stations usable as references, plus human-readable reasons for rejections.
    Positions are the main site (service FM); auxiliary licenses (FS, the backup site a station
    uses during maintenance) only matter as not-a-rival. A station caught on its auxiliary site
    is left out by the fit's outlier rejection.
    """
    live = []
    for r in rows:
        if r["status"] != "LIC":
            continue
        r = dict(r)
        r["distance_km"], r["bearing_deg"] = distance_bearing(node[0], node[1], r["lat"], r["lon"])
        r["erp_kw"] = max(r["erp_h_kw"] or 0.0, r["erp_v_kw"] or 0.0)
        live.append(r)
    main: dict[tuple[str, str], dict[str, Any]] = {}
    for r in live:
        if r["service"] in services:
            key = (r["facility_id"], f"{r['freq_hz']:.0f}")
            if key not in main or r["erp_kw"] > main[key]["erp_kw"]:
                main[key] = r
    out: list[Candidate] = []
    skipped: list[str] = []
    for r in main.values():
        tag = f"{r['call']} {r['freq_hz'] / 1e6:.1f}"
        if not (min_km <= r["distance_km"] <= max_km):
            skipped.append(f"{tag}: {r['distance_km']:.0f} km outside {min_km:.0f}–{max_km:.0f} km")
            continue
        pol = _polarization(r["erp_h_kw"], r["erp_v_kw"])
        if pol == "horizontal" and not allow_horizontal:
            skipped.append(f"{tag}: horizontally polarized only (weak on vertical antennas)")
            continue
        me = _rel_power(r["erp_kw"], r["distance_km"])
        rivals = [
            o
            for o in live
            if o["facility_id"] != r["facility_id"]
            and abs(o["freq_hz"] - r["freq_hz"]) < 1e3
            and o["erp_kw"] > 0
            and 10 * math.log10(me / _rel_power(o["erp_kw"], o["distance_km"])) < CO_CHANNEL_MIN_RATIO_DB
        ]
        if rivals:
            skipped.append(f"{tag}: co-channel with {', '.join(sorted({o['call'] for o in rivals}))}")
            continue
        notes = []
        if r["da"] == "DA":
            notes.append("directional antenna")
        out.append(
            Candidate(
                name=r["call"],
                freq_hz=r["freq_hz"],
                lat=r["lat"],
                lon=r["lon"],
                alt_m=r["rcamsl_m"],
                source="fcc_fm",
                distance_km=r["distance_km"],
                bearing_deg=r["bearing_deg"],
                pos_sigma_m=FCC_POS_SIGMA_M,
                erp_kw=r["erp_kw"],
                polarization=pol,
                notes=notes,
            )
        )
    return out, skipped


def lookup_fcc_fm(
    node: tuple[float, float, float],
    cache_dir: str,
    *,
    radius_km: float = 100.0,
    timeout_s: float = 30.0,
    fetch: Fetch = http_get,
) -> tuple[list[dict[str, Any]], str]:
    """
    FM Query rows near ``node`` and where they came from (``fcc`` / ``cache``). Always asks the
    FCC (one request per calibration); the last answer for this ~10 km cell is the outage fallback.
    """
    path = os.path.join(cache_dir, f"fcc_fm_{node[0]:.1f}_{node[1]:.1f}_{radius_km:.0f}km.txt")
    url = fcc_fm_url(node[0], node[1], radius_km)
    try:
        data = fetch(url, timeout_s)
        rows = parse_fcc_fm(data.decode("utf-8", errors="replace"))
        if not rows:
            raise ValueError("FCC FM Query returned no station rows")
        _write_cache(path, data)
        return rows, "fcc"
    except Exception as e:
        _log.warning("FCC FM Query failed (%s) — using the cached lookup", e)
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return parse_fcc_fm(f.read()), "cache"
    except OSError:
        raise RuntimeError("FCC FM Query unreachable and no cached lookup here — retry later or pass --tx/--tx-file")


# ── FAA ASOS/AWOS ────────────────────────────────────────────────────────────


def nasr_cycles(today: dt.date) -> list[dt.date]:
    """Effective dates of the current and previous 28-day NASR cycles."""
    n = (today - NASR_ANCHOR).days // 28
    cur = NASR_ANCHOR + dt.timedelta(days=28 * n)
    return [cur, cur - dt.timedelta(days=28)]


def _cycle_name(d: dt.date) -> str:
    return d.strftime("%d_%b_%Y")


def parse_faa_awos(frq_csv: str) -> list[dict[str, Any]]:
    out = []
    for r in csv.DictReader(io.StringIO(frq_csv)):
        if r.get("FACILITY_TYPE") != "ASOS_AWOS":
            continue
        try:
            out.append(
                {
                    "id": r["FACILITY"],
                    "type": r.get("SERVICED_SITE_TYPE") or "AWOS",
                    "city": r.get("SERVICED_CITY", ""),
                    "state": r.get("SERVICED_STATE", ""),
                    "lat": float(r["LAT_DECIMAL"]),
                    "lon": float(r["LONG_DECIMAL"]),
                    "freq_hz": float(r["FREQ"]) * 1e6,
                }
            )
        except (KeyError, TypeError, ValueError):
            continue
    return out


def lookup_faa_awos(
    cache_dir: str,
    *,
    today: dt.date | None = None,
    refresh: bool = False,
    timeout_s: float = 60.0,
    fetch: Fetch = http_get,
) -> tuple[list[dict[str, Any]], str]:
    """All ASOS/AWOS rows from the current NASR cycle (cached per cycle)."""
    cycles = nasr_cycles(today or dt.date.today())
    for cyc in cycles:
        path = os.path.join(cache_dir, f"faa_frq_{cyc.isoformat()}.csv")
        if not refresh and os.path.isfile(path):
            with open(path, encoding="utf-8", errors="replace") as f:
                return parse_faa_awos(f.read()), f"cache {cyc.isoformat()}"
    for cyc in cycles:
        url = FAA_FRQ_URL.format(cycle=_cycle_name(cyc))
        try:
            data = fetch(url, timeout_s)
            with zipfile.ZipFile(io.BytesIO(data)) as z:
                csv_bytes = z.read("FRQ.csv")
        except Exception as e:
            _log.info("FAA NASR %s unavailable (%s)", cyc.isoformat(), e)
            continue
        path = os.path.join(cache_dir, f"faa_frq_{cyc.isoformat()}.csv")
        _write_cache(path, csv_bytes)
        return parse_faa_awos(csv_bytes.decode("utf-8", errors="replace")), f"faa {cyc.isoformat()}"
    old = sorted(n for n in _listdir(cache_dir) if n.startswith("faa_frq_") and n.endswith(".csv"))
    if old:
        with open(os.path.join(cache_dir, old[-1]), encoding="utf-8", errors="replace") as f:
            return parse_faa_awos(f.read()), f"stale cache {old[-1]}"
    raise RuntimeError("FAA NASR frequency file unreachable and not cached")


def _listdir(path: str) -> list[str]:
    try:
        return os.listdir(path)
    except OSError:
        return []


def awos_candidates(
    rows: list[dict[str, Any]],
    node: tuple[float, float, float],
    *,
    min_km: float = 5.0,
    max_km: float = 60.0,
    pos_sigma_m: float = DEFAULT_AWOS_POS_SIGMA_M,
    band_hz: tuple[float, float] = (108e6, 137e6),
) -> tuple[list[Candidate], list[str]]:
    near = []
    for r in rows:
        if not (band_hz[0] <= r["freq_hz"] <= band_hz[1]):
            continue
        d, b = distance_bearing(node[0], node[1], r["lat"], r["lon"])
        if d <= 3.0 * max_km:
            near.append({**r, "distance_km": d, "bearing_deg": b})
    out: list[Candidate] = []
    skipped: list[str] = []
    for r in near:
        tag = f"{r['id']} {r['freq_hz'] / 1e6:.3f}"
        if not (min_km <= r["distance_km"] <= max_km):
            continue
        # Similar low-power transmitters: anything on the frequency within 3× the distance (≈ −10 dB) interferes.
        rivals = [
            o for o in near if o is not r and abs(o["freq_hz"] - r["freq_hz"]) < 1e3 and o["distance_km"] < 3.0 * r["distance_km"]
        ]
        if rivals:
            skipped.append(f"{tag}: co-channel with {', '.join(sorted({o['id'] for o in rivals}))}")
            continue
        out.append(
            Candidate(
                name=f"{r['id']}-{r['type']}",
                freq_hz=r["freq_hz"],
                lat=r["lat"],
                lon=r["lon"],
                alt_m=None,
                source="faa_awos",
                distance_km=r["distance_km"],
                bearing_deg=r["bearing_deg"],
                pos_sigma_m=pos_sigma_m,
                notes=["sensor position; transmitter antenna may be elsewhere on the field", "may be off the air"],
            )
        )
    return out, skipped


# ── selection ────────────────────────────────────────────────────────────────


def select_candidates(
    fm: list[Candidate], awos: list[Candidate], *, n_fm: int = 10, n_awos: int = 3, sectors: int = 8
) -> list[Candidate]:
    """
    Spread FM picks over bearing sectors (strongest first in each), so the fit sees many
    directions (antenna order, azimuth) and frequencies (cable delay). Nearest AWOS are kept as
    in-band references.
    """
    width = 360.0 / sectors
    bins: dict[int, list[Candidate]] = {}
    for c in sorted(fm, key=lambda c: -_rel_power(c.erp_kw or 0.0, c.distance_km)):
        bins.setdefault(int(c.bearing_deg // width) % sectors, []).append(c)
    picked: list[Candidate] = []
    sites: dict[tuple[float, float], int] = {}
    while len(picked) < n_fm and any(bins.values()):
        for k in sorted(bins):
            while bins[k]:
                c = bins[k].pop(0)
                site = (round(c.lat, 2), round(c.lon, 2))
                if sites.get(site, 0) >= 2:  # same tower: geometry adds nothing after two frequencies
                    continue
                sites[site] = sites.get(site, 0) + 1
                picked.append(c)
                break
            if len(picked) >= n_fm:
                break
    picked += sorted(awos, key=lambda c: c.distance_km)[:n_awos]
    return picked


def discover(
    node: tuple[float, float, float],
    cache_dir: str,
    *,
    fm: bool = True,
    awos: bool = True,
    radius_km: float = 100.0,
    min_km: float = 10.0,
    n_fm: int = 10,
    n_awos: int = 3,
    awos_pos_sigma_m: float = DEFAULT_AWOS_POS_SIGMA_M,
    allow_horizontal: bool = False,
    refresh: bool = False,
    fetch: Fetch = http_get,
) -> dict[str, Any]:
    report: dict[str, Any] = {"node": list(node), "sources": {}, "skipped": [], "errors": []}
    fm_c: list[Candidate] = []
    aw_c: list[Candidate] = []
    if fm:
        try:
            rows, src = lookup_fcc_fm(node, cache_dir, radius_km=radius_km, fetch=fetch)
            report["sources"]["fcc_fm"] = src
            fm_c, sk = fm_candidates(rows, node, min_km=min_km, max_km=radius_km, allow_horizontal=allow_horizontal)
            report["skipped"] += sk
        except Exception as e:
            report["errors"].append(f"FM: {e}")
    if awos:
        try:
            rows, src = lookup_faa_awos(cache_dir, refresh=refresh, fetch=fetch)
            report["sources"]["faa_awos"] = src
            aw_c, sk = awos_candidates(rows, node, pos_sigma_m=awos_pos_sigma_m)
            report["skipped"] += sk
        except Exception as e:
            report["errors"].append(f"AWOS: {e}")
    report["candidates"] = {"fm": len(fm_c), "awos": len(aw_c)}
    report["selected"] = select_candidates(fm_c, aw_c, n_fm=n_fm, n_awos=n_awos)
    return report


def format_report(rep: dict[str, Any]) -> str:
    out = [
        "sources: " + (", ".join(f"{k} ({v})" for k, v in rep["sources"].items()) or "none"),
        f"usable: {rep['candidates']['fm']} FM, {rep['candidates']['awos']} ASOS/AWOS; selected {len(rep['selected'])}",
        "",
        f"  {'name':<16}{'MHz':>9}{'km':>7}{'brg°':>7}{'ERP kW':>8}  {'pol':<11}{'pos σ':>6}  notes",
    ]
    for c in rep["selected"]:
        erp = f"{c.erp_kw:.1f}" if c.erp_kw is not None else "-"
        out.append(
            f"  {c.name[:15]:<16}{c.freq_hz / 1e6:>9.3f}{c.distance_km:>7.1f}{c.bearing_deg:>7.1f}{erp:>8}"
            f"  {(c.polarization or '-'):<11}{c.pos_sigma_m:>5.0f}m  {'; '.join(c.notes)}"
        )
    for e in rep["errors"]:
        out.append(f"  ERROR {e}")
    return "\n".join(out)


def write_tx_file(path: str, rep: dict[str, Any]) -> str:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    doc = {
        "generated_at": dt.datetime.now(dt.timezone.utc).replace(microsecond=0).isoformat(),
        "node": rep["node"],
        "sources": rep["sources"],
        "transmitters": [c.tx_entry() for c in rep["selected"]],
        "candidates_detail": [asdict(c) for c in rep["selected"]],
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=2)
    return path
