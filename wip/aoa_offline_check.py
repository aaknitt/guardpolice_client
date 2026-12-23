#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
Offline go/no-go check for a dual-antenna (interferometer) node.

For each ``*_channel_rx2.wav`` (written by process_recording when ``pluto.rx_channels=2``)
prints the measured RX2-vs-RX1 phase and quality metrics. With ``--target LAT,LON,ALT``
(e.g. the ADS-B position of the aircraft that transmitted) it also prints the geometric
phase predicted from the array layout in the capture sidecar, and the residual
``measured - predicted``.

Across many captures of *different* aircraft the residual should be nearly constant (that
constant is the cable/hardware phase offset that ``aoa_calibrate.py`` measures). A residual circular
std of ~10-15 deg or less is a go; scattered residuals mean multipath, a wrong
``baseline_azimuth_deg``, or swapped antennas.

Example::

  python3 wip/aoa_offline_check.py recordings/126875000/*_channel_rx2.wav \\
      --target 43.21,-88.05,3500
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
import soundfile as sf

C_M_S = 299_792_458.0
BLOCK_S = 0.05


def _read_iq(path: str) -> tuple[np.ndarray, int]:
    data, fs = sf.read(path, dtype="float64", always_2d=True)
    return data[:, 0] + 1j * data[:, 1], int(fs)


def _circ_std(ph: np.ndarray) -> float:
    r = float(abs(np.mean(np.exp(1j * ph))))
    return math.pi if r <= 1e-12 else math.sqrt(max(0.0, -2.0 * math.log(r)))


def measure(rx1_path: str, rx2_path: str) -> dict:
    """Same quantities as ``aoa_direction.measure_phase`` (the upload estimator), simplified."""
    x1, fs1 = _read_iq(rx1_path)
    x2, fs2 = _read_iq(rx2_path)
    if fs1 != fs2:
        return {"error": "sample_rate_mismatch"}
    n = min(len(x1), len(x2))
    blk = max(16, int(BLOCK_S * fs1))
    nb = n // blk
    if nb < 1:
        return {"error": "too_short"}
    a = x1[: nb * blk].reshape(nb, blk)
    b = x2[: nb * blk].reshape(nb, blk)
    p1 = np.mean(np.abs(a) ** 2, axis=1)
    p2 = np.mean(np.abs(b) ** 2, axis=1)
    c12 = np.mean(b * np.conj(a), axis=1)
    act = p1 > 4.0 * np.percentile(p1, 10.0)
    if nb < 4 or not np.any(act):
        act = np.ones(nb, dtype=bool)
    r12 = complex(np.sum(c12[act]))
    coh = abs(r12) / max(math.sqrt(float(np.sum(p1[act]) * np.sum(p2[act]))), 1e-30)
    return {
        "phase_deg": math.degrees(math.atan2(r12.imag, r12.real)),
        "coherence": coh,
        "block_scatter_deg": math.degrees(_circ_std(np.angle(c12[act]))),
        "imbalance_db": 10.0 * math.log10(float(np.sum(p2[act])) / max(float(np.sum(p1[act])), 1e-30)),
        "active_s": float(np.count_nonzero(act)) * blk / fs1,
    }


def _ecef(lat: float, lon: float, alt: float) -> np.ndarray:
    a, e2 = 6378137.0, 6.69437999014e-3
    la, lo = math.radians(lat), math.radians(lon)
    n = a / math.sqrt(1 - e2 * math.sin(la) ** 2)
    return np.array(
        [
            (n + alt) * math.cos(la) * math.cos(lo),
            (n + alt) * math.cos(la) * math.sin(lo),
            (n * (1 - e2) + alt) * math.sin(la),
        ]
    )


def enu_vector(node: tuple, target: tuple) -> np.ndarray:
    """East/north/up metres from node (lat, lon, alt) to target (lat, lon, alt)."""
    lat, lon = math.radians(node[0]), math.radians(node[1])
    d = _ecef(*target) - _ecef(*node)
    e = -math.sin(lon) * d[0] + math.cos(lon) * d[1]
    nn = -math.sin(lat) * math.cos(lon) * d[0] - math.sin(lat) * math.sin(lon) * d[1] + math.cos(lat) * d[2]
    u = math.cos(lat) * math.cos(lon) * d[0] + math.cos(lat) * math.sin(lon) * d[1] + math.sin(lat) * d[2]
    return np.array([e, nn, u])


def baseline_unit(azimuth_deg: float, tilt_deg: float = 0.0) -> np.ndarray:
    az, tilt = math.radians(float(azimuth_deg)), math.radians(float(tilt_deg))
    return np.array([math.sin(az) * math.cos(tilt), math.cos(az) * math.cos(tilt), math.sin(tilt)])


def predicted_phase_deg(node: tuple, target: tuple, ifm: dict, freq_hz: float) -> tuple[float, float]:
    """(predicted geometric phase, target azimuth) — matches gp_core.aoa.predicted_phase_rad."""
    enu = enu_vector(node, target)
    v = enu / max(float(np.linalg.norm(enu)), 1e-9)
    base = baseline_unit(float(ifm["baseline_azimuth_deg"]), float(ifm.get("baseline_tilt_deg") or 0.0))
    lam = C_M_S / float(freq_hz)
    phi = 2.0 * math.pi * float(ifm["spacing_m"]) / lam * float(np.dot(base, v))
    return math.degrees(phi), math.degrees(math.atan2(enu[0], enu[1])) % 360.0


def _context(rx2_path: str) -> tuple[dict | None, tuple | None, float | None]:
    """Interferometer block, node (lat, lon, alt) and channel freq from process_recording JSON."""
    stem = rx2_path[: -len("_channel_rx2.wav")]
    try:
        with open(stem + ".json", encoding="utf-8") as f:
            out = json.load(f)
        with open(out["rx_sidecar"], encoding="utf-8") as f:
            side = json.load(f)
    except (OSError, KeyError, json.JSONDecodeError):
        return None, None, None
    node = None
    if all(side.get(k) is not None for k in ("lat", "lon", "alt_m")):
        node = (float(side["lat"]), float(side["lon"]), float(side["alt_m"]))
    return side.get("interferometer"), node, out.get("channel_freq_hz")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[1] if __doc__ else None)
    p.add_argument("rx2_wavs", nargs="+", help="*_channel_rx2.wav files")
    p.add_argument("--target", help="LAT,LON,ALT_M of the transmitter (e.g. from ADS-B)")
    p.add_argument("--node", help="LAT,LON,ALT_M override (default: capture sidecar)")
    args = p.parse_args(argv)
    target = tuple(float(x) for x in args.target.split(",")) if args.target else None
    node_override = tuple(float(x) for x in args.node.split(",")) if args.node else None

    pairs: list[tuple[float, float]] = []
    print("file,phase_deg,coherence,block_scatter_deg,imbalance_db,active_s,pred_deg,target_az_deg,resid_deg")
    for rx2 in args.rx2_wavs:
        rx1 = rx2.replace("_channel_rx2.wav", "_channel.wav")
        if not os.path.isfile(rx1):
            print(f"# skip {rx2}: no {os.path.basename(rx1)}", file=sys.stderr)
            continue
        m = measure(rx1, rx2)
        if "error" in m:
            print(f"# skip {rx2}: {m['error']}", file=sys.stderr)
            continue
        pred = az = res = None
        ifm, node, freq = _context(rx2)
        node = node_override or node
        if target and ifm and node and freq:
            pred, az = predicted_phase_deg(node, target, ifm, float(freq))
            res = (m["phase_deg"] - pred + 180.0) % 360.0 - 180.0
            pairs.append((math.radians(m["phase_deg"]), math.radians(pred)))
        fmt = lambda v: "" if v is None else f"{v:.2f}"  # noqa: E731
        print(
            f"{os.path.basename(rx2)},{m['phase_deg']:.2f},{m['coherence']:.4f},"
            f"{m['block_scatter_deg']:.2f},{m['imbalance_db']:.2f},{m['active_s']:.2f},"
            f"{fmt(pred)},{fmt(az)},{fmt(res)}"
        )
    if len(pairs) >= 2:
        meas = np.array([a for a, _ in pairs])
        pred_r = np.array([b for _, b in pairs])
        # The server fits the sign too: swapped antenna order flips it.
        best = min(
            ((_circ_std(meas - s * pred_r), s) for s in (1.0, -1.0)),
            key=lambda t: t[0],
        )
        r = meas - best[1] * pred_r
        mean = math.degrees(math.atan2(np.mean(np.sin(r)), np.mean(np.cos(r))))
        std = math.degrees(best[0])
        verdict = "GO" if std <= 15.0 else "NO-GO (check multipath / baseline_azimuth_deg)"
        print(
            f"# sign={best[1]:+.0f} residual mean={mean:.1f} deg (hardware offset) "
            f"circ_std={std:.1f} deg -> {verdict}"
        )
        if best[1] < 0:
            print("# sign=-1: RX1/RX2 antennas are the reverse of baseline_azimuth_deg (phase_sign=-1 in the calibration handles it)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
