#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Shared Pluto/LibreSDR control helpers for GuardPolice (stream + tooling)."""

from __future__ import annotations

import json
import logging
import os
import subprocess
import time
from typing import Any

import numpy as np
import soundfile as sf
import zmq

_log = logging.getLogger("guardpolice.pluto_ctl")

DEFAULT_PRESETS_MHZ = {
    "noaa": 162.400,
    "enroute": 126.875,
    "approach": 125.35,
    "tower": 123.7,
    "elt": 121.5,
}

# Back-compat alias used by older call sites.
_DEFAULT_PRESETS_MHZ = DEFAULT_PRESETS_MHZ


def _load_config(path: str | None = None) -> dict[str, Any]:
    from gp_config import load_config

    return load_config(path)


def _pluto_cfg(cfg: dict[str, Any]) -> dict[str, Any]:
    p = cfg.get("pluto")
    return p if isinstance(p, dict) else {}


def _zmq_req(host: str, port: int, rcv_ms: int = 60_000) -> zmq.Socket:
    sock = zmq.Context.instance().socket(zmq.REQ)
    sock.RCVTIMEO = int(rcv_ms)
    sock.SNDTIMEO = 5_000
    sock.connect(f"tcp://{host}:{port}")
    return sock


def ping_ctl(sock: zmq.Socket) -> dict[str, Any]:
    sock.send_string("ping")
    return json.loads(sock.recv_string())


def ci16_le_to_stereo_pcm16(
    iq_bytes: bytes,
    sample_rate_hz: int,
    out_path: str,
    *,
    headroom: float = 0.5,
) -> int:
    """Write GuardPolice stereo I/Q WAV (PCM16). Returns complex sample count."""
    arr = np.frombuffer(iq_bytes, dtype="<i2")
    if arr.size % 2:
        raise ValueError(f"odd ci16 byte length {len(iq_bytes)}")
    iq = arr.reshape(-1, 2).astype(np.float32) / 32768.0
    iq *= float(headroom)
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    sf.write(out_path, iq, int(sample_rate_hz), subtype="PCM_16")
    return int(iq.shape[0])


def write_rx_sidecar(
    wav_path: str,
    *,
    rx_lo_hz: float,
    channel_freq_hz: float,
    sample_rate_hz: int,
    open_unix_s: int,
    t0_gps: int,
    gps_ns0: int | None,
    t0_source: str,
    iq_time_source: str,
    pluto_meta: dict[str, Any],
    schedule: dict[str, Any],
    channel_freqs_hz: list[float] | tuple[float, ...] | None = None,
    mlat_timing_ok: bool = True,
) -> str:
    side = os.path.splitext(wav_path)[0] + "_rx.json"
    cap0 = (pluto_meta.get("captures") or [{}])[0]
    glob = pluto_meta.get("global") or {}
    chans = (
        [float(x) for x in channel_freqs_hz]
        if channel_freqs_hz
        else [float(channel_freq_hz)]
    )
    timing_ok = bool(mlat_timing_ok) and gps_ns0 is not None
    payload: dict[str, Any] = {
        "rx_lo_hz": float(rx_lo_hz),
        "channel_freq_hz": float(channel_freq_hz),
        "channel_freqs_hz": chans,
        "iq_sample_rate_hz": int(sample_rate_hz),
        "recording_file_open_unix_s": int(open_unix_s),
        "gnss_pulse_filename_anchor_unix_s": int(t0_gps),
        # Digital PPS gate — no PIN diode RF watermark in this WAV.
        "pps_pulse_present": False,
        "trim_trailing_pps_second": False,
        "iq_time_source": str(iq_time_source),
        "t0_gps": int(t0_gps),
        "t0_gps_source": t0_source,
        # False ⇒ do not use this capture for MLAT / discovery pairing.
        "mlat_timing_ok": bool(timing_ok),
        "pluto": {
            "gpsanchor:gps_ns0": cap0.get("gpsanchor:gps_ns0") if timing_ok else None,
            "gpsanchor:method": cap0.get("gpsanchor:method"),
            "gpsanchor:second_source": cap0.get("gpsanchor:second_source"),
            "gpsanchor:coarse_skew_s": cap0.get("gpsanchor:coarse_skew_s"),
            "gpsanchor:degraded": cap0.get("gpsanchor:degraded") or cap0.get("ctl:degraded"),
            "core:frequency": cap0.get("core:frequency"),
            "timing:health": glob.get("timing:health"),
            "schedule": {
                "source": schedule.get("source"),
                "lead_s": schedule.get("lead_s"),
                "nmea": schedule.get("nmea"),
            },
        },
    }
    if timing_ok:
        payload["iq_start_unix_exact"] = float(gps_ns0) / 1e9
    with open(side, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, default=str)
        f.write("\n")
    return side


def sync_sdr_clock(host: str) -> None:
    """Best-effort set SDR wall clock from host (busybox ``date -u -s``)."""
    stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime())
    cmd = [
        "sshpass",
        "-p",
        "analog",
        "ssh",
        "-o",
        "StrictHostKeyChecking=no",
        "-o",
        "UserKnownHostsFile=/dev/null",
        f"root@{host}",
        f"date -u -s '{stamp}'",
    ]
    try:
        subprocess.run(cmd, check=False, capture_output=True, text=True, timeout=10)
        _log.info("synced SDR clock toward %s UTC", stamp)
    except Exception as e:
        _log.warning("SDR clock sync skipped: %s", e)
