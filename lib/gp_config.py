#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Where the client folder and config file are, and how settings are read from a config dict.

This is the only module that opens the config file. A program calls ``load_config`` once at
startup and passes the dict to whatever needs it; library code takes ``cfg`` as an argument.
Paths inside the client folder start from ``CLIENT_DIR``.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
from typing import Any

_log = logging.getLogger("guardpolice.config")
#: Client folder (the parent of lib/): config.json, recordings/ and logfile/ live here.
CLIENT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_DEFAULT_CONFIG = os.path.join(CLIENT_DIR, "config.json")
_OVERRIDE: str | None = None


def config_path(explicit: str | None = None) -> str:
    """
    Resolve config path: explicit arg > in-process override > GUARDPOLICE_CONFIG >
    ``config.json`` in the client folder.
    """
    if explicit:
        return os.path.abspath(os.path.expanduser(str(explicit)))
    if _OVERRIDE:
        return _OVERRIDE
    env = os.environ.get("GUARDPOLICE_CONFIG", "").strip()
    if env:
        return os.path.abspath(os.path.expanduser(env))
    return _DEFAULT_CONFIG


def set_config_path(path: str) -> str:
    """Pin config for this process and export GUARDPOLICE_CONFIG for children."""
    global _OVERRIDE
    resolved = os.path.abspath(os.path.expanduser(str(path)))
    if not os.path.isfile(resolved):
        raise FileNotFoundError(f"config not found: {resolved}")
    _OVERRIDE = resolved
    os.environ["GUARDPOLICE_CONFIG"] = resolved
    return resolved


def load_config(path: str | None = None) -> dict[str, Any]:
    p = config_path(path)
    with open(p, encoding="utf-8") as f:
        return json.load(f)


def add_config_argument(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "-c",
        "--config",
        default=None,
        metavar="FILE",
        help=(
            "Config JSON path (default: config.json in the client folder, "
            "or GUARDPOLICE_CONFIG if set)"
        ),
    )


def apply_config_arg(args: argparse.Namespace) -> str:
    """If ``args.config`` is set, pin it; return the effective path."""
    explicit = getattr(args, "config", None)
    if explicit:
        return set_config_path(str(explicit))
    return config_path()


def pluto_section(cfg: dict[str, Any]) -> dict[str, Any]:
    p = cfg.get("pluto")
    return p if isinstance(p, dict) else {}


def gps_serial_port(cfg: dict[str, Any], *, default: str | None = None) -> str | None:
    """Host USB NMEA device. Prefers ``gps_serial_port``; accepts legacy ``serial_port``."""
    raw = cfg.get("gps_serial_port")
    if raw is None or str(raw).strip() == "":
        raw = cfg.get("serial_port")
    if raw is None or str(raw).strip() == "":
        return default
    return str(raw).strip()


def pluto_ctl_port(pcfg: dict[str, Any], *, default: int = 5562) -> int:
    """Control ZMQ port (``ctl_port``, legacy ``port``)."""
    if pcfg.get("ctl_port") is not None:
        return int(pcfg["ctl_port"])
    if pcfg.get("port") is not None:
        return int(pcfg["port"])
    return int(default)


def pluto_rx_channels(pcfg: dict[str, Any]) -> int:
    """``pluto.rx_channels``: 2 enables the coherent RX2 interferometer path; anything else is 1."""
    try:
        return 2 if int(pcfg.get("rx_channels", 1)) == 2 else 1
    except (TypeError, ValueError):
        return 1


def pluto_rx_port(pcfg: dict[str, Any]) -> int:
    """``pluto.rx_port``: which input a single-channel receiver records, 1 (default) or 2.

    Anything else raises: silently recording the other antenna would be worse than not starting.
    """
    raw = pcfg.get("rx_port", 1)
    try:
        port = int(raw)
    except (TypeError, ValueError):
        port = 0
    if port not in (1, 2) or isinstance(raw, bool):
        raise ValueError(f"pluto.rx_port must be 1 or 2, got {raw!r}")
    return port


def interferometer_section(cfg: dict[str, Any]) -> dict[str, Any] | None:
    """
    Top-level ``interferometer`` block (dual-antenna layout), or ``None`` if absent/invalid.

    Required: ``spacing_m`` (> 0) and ``baseline_azimuth_deg`` (degrees true, RX1 → RX2
    antenna). Optional: ``baseline_tilt_deg``, ``phase_offset_rad_hint``, ``antenna_model``.
    """
    raw = cfg.get("interferometer")
    if not isinstance(raw, dict):
        return None
    try:
        spacing = float(raw["spacing_m"])
        az = float(raw["baseline_azimuth_deg"]) % 360.0
    except (KeyError, TypeError, ValueError):
        return None
    if not (0.0 < spacing <= 10.0):
        return None
    out: dict[str, Any] = {"spacing_m": spacing, "baseline_azimuth_deg": az}
    try:
        out["baseline_tilt_deg"] = float(raw.get("baseline_tilt_deg") or 0.0)
    except (TypeError, ValueError):
        out["baseline_tilt_deg"] = 0.0
    if raw.get("phase_offset_rad_hint") is not None:
        try:
            out["phase_offset_rad_hint"] = float(raw["phase_offset_rad_hint"])
        except (TypeError, ValueError):
            pass
    if raw.get("antenna_model"):
        out["antenna_model"] = str(raw["antenna_model"])
    cal = _interferometer_calibration(raw)
    if cal:
        out.update(cal)
    return out


#: Node-side phase calibration keys (written by ``aoa_calibrate.py solve``). Bounds match
#: the server contract, which drops the whole interferometer block on a bad value.
INTERFEROMETER_CAL_KEYS = (
    "phase_sign",
    "phase_offset_rad",
    "phase_slope_rad_per_hz",
    "phase_ref_freq_hz",
    "phase_cal_sigma_rad",
    "calibration_source",
    "calibrated_at",
)


def _interferometer_calibration(raw: dict[str, Any]) -> dict[str, Any]:
    if raw.get("phase_offset_rad") is None:
        return {}
    try:
        out: dict[str, Any] = {"phase_offset_rad": float(raw["phase_offset_rad"])}
        if not (-math.pi <= out["phase_offset_rad"] <= math.pi):
            raise ValueError("phase_offset_rad outside ±pi")
        if raw.get("phase_sign") is not None:
            sign = int(raw["phase_sign"])
            if sign not in (1, -1):
                raise ValueError("phase_sign must be 1 or -1")
            out["phase_sign"] = sign
        if raw.get("phase_slope_rad_per_hz") is not None:
            slope = float(raw["phase_slope_rad_per_hz"])
            if not (abs(slope) <= 1e-6):
                raise ValueError("phase_slope_rad_per_hz outside ±1e-6")
            out["phase_slope_rad_per_hz"] = slope
        if raw.get("phase_ref_freq_hz") is not None:
            ref = float(raw["phase_ref_freq_hz"])
            if not (ref > 0):
                raise ValueError("phase_ref_freq_hz must be > 0")
            out["phase_ref_freq_hz"] = ref
        if raw.get("phase_cal_sigma_rad") is not None:
            sig = float(raw["phase_cal_sigma_rad"])
            if not (0.0 < sig <= math.pi):
                raise ValueError("phase_cal_sigma_rad must be in (0, pi]")
            out["phase_cal_sigma_rad"] = sig
    except (TypeError, ValueError) as e:
        _log.warning("ignoring interferometer phase calibration (%s) — rerun aoa_calibrate.py", e)
        return {}
    for k in ("calibration_source", "calibrated_at"):
        if raw.get(k):
            out[k] = str(raw[k])
    return out


#: Typical coax velocity factors: solid PE (RG-58/RG-213) 0.66, foam (LMR-400) 0.85.
DEFAULT_FEEDLINE_VELOCITY_FACTOR = 0.66
_C_M_S = 299_792_458.0
_MAX_ABS_DELAY_S = 0.01


def _delay_s(raw: Any, label: str) -> float:
    try:
        v = float(raw)
    except (TypeError, ValueError):
        raise ValueError(f"rx_delay.{label} must be a number (seconds)") from None
    if not (abs(v) <= _MAX_ABS_DELAY_S):
        raise ValueError(f"rx_delay.{label}={v!r} outside ±{_MAX_ABS_DELAY_S} s")
    return v


def rx_delay_section(cfg: dict[str, Any]) -> dict[str, Any]:
    """
    Node-local receive-chain delays (seconds; positive = signal appears later than its
    timestamp) from the top-level ``rx_delay`` block. Everything defaults to 0.

    - ``feedline_length_m`` / ``feedline_velocity_factor``: antenna coax, converted to delay.
    - ``extra_installation_delay_s``: preselector, LNA, bias-tee... (datasheet group delay).
    - ``hardware_delay_s`` (+ ``hardware_profile``, ``calibration_source``, ``calibrated_at``):
      SDR/firmware latency relative to the reference receiver; 0 until measured.
    - ``other_delays_s``: ``{name: seconds}`` for future named terms; summed by the server.

    Returns the fields reported in upload ``nodes[0].rx_delay`` (without ``software_delay_s``,
    which process_recording computes). Raises ``ValueError`` on invalid values.
    """
    raw = cfg.get("rx_delay")
    raw = raw if isinstance(raw, dict) else {}
    out: dict[str, Any] = {}

    install = 0.0
    if raw.get("feedline_length_m") is not None:
        try:
            length = float(raw["feedline_length_m"])
            vf = float(raw.get("feedline_velocity_factor") or DEFAULT_FEEDLINE_VELOCITY_FACTOR)
        except (TypeError, ValueError):
            raise ValueError("rx_delay.feedline_length_m / feedline_velocity_factor must be numbers") from None
        if length < 0 or not (0.3 <= vf <= 1.0):
            raise ValueError("rx_delay.feedline_length_m must be >= 0 and velocity factor in [0.3, 1.0]")
        install += length / (vf * _C_M_S)
    if raw.get("extra_installation_delay_s") is not None:
        install += _delay_s(raw["extra_installation_delay_s"], "extra_installation_delay_s")
    out["installation_delay_s"] = install

    out["hardware_delay_s"] = (
        _delay_s(raw["hardware_delay_s"], "hardware_delay_s")
        if raw.get("hardware_delay_s") is not None
        else 0.0
    )
    for key in ("hardware_profile", "calibration_source", "calibrated_at"):
        if raw.get(key):
            out[key] = str(raw[key])
    other = raw.get("other_delays_s")
    if isinstance(other, dict) and other:
        out["other_delays_s"] = {str(k): _delay_s(v, f"other_delays_s.{k}") for k, v in other.items()}
    return out


MONITOR_BIND_KEYWORDS = ("localhost", "tailnet", "all")


def monitor_settings(cfg: dict[str, Any]) -> tuple[list[str], int]:
    """Web monitor ``(bind, port)`` from ``monitor.bind`` / ``monitor.port``.

    ``bind`` entries are ``localhost``, ``tailnet``, ``all`` or IP addresses;
    default ``["localhost"]``. The port falls back to legacy
    ``pluto.monitor_port``, then 8780; 0 disables the monitor. Raises
    ``ValueError`` on a bad entry.
    """
    import ipaddress

    mon = cfg.get("monitor") if isinstance(cfg.get("monitor"), dict) else {}
    raw = mon.get("bind", ["localhost"])
    if isinstance(raw, str):
        raw = [raw]
    if not isinstance(raw, list) or not raw:
        raise ValueError("monitor.bind must list at least one of localhost, tailnet, all or an IP address")
    bind: list[str] = []
    for item in raw:
        name = str(item).strip()
        if name.lower() in MONITOR_BIND_KEYWORDS:
            name = name.lower()
        else:
            try:
                ipaddress.ip_address(name)
            except ValueError:
                raise ValueError(f"monitor.bind: {item!r} is not localhost, tailnet, all or an IP address") from None
        if name not in bind:
            bind.append(name)
    port = mon.get("port")
    if port is None:
        port = pluto_section(cfg).get("monitor_port", 8780)
    try:
        port = int(port)
    except (TypeError, ValueError):
        raise ValueError(f"monitor.port must be a number, got {port!r}") from None
    if not 0 <= port <= 65535:
        raise ValueError(f"monitor.port {port} out of range")
    return bind, port


def pluto_gain_db(cfg: dict[str, Any], pcfg: dict[str, Any] | None = None, *, default: float = 30.0) -> float:
    """RX gain from ``pluto.gain_db``; legacy top-level ``gain`` as fallback only."""
    p = pcfg if pcfg is not None else pluto_section(cfg)
    if p.get("gain_db") is not None:
        return float(p["gain_db"])
    if cfg.get("gain") is not None:
        return float(cfg["gain"])
    return float(default)
