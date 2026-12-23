#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
GuardPolice Pluto/LibreSDR receiver: PPS-gated IQ + host NMEA absolute time.

Schedules an integer ``t0_gps`` from host USB GPS (GNRMC) when available, asks
``pluto_ctld`` (ZMQ :5562) for a PPS-gated capture, converts ci16 IQ to the same
stereo PCM16 WAV + ``_rx.json`` contract as ``rtl_wavetrap_snr.py``, then runs
``process_recording.py`` (AM demod / optional upload).

Example (NOAA continuous carrier for timing bring-up)::

  python3 pluto_wavetrap.py --freq-mhz 162.400 --once

Aviation AM examples::

  python3 pluto_wavetrap.py --freq-mhz 126.875 --once
  python3 pluto_wavetrap.py --freq-mhz 125.35 --loop --interval 20
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import subprocess
import sys
import time
from typing import Any

import numpy as np
import soundfile as sf
import zmq

from gp_logging import configure_logging
from gps_nmea import open_gps_serial, schedule_t0_gps

_log = logging.getLogger("guardpolice.pluto_wavetrap")

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_DEFAULT_PRESETS_MHZ = {
    "noaa": 162.400,
    "enroute": 126.875,
    "approach": 125.35,
    "tower": 123.7,
    "elt": 121.5,
}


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


def capture_iq(
    sock: zmq.Socket,
    *,
    freq_hz: int,
    sample_rate_hz: int,
    samples: int,
    t0_gps: int | None,
    gain_db: float,
    require_gps: bool,
    tdd_sync: bool,
    node_id: str | None,
    lat: float | None,
    lon: float | None,
    alt_m: float | None,
) -> tuple[dict[str, Any], bytes]:
    req: dict[str, Any] = {
        "op": "capture",
        "freq_hz": int(freq_hz),
        "sample_rate_hz": int(sample_rate_hz),
        "samples": int(samples),
        "require_gps": bool(require_gps),
        "tdd_sync": bool(tdd_sync),
        "gain_db": float(gain_db),
    }
    if tdd_sync:
        if t0_gps is None:
            raise ValueError("t0_gps required when tdd_sync=true")
        req["t0_gps"] = int(t0_gps)
    if node_id:
        req["node_id"] = node_id
    if lat is not None and lon is not None:
        req["lat"] = float(lat)
        req["lon"] = float(lon)
        if alt_m is not None:
            req["alt"] = float(alt_m)
    sock.send_string(json.dumps(req))
    parts = sock.recv_multipart()
    if len(parts) == 1:
        err = json.loads(parts[0].decode())
        raise RuntimeError(f"capture failed: {json.dumps(err)}")
    meta = json.loads(parts[0].decode())
    return meta, parts[1]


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


def run_process_recording(wav_path: str) -> int:
    from gp_config import config_path

    script = os.path.join(_THIS_DIR, "process_recording.py")
    cfg = config_path()
    _log.info("spawning process_recording for %s (config %s)", wav_path, cfg)
    env = os.environ.copy()
    env["GUARDPOLICE_CONFIG"] = cfg
    return subprocess.call(
        [sys.executable, script, "-f", wav_path, "--config", cfg],
        cwd=_THIS_DIR,
        env=env,
    )


def one_capture(
    *,
    cfg: dict[str, Any],
    sock: zmq.Socket,
    ser,
    freq_mhz: float,
    args: argparse.Namespace,
) -> str:
    pcfg = _pluto_cfg(cfg)
    upload = cfg.get("upload") if isinstance(cfg.get("upload"), dict) else {}

    channel_hz = float(freq_mhz) * 1e6
    tune_offset = float(cfg.get("tune_offset_hz", pcfg.get("tune_offset_hz", 400_000)))
    # Offset LO like RTL path so the channel is not sitting on DC.
    rx_lo_hz = channel_hz - tune_offset
    sample_rate = int(args.sample_rate or pcfg.get("sample_rate_hz", 3_072_000))
    duration_s = float(args.duration or pcfg.get("duration_s", 0.5))
    samples = int(round(sample_rate * duration_s))
    # pluto_ctld tdd_sync soft cap ~0.97 s
    max_samples = int(sample_rate * 0.95)
    if samples > max_samples:
        _log.warning("clamping samples %d -> %d (tdd_sync limit)", samples, max_samples)
        samples = max_samples
    gain_db = float(args.gain if args.gain is not None else cfg.get("gain", pcfg.get("gain_db", 40)))
    lead_s = float(args.lead or pcfg.get("lead_s", 3.0))
    tdd_sync = not bool(args.no_tdd)
    require_gps = bool(tdd_sync) and not bool(args.allow_no_pps)

    schedule: dict[str, Any]
    t0_gps: int | None
    t0_source: str
    if tdd_sync:
        schedule = schedule_t0_gps(
            lead_s=lead_s,
            ser=ser,
            nmea_timeout_s=float(args.nmea_timeout),
            allow_wall_clock=not bool(args.require_nmea),
        )
        if schedule.get("t0_gps") is None:
            raise RuntimeError(schedule.get("error") or "failed to schedule t0_gps")
        t0_gps = int(schedule["t0_gps"])
        t0_source = str(schedule.get("source"))
        _log.info(
            "scheduled t0_gps=%d source=%s lead≈%.2fs freq=%.3f MHz LO=%.3f MHz fs=%d N=%d gain=%.1f",
            t0_gps,
            t0_source,
            t0_gps - time.time(),
            freq_mhz,
            rx_lo_hz / 1e6,
            sample_rate,
            samples,
            gain_db,
        )
    else:
        t0_gps = int(time.time()) + 1
        t0_source = "wall_clock_no_tdd"
        schedule = {"t0_gps": t0_gps, "source": t0_source, "lead_s": 0, "nmea": None}
        _log.warning(
            "RF-only capture (tdd_sync=false) — IQ is NOT PPS-absolute; freq=%.3f MHz",
            freq_mhz,
        )

    open_unix = int(time.time())
    try:
        meta, iq = capture_iq(
            sock,
            freq_hz=int(round(rx_lo_hz)),
            sample_rate_hz=sample_rate,
            samples=samples,
            t0_gps=t0_gps,
            gain_db=gain_db,
            require_gps=require_gps,
            tdd_sync=tdd_sync,
            node_id=upload.get("node_id"),
            lat=upload.get("lat"),
            lon=upload.get("lon"),
            alt_m=upload.get("alt_m"),
        )
    except RuntimeError as e:
        msg = str(e)
        if "PPS" in msg or "pps" in msg:
            _log.error(
                "pluto_ctld refused capture — live PPS is required for absolute timing. "
                "Restore the GPS 1PPS path into the FPGA (CN1/G15 jumper on current "
                "image, or MMCX/K18 after the bitstream remap). For antenna-only RF "
                "checks use --no-tdd. Detail: %s",
                msg,
            )
        raise
    cap0 = (meta.get("captures") or [{}])[0]
    glob = meta.get("global") or {}
    health = glob.get("timing:health") or {}
    gps_ns0 = cap0.get("gpsanchor:gps_ns0")
    time_source = "pluto_gps_ns0"
    degraded = bool(health.get("degraded")) or (health.get("pps_present") is False)
    if tdd_sync:
        if gps_ns0 is None:
            raise RuntimeError(
                f"capture missing gpsanchor:gps_ns0: {json.dumps(cap0)[:500]}"
            )
        gps_ns0 = int(gps_ns0)
    else:
        # Ungated RF check: prefer host wall clock — SDR OS time is often epoch
        # after reboot until chrony/NMEA lock, and gps_ns0 would be nonsense.
        gps_ns0 = int(time.time() * 1e9)
        time_source = "wall_clock_no_tdd"
        _log.warning(
            "ungated capture: stamping iq_start from host wall clock "
            "(sdr_gps_ns0=%s degraded=%s)",
            cap0.get("gpsanchor:gps_ns0"),
            degraded,
        )
    coarse = cap0.get("gpsanchor:coarse_skew_s")
    if tdd_sync and coarse not in (None, 0, 0.0):
        _log.error("coarse_skew_s=%s — drop this capture for TDOA", coarse)
        if not args.keep_skewed:
            raise RuntimeError(f"rejecting capture: coarse_skew_s={coarse}")

    readback_lo = cap0.get("core:frequency")
    if readback_lo is not None:
        rx_lo_hz = float(readback_lo)

    from gp_channel_plan import captures_dir

    out_dir = captures_dir(_THIS_DIR)
    stem_anchor = int(t0_gps) if t0_gps is not None else open_unix
    wav_path = os.path.join(out_dir, f"{open_unix}_{stem_anchor}.wav")
    n = ci16_le_to_stereo_pcm16(iq, sample_rate, wav_path)
    side = write_rx_sidecar(
        wav_path,
        rx_lo_hz=rx_lo_hz,
        channel_freq_hz=channel_hz,
        sample_rate_hz=sample_rate,
        open_unix_s=open_unix,
        t0_gps=stem_anchor,
        gps_ns0=gps_ns0,
        t0_source=t0_source,
        iq_time_source=time_source,
        pluto_meta=meta,
        schedule=schedule,
    )
    iq_start = gps_ns0 / 1e9
    _log.info(
        "wrote %s (%d samples) sidecar=%s iq_start=%.9f method=%s skew=%s",
        wav_path,
        n,
        side,
        iq_start,
        cap0.get("gpsanchor:method"),
        coarse,
    )
    # Also keep raw SigMF-ish meta for debug (not required by GuardPolice).
    dbg = os.path.splitext(wav_path)[0] + "_pluto_meta.json"
    with open(dbg, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, default=str)
        f.write("\n")

    if not args.no_process:
        rc = run_process_recording(wav_path)
        if rc != 0:
            raise RuntimeError(f"process_recording exited {rc}")
    return wav_path


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Pluto/LibreSDR GuardPolice receiver (PPS gate + host NMEA)."
    )
    g = p.add_mutually_exclusive_group()
    g.add_argument("--freq-mhz", type=float, help="Channel frequency in MHz")
    g.add_argument(
        "--preset",
        choices=sorted(_DEFAULT_PRESETS_MHZ.keys()),
        help="Named test frequency",
    )
    p.add_argument("--once", action="store_true", help="Single capture (default)")
    p.add_argument("--loop", action="store_true", help="Repeat captures until Ctrl-C")
    p.add_argument("--interval", type=float, default=15.0, help="Seconds between loop captures")
    p.add_argument("--duration", type=float, default=None, help="Capture length seconds (<0.95)")
    p.add_argument("--sample-rate", type=int, default=None)
    p.add_argument("--gain", type=float, default=None, help="RX gain dB")
    p.add_argument("--lead", type=float, default=None, help="t0_gps lead seconds")
    p.add_argument("--host", default=None, help="pluto_ctld host (default config/192.168.2.1)")
    p.add_argument("--port", type=int, default=None)
    p.add_argument("--serial-port", default=None, help="Host GPS serial (GNRMC)")
    p.add_argument("--nmea-timeout", type=float, default=5.0)
    p.add_argument(
        "--require-nmea",
        action="store_true",
        help="Fail if host GNRMC has no fix (default: fall back to wall clock)",
    )
    p.add_argument(
        "--allow-no-pps",
        action="store_true",
        help="Set require_gps=false (still needs PPS if tdd_sync; prefer --no-tdd for RF-only)",
    )
    p.add_argument(
        "--no-tdd",
        action="store_true",
        help="Ungated capture for antenna/RF bring-up (NOT absolute-time / TDOA capable)",
    )
    p.add_argument(
        "--keep-skewed",
        action="store_true",
        help="Keep captures with nonzero gpsanchor:coarse_skew_s",
    )
    p.add_argument("--no-process", action="store_true", help="Skip process_recording/upload")
    p.add_argument(
        "--sync-sdr-clock",
        action="store_true",
        help="Set SDR wall clock from host before capture (helps coarse_skew after reboot)",
    )
    p.add_argument("--log-level", default="INFO", choices=("DEBUG", "INFO", "WARNING", "ERROR"))
    from gp_config import add_config_argument

    add_config_argument(p)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    configure_logging(console_level=getattr(logging, args.log_level))

    from gp_config import apply_config_arg

    cfg_path = apply_config_arg(args)
    cfg = _load_config(cfg_path)
    pcfg = _pluto_cfg(cfg)

    if args.freq_mhz is not None:
        freq_mhz = float(args.freq_mhz)
    elif args.preset:
        freq_mhz = float(_DEFAULT_PRESETS_MHZ[args.preset])
    else:
        freq_mhz = float(cfg.get("freq", 162.400))

    host = args.host or pcfg.get("host") or "192.168.2.1"
    port = int(args.port or pcfg.get("port") or 5562)
    serial_port = args.serial_port or cfg.get("serial_port") or "/dev/ttyACM0"

    if args.sync_sdr_clock or bool(pcfg.get("sync_sdr_clock", cfg.get("sync_sdr_clock", False))):
        sync_sdr_clock(host)

    sock = _zmq_req(host, port, rcv_ms=int(pcfg.get("rcv_timeout_ms", 60_000)))
    try:
        pong = ping_ctl(sock)
        _log.info("pluto_ctld ping ok host=%s:%s caps=%s", host, port, pong.get("caps"))
    except Exception as e:
        _log.error("pluto_ctld ping failed (%s:%s): %s", host, port, e)
        return 2

    ser = None
    try:
        ser = open_gps_serial(serial_port)
        _log.info("opened host GPS serial %s", serial_port)
    except Exception as e:
        if args.require_nmea:
            _log.error("GPS serial open failed and --require-nmea set: %s", e)
            return 2
        _log.warning("GPS serial open failed (%s); wall-clock t0_gps fallback enabled", e)

    loop = bool(args.loop) and not bool(args.once)
    try:
        while True:
            try:
                wav = one_capture(cfg=cfg, sock=sock, ser=ser, freq_mhz=freq_mhz, args=args)
                _log.info("capture complete: %s", wav)
            except Exception:
                _log.exception("capture failed")
                if not loop:
                    return 1
            if not loop:
                return 0
            time.sleep(max(1.0, float(args.interval)))
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        sock.close(0)


if __name__ == "__main__":
    raise SystemExit(main())
