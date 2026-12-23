#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""
Continuous SNR-triggered GuardPolice receiver for Pluto/LibreSDR GPS-timing.

This firmware build has no ``stream_start`` — ungated DMA is unreliable — so we
monitor by taking a PPS-gated burst every GPS second (up to ~0.65 s of IQ per
second). That gives absolute ``gps_ns0`` on every block and ~65% listen duty cycle.

State machine (mirrors ``rtl_wavetrap_snr.py`` intent):

  Idle  --snr>thresh-->  Active  --snr low for hang_s-->  close WAV + process

A short pre-roll of prior blocks is prepended when Active starts so the
beginning of a transmission is not clipped.

Examples::

  python3 pluto_wavetrap_snr.py --preset enroute --sync-sdr-clock
  python3 pluto_wavetrap_snr.py --freq-mhz 125.35 --snr-threshold 12
  python3 pluto_wavetrap_snr.py --preset noaa   # continuous carrier smoke test
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import subprocess
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from gp_logging import configure_logging
from gps_nmea import open_gps_serial, wait_gnrmc_unix
from gp_channel_plan import (
    build_channel_plan,
    captures_dir,
    channel_active_sample_ranges,
    empty_channel_activity,
    hot_channels_from_peaks,
    merge_channel_snr_peaks,
    process_opts_from_cfg,
    resolve_freqs_mhz,
    update_channel_activity,
)
from pluto_wavetrap import (
    _DEFAULT_PRESETS_MHZ,
    _load_config,
    _pluto_cfg,
    _zmq_req,
    capture_iq,
    ci16_le_to_stereo_pcm16,
    ping_ctl,
    sync_sdr_clock,
    write_rx_sidecar,
)

_log = logging.getLogger("guardpolice.pluto_wavetrap_snr")
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))


@dataclass
class Block:
    t0_gps: int
    gps_ns0: int
    iq: bytes
    meta: dict[str, Any]
    snr_db: float
    sig_db: float
    noise_db: float
    t0_source: str
    all_snrs_db: list[float] = field(default_factory=list)


@dataclass
class TrapState:
    mode: str = "Idle"  # Idle | Active
    preroll: deque[Block] = field(default_factory=deque)
    active: list[Block] = field(default_factory=list)
    last_hot_mono: float = 0.0
    open_unix_s: int | None = None
    # Per-listen-freq peak SNR while Active (same order as plan.freqs_hz).
    channel_snr_peak_db: list[float] = field(default_factory=list)


def _iq_fc32(iq_bytes: bytes) -> np.ndarray:
    arr = np.frombuffer(iq_bytes, dtype="<i2").astype(np.float32).reshape(-1, 2)
    return (arr[:, 0] + 1j * arr[:, 1]) / 32768.0


def estimate_snr_db(
    iq_bytes: bytes,
    sample_rate_hz: int,
    mix_hz: float,
    *,
    channel_hz: float = 8_000.0,
    fft_size: int = 4096,
    tail_only: bool = True,
    iq_fc32: np.ndarray | None = None,
) -> tuple[float, float, float]:
    """
    Mix channel to DC, estimate SNR from one FFT frame.

    ``tail_only`` (default True) converts/uses only the last ``fft_size`` samples
    instead of the whole block — much cheaper for multi-channel SNR probes.
    Pass ``iq_fc32`` to reuse a shared float conversion across channels.

    Returns (snr_db, signal_db, noise_db).
    """
    need = int(fft_size)
    if iq_fc32 is not None:
        iq = iq_fc32
    elif tail_only:
        # ci16 stereo: 4 bytes/sample
        nbytes = min(len(iq_bytes), need * 4)
        if nbytes < 64 * 4:
            return (-99.0, -99.0, -99.0)
        # Align to end of buffer
        start = len(iq_bytes) - nbytes
        start -= start % 4
        iq = _iq_fc32(iq_bytes[start:])
    else:
        iq = _iq_fc32(iq_bytes)
    if iq.size < fft_size:
        fft_size = int(2 ** int(np.floor(np.log2(max(64, iq.size)))))
    if iq.size < fft_size:
        return (-99.0, -99.0, -99.0)
    frame = iq[-fft_size:] * np.hanning(fft_size)
    t = np.arange(fft_size, dtype=np.float64) / float(sample_rate_hz)
    frame = frame * np.exp(-2j * np.pi * float(mix_hz) * t)
    spec = np.fft.fftshift(np.fft.fft(frame))
    psd = (np.abs(spec) ** 2).astype(np.float64)
    freqs = np.fft.fftshift(np.fft.fftfreq(fft_size, 1.0 / sample_rate_hz))
    # Signal: bins near DC within channel_hz
    sig_mask = np.abs(freqs) <= float(channel_hz)
    if not np.any(sig_mask):
        sig_mask[fft_size // 2] = True
    sig_power = float(np.mean(psd[sig_mask]))
    # Noise: everything else, drop top 5% outliers (carriers / spurs)
    noise_bins = psd[~sig_mask]
    if noise_bins.size < 16:
        noise_power = float(np.median(psd) + 1e-20)
    else:
        thr = np.percentile(noise_bins, 95)
        kept = noise_bins[noise_bins <= thr]
        noise_power = float(np.mean(kept) + 1e-20)
    sig_db = 10.0 * np.log10(sig_power + 1e-20)
    noise_db = 10.0 * np.log10(noise_power + 1e-20)
    return (sig_db - noise_db, sig_db, noise_db)


def estimate_snr_db_multi(
    iq_bytes: bytes,
    sample_rate_hz: int,
    mixes_hz: list[float] | tuple[float, ...],
    *,
    channel_hz: float = 8_000.0,
    fft_size: int = 4096,
    tail_only: bool = True,
) -> tuple[float, float, float, int, list[float]]:
    """Best SNR across mixes. Returns (snr, sig, noise, best_index, all_snrs_db)."""
    # One float conversion shared across channels.
    if tail_only:
        need = int(fft_size)
        nbytes = min(len(iq_bytes), need * 4)
        start = len(iq_bytes) - nbytes
        start -= start % 4
        shared = _iq_fc32(iq_bytes[max(0, start) :])
    else:
        shared = _iq_fc32(iq_bytes)
    best = (-99.0, -99.0, -99.0, 0)
    all_snrs: list[float] = []
    for i, mix in enumerate(mixes_hz):
        snr, sig, noise = estimate_snr_db(
            iq_bytes,
            sample_rate_hz,
            mix_hz=float(mix),
            channel_hz=channel_hz,
            fft_size=fft_size,
            tail_only=tail_only,
            iq_fc32=shared,
        )
        all_snrs.append(float(snr))
        if snr > best[0]:
            best = (float(snr), float(sig), float(noise), int(i))
    return (*best, all_snrs)


def _next_t0(lead_s: float) -> int:
    now = time.time()
    t0 = int(now) + max(1, int(np.ceil(lead_s)))
    while t0 - now < lead_s - 0.05:
        t0 += 1
    return t0


def _trim_block_hang_tail(
    blocks: list[Block],
    snr_thresh: float,
    sample_rate: int,
    *,
    enabled: bool,
    max_trim_s: float,
) -> tuple[list[Block], int, float]:
    """
    Drop trailing below-threshold blocks, capped at ``max_trim_s`` of IQ.

    Returns (kept, n_removed, seconds_removed).
    """
    if not enabled or not blocks or max_trim_s <= 0.0 or sample_rate <= 0:
        return blocks, 0, 0.0
    kept = list(blocks)
    removed = 0
    trimmed_s = 0.0
    while (
        len(kept) > 1
        and float(kept[-1].snr_db) < float(snr_thresh)
        and trimmed_s < float(max_trim_s)
    ):
        blk = kept[-1]
        blk_s = (len(blk.iq) / 4.0) / float(sample_rate)
        if trimmed_s + blk_s > float(max_trim_s) + 1e-9 and removed > 0:
            break
        kept.pop()
        removed += 1
        trimmed_s += blk_s
    return kept, removed, trimmed_s


def close_recording(
    state: TrapState,
    *,
    cfg: dict[str, Any],
    args: argparse.Namespace,
    rx_lo_hz: float,
    channel_hz: float,
    sample_rate: int,
    channel_freqs_hz: list[float] | tuple[float, ...] | None = None,
    snr_thresh: float | None = None,
    trim_hang_tail: bool = True,
    hang_tail_trim_s: float = 0.35,
) -> str | None:
    thresh = float(
        snr_thresh
        if snr_thresh is not None
        else (
            args.snr_threshold
            if getattr(args, "snr_threshold", None) is not None
            else 12.0
        )
    )
    blocks, n_trim, trimmed_s = _trim_block_hang_tail(
        state.active,
        thresh,
        sample_rate,
        enabled=trim_hang_tail,
        max_trim_s=hang_tail_trim_s,
    )
    if n_trim:
        _log.info(
            "trimmed %d hang-tail cold block(s) (%.2fs, cap=%.2fs)",
            n_trim,
            trimmed_s,
            hang_tail_trim_s,
        )
    if not blocks:
        return None
    first = blocks[0]
    open_unix = int(state.open_unix_s or time.time())
    t0_gps = int(first.t0_gps)
    gps_ns0 = int(first.gps_ns0)
    iq = b"".join(b.iq for b in blocks)
    out_dir = captures_dir(_THIS_DIR)
    wav_path = os.path.join(out_dir, f"{open_unix}_{t0_gps}.wav")
    n = ci16_le_to_stereo_pcm16(iq, sample_rate, wav_path)
    schedule = {
        "source": first.t0_source,
        "lead_s": getattr(args, "lead", None),
        "nmea": None,
        "blocks": len(blocks),
        "snr_first_db": first.snr_db,
        "snr_last_db": blocks[-1].snr_db,
    }
    write_rx_sidecar(
        wav_path,
        rx_lo_hz=rx_lo_hz,
        channel_freq_hz=channel_hz,
        sample_rate_hz=sample_rate,
        open_unix_s=open_unix,
        t0_gps=t0_gps,
        gps_ns0=gps_ns0,
        t0_source=first.t0_source,
        iq_time_source="pluto_gps_ns0",
        pluto_meta=first.meta,
        schedule=schedule,
        channel_freqs_hz=channel_freqs_hz,
    )
    # Extra trap debug on sidecar
    side = os.path.splitext(wav_path)[0] + "_rx.json"
    with open(side, encoding="utf-8") as f:
        obj = json.load(f)
    freqs = list(channel_freqs_hz) if channel_freqs_hz else [float(channel_hz)]
    first_hot, last_hot = empty_channel_activity(len(freqs))
    off = 0
    for b in blocks:
        n_blk = len(b.iq) // 4
        snrs = b.all_snrs_db or [float(b.snr_db)] * len(freqs)
        update_channel_activity(
            first_hot,
            last_hot,
            offset=off,
            n_samples=n_blk,
            snrs_db=snrs,
            threshold_db=thresh,
        )
        off += n_blk
    _, peak_map = hot_channels_from_peaks(
        freqs, state.channel_snr_peak_db, thresh
    )
    hot = [
        float(f)
        for i, f in enumerate(freqs)
        if i < len(first_hot) and first_hot[i] is not None
    ]
    if not hot:
        hot, peak_map = hot_channels_from_peaks(
            freqs, state.channel_snr_peak_db, thresh
        )
    lead_s = float(cfg.get("channel_active_lead_s", 0.0))
    _trail_cfg = cfg.get("channel_active_trail_s", None)
    trail_s = float(_trail_cfg) if _trail_cfg is not None else 0.0
    active_ranges = channel_active_sample_ranges(
        freqs,
        first_hot,
        last_hot,
        n_samples_total=int(n),
        sample_rate_hz=sample_rate,
        lead_s=lead_s,
        trail_s=trail_s,
    )
    hot_keys = {str(int(round(float(f)))) for f in hot}
    active_ranges = {k: v for k, v in active_ranges.items() if k in hot_keys}
    obj["snr_threshold_db"] = float(thresh)
    obj["channel_snr_peak_db"] = peak_map
    obj["hot_channel_freqs_hz"] = hot
    obj["channel_active_samples"] = active_ranges
    obj["trap"] = {
        "blocks": len(blocks),
        "duration_s": n / float(sample_rate),
        "snr_threshold_db": thresh,
        "hang_s": args.hang,
        "hang_tail_blocks_trimmed": n_trim,
        "hang_tail_trimmed_s": round(trimmed_s, 3),
        "hang_tail_trim_s": float(hang_tail_trim_s),
        "block_snrs_db": [round(b.snr_db, 2) for b in blocks],
        "hot_channel_freqs_hz": hot,
        "channel_snr_peak_db": peak_map,
        "channel_active_samples": active_ranges,
        "note": "PPS-gated 1 Hz monitor; ~0.35s gaps between blocks are expected on this firmware",
    }
    with open(side, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, default=str)
        f.write("\n")
    _log.info(
        "closed recording %s samples=%d blocks=%d dur=%.2fs iq_start=%.9f hot=%s ranges=%s",
        wav_path,
        n,
        len(blocks),
        n / float(sample_rate),
        gps_ns0 / 1e9,
        ",".join(f"{f/1e6:.3f}" for f in hot) or "-",
        {k: f"{v['start_s']:.2f}-{v['end_s']:.2f}s" for k, v in active_ranges.items()},
    )
    if not args.no_process:
        # Non-blocking so the monitor keeps listening.
        from gp_config import config_path

        script = os.path.join(_THIS_DIR, "process_recording.py")
        cmd = [sys.executable, script, "-f", wav_path, "--config", config_path()]
        env = os.environ.copy()
        env["GUARDPOLICE_CONFIG"] = config_path()
        subprocess.Popen(
            cmd,
            cwd=_THIS_DIR,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            env=env,
        )
        _log.info("spawned process_recording for %s", wav_path)
    return wav_path


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Continuous SNR-triggered Pluto GuardPolice receiver (PPS-gated)."
    )
    g = p.add_mutually_exclusive_group()
    g.add_argument("--freq-mhz", type=float)
    g.add_argument("--preset", choices=sorted(_DEFAULT_PRESETS_MHZ.keys()))
    p.add_argument(
        "--freqs-mhz",
        default=None,
        help="Comma-separated MHz list for multi-channel listen",
    )
    p.add_argument("--duration", type=float, default=None, help="Seconds per gated block (≤~0.65)")
    p.add_argument("--sample-rate", type=int, default=None)
    p.add_argument("--gain", type=float, default=None)
    p.add_argument(
        "--lead",
        type=float,
        default=None,
        help="t0_gps lead seconds (default: pluto.lead_s from config, else 3.0)",
    )
    p.add_argument("--snr-threshold", type=float, default=None)
    p.add_argument("--hang", type=float, default=0.8, help="Seconds SNR must stay low to close")
    p.add_argument(
        "--keep-hang-tail",
        action="store_true",
        help="Keep trailing hang-time static blocks in the WAV (default: trim them)",
    )
    p.add_argument(
        "--hang-tail-trim-s",
        type=float,
        default=None,
        help="Max seconds of trailing hang static to trim (config hang_tail_trim_s)",
    )
    p.add_argument("--preroll-blocks", type=int, default=2, help="Idle blocks kept as pre-roll")
    p.add_argument("--max-record-s", type=float, default=45.0, help="Force-close long recordings")
    p.add_argument("--host", default=None)
    p.add_argument("--port", type=int, default=None)
    p.add_argument("--serial-port", default=None)
    p.add_argument("--nmea-timeout", type=float, default=2.0)
    p.add_argument("--require-nmea", action="store_true")
    p.add_argument(
        "--sync-sdr-clock",
        action="store_true",
        help="Set SDR wall clock from host (also pluto.sync_sdr_clock in config)",
    )
    p.add_argument("--no-process", action="store_true")
    p.add_argument("--max-blocks", type=int, default=0, help="Stop after N monitor blocks (0=forever)")
    p.add_argument("--log-level", default="INFO", choices=("DEBUG", "INFO", "WARNING", "ERROR"))
    from gp_config import add_config_argument

    add_config_argument(p)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    configure_logging(console_level=getattr(logging, args.log_level))

    from gp_config import apply_config_arg, config_path

    cfg_path = apply_config_arg(args)
    cfg = _load_config(cfg_path)
    pcfg = _pluto_cfg(cfg)
    _log.info("using config %s", config_path())
    upload = cfg.get("upload") if isinstance(cfg.get("upload"), dict) else {}

    cli_freqs = None
    if args.freqs_mhz:
        cli_freqs = [float(x) for x in str(args.freqs_mhz).replace(";", ",").split(",") if x.strip()]
    freqs_mhz = resolve_freqs_mhz(
        cfg,
        cli_freq_mhz=args.freq_mhz,
        cli_freqs_mhz=cli_freqs,
        preset_mhz=float(_DEFAULT_PRESETS_MHZ[args.preset]) if args.preset else None,
    )
    sample_rate = int(args.sample_rate or pcfg.get("sample_rate_hz", 3_072_000))
    plan = build_channel_plan(cfg, freqs_mhz=freqs_mhz, sample_rate_hz=sample_rate)
    popts = process_opts_from_cfg(cfg)
    channel_hz = plan.primary_hz
    rx_lo_hz = plan.rx_lo_hz
    duration_s = float(args.duration or pcfg.get("monitor_duration_s", 0.55))
    duration_s = min(duration_s, 0.65)
    samples = int(round(sample_rate * duration_s))
    gain_db = float(args.gain if args.gain is not None else cfg.get("gain", pcfg.get("gain_db", 30)))
    snr_thresh = float(
        args.snr_threshold
        if args.snr_threshold is not None
        else cfg.get("snr_threshold_db", 12)
    )
    trim_hang_tail = bool(cfg.get("trim_hang_tail", True)) and not bool(args.keep_hang_tail)
    hang_tail_trim_s = float(
        args.hang_tail_trim_s
        if args.hang_tail_trim_s is not None
        else cfg.get("hang_tail_trim_s", 0.35)
    )
    host = args.host or pcfg.get("host") or "192.168.2.1"
    port = int(args.port or pcfg.get("port") or 5562)
    serial_port = args.serial_port or cfg.get("serial_port") or "/dev/ttyACM0"
    # Match pluto_wavetrap.py: CLI overrides config; config default is 3.0 (ICD ~1.5s
    # same-rate minimum; 2.0 was chronically tight for long 1 Hz monitor runs).
    lead_s = float(args.lead if args.lead is not None else pcfg.get("lead_s", 3.0))
    lead_s = max(1.5, lead_s)
    args.lead = lead_s  # sidecar / close_recording read args.lead

    if args.sync_sdr_clock or bool(pcfg.get("sync_sdr_clock", cfg.get("sync_sdr_clock", False))):
        sync_sdr_clock(host)

    sock = _zmq_req(host, port, rcv_ms=int(pcfg.get("rcv_timeout_ms", 60_000)))
    try:
        pong = ping_ctl(sock)
        _log.info("pluto_ctld ping ok host=%s:%s t_unix=%s", host, port, pong.get("t_unix"))
    except Exception as e:
        _log.error("pluto_ctld ping failed: %s", e)
        return 2

    ser = None
    try:
        ser = open_gps_serial(serial_port)
        _log.info("host GPS serial %s", serial_port)
    except Exception as e:
        if args.require_nmea:
            _log.error("GPS serial required: %s", e)
            return 2
        _log.warning("GPS serial unavailable (%s); wall-clock t0_gps", e)

    state = TrapState(preroll=deque(maxlen=max(1, int(args.preroll_blocks))))
    stop = {"flag": False}

    def _sig(_signum, _frame):
        stop["flag"] = True
        _log.info("stop requested")

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    _log.info(
        "monitor start channels=%s MHz LO=%.3f MHz fs=%d block=%.2fs gain=%.1f "
        "snr_thresh=%.1f dB lead=%.1fs",
        ",".join(f"{f/1e6:.3f}" for f in plan.freqs_hz),
        rx_lo_hz / 1e6,
        sample_rate,
        duration_s,
        gain_db,
        snr_thresh,
        lead_s,
    )
    _log.info(
        "architecture: 1 Hz PPS-gated blocks (no stream_start on this firmware); "
        "expect ~%.2fs IQ then ~%.2fs gap each second",
        duration_s,
        1.0 - duration_s,
    )

    blocks_done = 0
    try:
        while not stop["flag"]:
            # Schedule from wall clock for 1 Hz cadence. Peek NMEA only to tag
            # authenticity (do not retarget t0 from a lagged GNRMC — that can
            # schedule a past edge). PPS gating still makes sample 0 absolute.
            t0_gps = _next_t0(lead_s)
            t0_source = "wall_clock"
            if ser is not None:
                nmea = wait_gnrmc_unix(
                    ser, timeout_s=min(0.25, float(args.nmea_timeout)), require_fix=True
                )
                if nmea.get("unix_s") is not None:
                    skew = int(nmea["unix_s"]) - int(time.time())
                    if abs(skew) <= 1:
                        t0_source = "host_gnrmc"
                    else:
                        _log.debug("host NMEA/wall skew=%ds; keeping wall t0", skew)
                elif args.require_nmea:
                    _log.error("require-nmea set but no fix; waiting")
                    time.sleep(1.0)
                    continue

            if t0_gps - time.time() < 1.2:
                t0_gps = _next_t0(max(lead_s, 2.0))

            try:
                meta, iq = capture_iq(
                    sock,
                    freq_hz=int(round(rx_lo_hz)),
                    sample_rate_hz=sample_rate,
                    samples=samples,
                    t0_gps=t0_gps,
                    gain_db=gain_db,
                    require_gps=True,
                    tdd_sync=True,
                    node_id=upload.get("node_id"),
                    lat=upload.get("lat"),
                    lon=upload.get("lon"),
                    alt_m=upload.get("alt_m"),
                )
            except Exception as e:
                err_s = str(e)
                _log.error("capture failed: %s", e)
                # Arm-deadline / short-lead refusals: bump lead so the next schedule
                # is not the same tight race. Cap so a wedged radio cannot walk forever.
                if (
                    "further ahead" in err_s
                    or "window still open at the arm deadline" in err_s
                ) and lead_s < 6.0:
                    lead_s = min(6.0, lead_s + 1.0)
                    args.lead = lead_s
                    _log.warning("raising t0_gps lead to %.1fs after short-lead refusal", lead_s)
                time.sleep(0.5)
                continue

            cap0 = (meta.get("captures") or [{}])[0]
            gps_ns0 = cap0.get("gpsanchor:gps_ns0")
            if gps_ns0 is None:
                _log.error("missing gps_ns0; dropping block")
                continue
            gps_ns0 = int(gps_ns0)
            readback = cap0.get("core:frequency")
            if readback is not None:
                rx_lo_hz = float(readback)

            mixes = tuple(float(f) - float(rx_lo_hz) for f in plan.freqs_hz)
            snr, sig_db, noise_db, best_i, all_snrs = estimate_snr_db_multi(
                iq,
                sample_rate,
                mixes,
                channel_hz=plan.channel_lpf_hz,
                fft_size=popts.snr_fft_size,
                tail_only=popts.snr_tail_only,
            )
            block = Block(
                t0_gps=t0_gps,
                gps_ns0=gps_ns0,
                iq=iq,
                meta=meta,
                snr_db=float(snr),
                sig_db=float(sig_db),
                noise_db=float(noise_db),
                t0_source=t0_source,
                all_snrs_db=[float(x) for x in all_snrs],
            )
            blocks_done += 1
            hot = snr >= snr_thresh
            snr_by_ch = " ".join(
                f"{f/1e6:.3f}={s:.1f}" for f, s in zip(plan.freqs_hz, all_snrs)
            )
            _log.info(
                "block t0=%d snr=%.1f dB best=%.3fMHz [%s] (sig=%.1f noise=%.1f) mode=%s%s",
                t0_gps,
                snr,
                plan.freqs_hz[best_i] / 1e6,
                snr_by_ch,
                sig_db,
                noise_db,
                state.mode,
                " HOT" if hot else "",
            )

            if state.mode == "Idle":
                state.preroll.append(block)
                if hot:
                    state.mode = "Active"
                    state.active = list(state.preroll)
                    state.preroll.clear()
                    state.open_unix_s = int(time.time())
                    state.last_hot_mono = time.monotonic()
                    state.channel_snr_peak_db = merge_channel_snr_peaks(None, all_snrs)
                    _log.info(
                        "Active start (pre-roll %d blocks) open_unix=%s trigger=%.3fMHz",
                        len(state.active),
                        state.open_unix_s,
                        plan.freqs_hz[best_i] / 1e6,
                    )
            else:  # Active
                state.active.append(block)
                state.channel_snr_peak_db = merge_channel_snr_peaks(
                    state.channel_snr_peak_db, all_snrs
                )
                if hot:
                    state.last_hot_mono = time.monotonic()
                dur = sum(len(b.iq) for b in state.active) / 4.0 / float(sample_rate)
                hung = (time.monotonic() - state.last_hot_mono) >= float(args.hang)
                over = dur >= float(args.max_record_s)
                if hung or over:
                    reason = "max_record_s" if over else "hang"
                    _log.info("closing Active (%s) dur=%.2fs blocks=%d", reason, dur, len(state.active))
                    close_recording(
                        state,
                        cfg=cfg,
                        args=args,
                        rx_lo_hz=rx_lo_hz,
                        channel_hz=channel_hz,
                        sample_rate=sample_rate,
                        channel_freqs_hz=plan.freqs_hz,
                        snr_thresh=snr_thresh,
                        trim_hang_tail=trim_hang_tail,
                        hang_tail_trim_s=hang_tail_trim_s,
                    )
                    state.mode = "Idle"
                    state.active = []
                    state.open_unix_s = None
                    state.channel_snr_peak_db = []

            if args.max_blocks and blocks_done >= int(args.max_blocks):
                _log.info("max-blocks=%d reached", args.max_blocks)
                break
    finally:
        if state.mode == "Active" and state.active:
            _log.info("flushing Active recording on shutdown")
            close_recording(
                state,
                cfg=cfg,
                args=args,
                rx_lo_hz=rx_lo_hz,
                channel_hz=channel_hz,
                sample_rate=sample_rate,
                channel_freqs_hz=plan.freqs_hz,
                snr_thresh=snr_thresh,
                trim_hang_tail=trim_hang_tail,
                hang_tail_trim_s=hang_tail_trim_s,
            )
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        sock.close(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
