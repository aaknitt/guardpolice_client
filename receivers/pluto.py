# SPDX-License-Identifier: GPL-3.0
"""
Pluto / LibreSDR receiver: continuous GPS-timed stream SNR trap (iqwire / stream_start).

Run through ``guardpolice_client.py``.

Requires pluto_ctld with ``stream`` capability (v2.2.0+; ``xo_status`` needs v2.3.1+).

Host binds ZMQ PULL; radio connects and pushes iqwire blocks. Absolute UTC
seconds for PPS edges use host GNRMC with PPS-aware association (PPS first,
then RMC; wait briefly + adjacent-second resolve so N-1 lag does not mislabel
the edge). Status V / no RMC ⇒ no ``host0``, no ``iq_start_unix_exact``,
``mlat_timing_ok=false`` (still process/upload as single-site). Fresh A on a
later PPS re-binds ``host0`` without a radio epoch restart when RMC agrees with
radio-propagated time, or when radio has jumped ahead of RMC (host GNRMC is the
absolute naming authority). RMC that is ahead of radio is rejected so a stalled
catch-up loop cannot rename old edges with "now" RMC. Capture close snapshots IQ
and returns the stream loop to Idle before WAV/sidecar I/O runs on a background
thread.

Example::

  python3 guardpolice_client.py --preset enroute --sync-sdr-clock
  python3 guardpolice_client.py --freq-mhz 125.35 --bind 192.168.2.10 --pull-port 5563
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field, replace
from typing import Any, Callable

import numpy as np
import zmq

from gps_nmea import nmea_stats, open_gps_serial, peek_gnrmc_fix, peek_gnrmc_for_pps
from iqwire import (
    IqwBlock,
    PpsAnchor,
    gps_ns_from_pps_anchors,
    keep_rx2_only,
    parse_iqw_message,
    split_rx2,
)
from pluto_ctl import (
    _DEFAULT_PRESETS_MHZ,
    _pluto_cfg,
    _zmq_req,
    ci16_le_to_stereo_pcm16,
    ping_ctl,
    sync_sdr_clock,
    write_rx_sidecar,
)
from gp_channel_plan import (
    build_channel_plan,
    captures_dir,
    channel_active_sample_ranges,
    clamp_channel_activity,
    empty_channel_activity,
    hot_channels_from_peaks,
    merge_channel_snr_peaks,
    process_opts_from_cfg,
    resolve_freqs_mhz,
    update_channel_activity,
)
from gp_config import CLIENT_DIR, load_config
from gp_snr import estimate_snr_db_multi
from receivers import EXIT_RESTART

_log = logging.getLogger("guardpolice.receivers.pluto")

#: Aircraft transmissions are a few seconds; a stuck mic or interferer must not grow RAM
#: without bound (RX1+RX2 at 3 MS/s is ~25 MB per second held in memory).
DEFAULT_MAX_RECORD_S = 20.0
MAX_RECORD_S_CAP = 30.0
#: Config keys that move the channel plan (a new LO needs a restart; same LO applies live).
PLAN_KEYS = ("freqs_mhz", "tune_offset_hz", "rx_lo_mhz", "channel_lpf_hz")


def set_radio_gain(host: str, gain_db: float, *, timeout_ms: int = 3000) -> tuple[bool, str]:
    """Set the AD9361 manual RX gain on both inputs through the radio's IIO daemon.

    pluto_ctld has no gain op, but the gain is a plain attribute the stream does
    not hold, so it can change mid-stream. Refuses unless gain control is manual.
    """
    try:
        import iio
    except ImportError:
        return False, "pylibiio is not installed"
    got: list[float] = []
    try:
        ctx = iio.Context(f"ip:{host}")
        ctx.set_timeout(timeout_ms)
        phy = ctx.find_device("ad9361-phy")
        for name in ("voltage0", "voltage1"):
            ch = phy.find_channel(name, False)
            if ch is None:
                continue
            mode = ch.attrs["gain_control_mode"].value.strip()
            if mode != "manual":
                return False, f"{name} gain control is {mode}, not manual"
            ch.attrs["hardwaregain"].value = f"{gain_db:.0f}"
            got.append(float(ch.attrs["hardwaregain"].value.split()[0]))
    except Exception as e:
        return False, f"IIO: {e}"
    if not got or any(abs(g - gain_db) > 1.0 for g in got):
        return False, f"radio reads back {got} dB"
    return True, f"radio reads back {', '.join(f'{g:g}' for g in got)} dB"


def resolve_max_record_s(cli_value: float | None, cfg: dict[str, Any]) -> float:
    """CLI ``--max-record-s`` > config ``max_record_s`` > default, clamped to (0, cap]."""
    raw = cli_value if cli_value is not None else cfg.get("max_record_s", DEFAULT_MAX_RECORD_S)
    try:
        val = float(raw)
    except (TypeError, ValueError):
        _log.warning("invalid max_record_s %r; using %.0fs", raw, DEFAULT_MAX_RECORD_S)
        return DEFAULT_MAX_RECORD_S
    if not math.isfinite(val) or val <= 0.0:
        _log.warning("invalid max_record_s %r; using %.0fs", raw, DEFAULT_MAX_RECORD_S)
        return DEFAULT_MAX_RECORD_S
    if val > MAX_RECORD_S_CAP:
        _log.warning("max_record_s=%.1f exceeds cap; using %.0fs", val, MAX_RECORD_S_CAP)
        return MAX_RECORD_S_CAP
    return val

def _nominal_matches_rate(nominal: int | None, sample_rate_hz: int) -> bool:
    """True if xo_correct NOMINAL looks like sample_rate x {1,2,4} l_clk multiple."""
    if nominal is None or sample_rate_hz <= 0:
        return False
    for mult in (1, 2, 4):
        expect = int(sample_rate_hz) * mult
        tol = max(2000, expect // 100)  # 1% or 2 kHz
        if abs(int(nominal) - expect) <= tol:
            return True
    return False


def _xo_wait_failure_hints(state: str | None) -> list[str]:
    """Plain-English likely causes when wait_xo_locked_at_rate times out."""
    st = (state or "").upper()
    hints: list[str] = []
    if st.startswith("HOLDOVER") or st in ("INVALID", ""):
        hints.extend(
            [
                "xo_correct saw no live 1PPS (PPS_SEQ not advancing) — holdover, not a tune failure.",
                "Check GPS 1PPS is plugged into this SDR (MMCX or CN1) and that the module's PPS is strong enough for the LibreSDR Schmitt buffer (weak ~2.3 V / open R133 paths often never tick).",
                "Confirm PPS source matches the cable: set_pps_source.sh status  (mmcx vs cn1); try the other if needed.",
                "On the radio: watch  'devmem 0x7C460018 32'  once/sec — it must climb ~1/s before lock is possible.",
            ]
        )
    elif st == "PPS_GLITCH":
        hints.extend(
            [
                "PPS edges are present but xo_correct is rejecting deltas (often a sample-rate change still settling).",
                "Wait longer, or confirm sample rate stuck at the stream rate and /run/xo_state moves toward LOCKED.",
            ]
        )
    elif st == "CORRECTING":
        hints.append(
            "xo_correct is stepping xo_correction but did not finish within the timeout — retry or raise --xo-wait-s."
        )
    elif st == "LOCKED":
        hints.append(
            "xo reported LOCKED but not at the stream-rate nominal (still on boot rate?) — sample-rate write may have failed."
        )
    else:
        hints.append(
            "No usable xo_status — is xo_correct running? Check /var/log/xocorrect.log and S70xocorrect on the radio."
        )
    hints.append("Override only for RF smoke tests: --no-wait-xo (timing will be undisciplined).")
    return hints


def _stop_stale_stream(sock: zmq.Socket) -> None:
    """Best-effort stream_stop after a host crash left the radio streaming."""
    try:
        st = stream_stop(sock)
        state = ((st.get("stream") or {}) if isinstance(st, dict) else {}).get("state")
        _log.info("cleared leftover radio stream (state was %s)", state or "?")
    except Exception as e:
        _log.warning("stream_stop while preparing xo wait failed: %s", e)


def wait_xo_locked_at_rate(
    sock: zmq.Socket,
    sample_rate_hz: int,
    *,
    timeout_s: float = 90.0,
    poll_s: float = 2.0,
    on_poll: Callable[[dict[str, Any]], None] | None = None,
    abort: Callable[[], bool] | None = None,
) -> bool:
    """Set radio to ``sample_rate_hz`` via xo_status, wait until LOCKED at that rate.

    Continuous stream holds the AD9361 capture lock, so xo cannot finish a rate
    change mid-stream. Lock first, then ``stream_start``. ``on_poll`` gets each
    xo_status ``xo`` dict; ``abort`` returning True gives up early (returns False).
    """
    # Host power-loss often leaves pluto_ctld still streaming / arming with no PULL.
    _stop_stale_stream(sock)
    deadline = time.monotonic() + float(timeout_s)
    last_txt = ""
    last_state: str | None = None
    rate_set = False
    while time.monotonic() < deadline:
        if abort is not None and abort():
            return False
        try:
            # Always pass sample_rate_hz so a stale capturing lock is cleared and
            # the AD9361 sits at the stream rate while xo_correct re-derives.
            resp = xo_status(sock, sample_rate_hz=int(sample_rate_hz))
        except Exception as e:
            if last_txt != "rpc_err":
                _log.warning("xo_status RPC failed: %s", e)
                last_txt = "rpc_err"
            time.sleep(float(poll_s))
            continue
        if "error" in resp:
            err = str(resp.get("error") or "")
            if last_txt != err:
                _log.warning("xo_status error: %s", err)
                last_txt = err
            if "streaming" in err.lower():
                _stop_stale_stream(sock)
            time.sleep(float(poll_s))
            continue
        xo = resp.get("xo") if isinstance(resp.get("xo"), dict) else {}
        if on_poll is not None:
            on_poll(xo)
        if not rate_set:
            _log.info(
                "pre-stream sample rate on radio: %s",
                xo.get("sample_rate_hz"),
            )
            rate_set = True
        state = xo.get("state")
        last_state = str(state) if state else None
        nom = xo.get("nominal")
        nom_i = int(nom) if isinstance(nom, (int, float)) else None
        locked = bool(xo.get("locked"))
        txt = f"state={state or '?'} nominal={nom}"
        if txt != last_txt:
            _log.info(
                "xo_correct: %s (want LOCKED at ~%d x {1,2,4})",
                txt,
                sample_rate_hz,
            )
            last_txt = txt
        if locked and _nominal_matches_rate(nom_i, sample_rate_hz):
            _log.info("xo_correct LOCKED at stream rate (nominal=%s)", nom)
            return True
        time.sleep(float(poll_s))
    _log.error(
        "xo_correct did not LOCK at sample_rate=%d within %.0fs (last=%s)",
        sample_rate_hz,
        timeout_s,
        last_txt or "?",
    )
    for line in _xo_wait_failure_hints(last_state):
        _log.error("  hint: %s", line)
    return False


def local_bind_ip_for(peer_host: str, *, fallback: str = "192.168.2.10") -> str:
    """Host IPv4 the radio should connect back to (same L3 path as ``peer_host``)."""
    peer = str(peer_host).strip()
    if not peer:
        return fallback
    try:
        out = subprocess.check_output(
            ["ip", "-4", "route", "get", peer],
            text=True,
            timeout=2.0,
            stderr=subprocess.DEVNULL,
        )
        parts = out.split()
        if "src" in parts:
            src = parts[parts.index("src") + 1]
            if src and src != "0.0.0.0":
                return src
    except (OSError, subprocess.SubprocessError, IndexError, ValueError):
        pass
    # Same /24 guess for typical USB-gadget lab nets.
    try:
        a, b, c, _d = (int(x) for x in peer.split("."))
        return f"{a}.{b}.{c}.10"
    except ValueError:
        return fallback


@dataclass
class StreamTrap:
    mode: str = "Idle"
    # (block, best_snr_db, all_channel_snrs_db)
    preroll: deque[tuple[IqwBlock, float, list[float]]] = field(default_factory=deque)
    active_iq: bytearray = field(default_factory=bytearray)
    # RX2 ci16, kept sample-aligned with ``active_iq`` (empty when single-channel).
    active_iq_rx2: bytearray = field(default_factory=bytearray)
    active_blocks: int = 0
    iq_start_ns: int | None = None
    open_unix_s: int | None = None
    last_hot_mono: float = 0.0
    # Seconds of *received cold IQ* since last hot block (not wall-clock — stream
    # epoch gaps must not count as hang or we close after the first dropout).
    cold_iq_s: float = 0.0
    sample_rate: float = 0.0
    center_freq: float = 0.0
    last_meta: dict[str, Any] = field(default_factory=dict)
    last_epoch: int | None = None
    # Per-listen-freq peak SNR while Active (same order as plan.freqs_hz).
    channel_snr_peak_db: list[float] = field(default_factory=list)
    channel_first_hot_sample: list[int | None] = field(default_factory=list)
    channel_last_hot_sample: list[int] = field(default_factory=list)
    # Timing health for periodic INFO (live xo_correct state; PPS via epoch cadence).
    xo_locked: bool | None = None
    xo_state: str | None = None  # LOCKED / PPS_GLITCH / CORRECTING / …
    last_epoch_mono: float | None = None
    last_epoch_t0_ns: int | None = None
    host_gps_fix: str = "?"  # A / V / ? from host NMEA RMC
    host_gps_reason: str = "init"
    # Latest status-A GNRMC lat/lon plus GGA altitude. Cleared on void, or when
    # that RMC second stops advancing, so a lost or frozen fix cannot upload.
    host_gps_lat: float | None = None
    host_gps_lon: float | None = None
    host_gps_alt_m: float | None = None
    host_gps_pos_unix_s: int | None = None
    host_gps_pos_mono: float | None = None
    # Absolute UTC second of each stream epoch's opening PPS from *host* GNRMC.
    # Only set when a trusted (fresh status-A) fix is available — never from wall.
    epoch_host_unix_s: dict[int, int] = field(default_factory=dict)
    last_epoch_host_unix_s: int | None = None
    # Recent PPS edges (epoch sample 0 + mid-epoch iqwire PPS markers), host-named.
    pps_anchors: deque[PpsAnchor] = field(default_factory=lambda: deque(maxlen=64))
    rmc_skew: "RmcSkewStreak" = field(default_factory=lambda: RmcSkewStreak())
    last_marker_mono: float | None = None
    iq_time_source: str = "unset"
    # Sticky for the open Active capture: False ⇒ local WAV only, no MLAT upload.
    mlat_timing_ok: bool = False


def _host_sec_for_radio_pps(
    state: StreamTrap,
    *,
    epoch: int,
    radio_unix_s: int,
    epoch_t0_ns: int,
) -> int | None:
    """Map a radio-labeled PPS second onto the host-named second for that edge."""
    host0 = state.epoch_host_unix_s.get(int(epoch))
    if host0 is None:
        host0 = state.last_epoch_host_unix_s
    if host0 is None:
        return None
    radio0 = int(epoch_t0_ns) // 1_000_000_000
    return int(host0) + (int(radio_unix_s) - radio0)


def _clear_epoch_host_base(state: StreamTrap, epoch: int | None = None) -> None:
    """Drop trusted host0 for an epoch (GPS void/stale) so we cannot keep naming UTC."""
    if epoch is not None:
        state.epoch_host_unix_s.pop(int(epoch), None)
    state.last_epoch_host_unix_s = None


def _set_epoch_host0(
    state: StreamTrap,
    *,
    epoch: int,
    host_unix_s: int,
    radio_unix_s: int,
    epoch_t0_ns: int,
) -> None:
    """
    Bind host0 so mid-epoch markers stay consistent with this named PPS edge.

    host0 names sample-0 of the epoch; for a mid-epoch re-anchor at radio second R
    with host second H: host0 = H - (R - radio0).
    """
    radio0 = int(epoch_t0_ns) // 1_000_000_000
    host0 = int(host_unix_s) - (int(radio_unix_s) - radio0)
    state.epoch_host_unix_s[int(epoch)] = int(host0)
    state.last_epoch_host_unix_s = int(host0)


def _remember_pps_anchor(state: StreamTrap, anchor: PpsAnchor) -> None:
    # Drop duplicates (same epoch + sample index) from epoch-start + marker tick 0.
    if state.pps_anchors:
        last = state.pps_anchors[-1]
        if (
            int(last.epoch) == int(anchor.epoch)
            and int(last.sample_index) == int(anchor.sample_index)
        ):
            state.pps_anchors[-1] = anchor
            return
    state.pps_anchors.append(anchor)


# Consecutive live PPS edges that must show the same RMC-vs-count offset before the
# count is moved. One bad sentence can then never move it, and a real offset in
# either direction is corrected within a few seconds.
_RMC_CONFIRM_EDGES = 3
# No new RMC for this long: stop naming seconds from the radio count alone.
_RMC_LOST_S = 10.0
# A block that had to be waited for was not sitting in the queue.
_LIVE_RECV_WAIT_S = 0.02


@dataclass
class RmcSkewStreak:
    """Consecutive live PPS edges on which RMC differed from the count by ``skew``."""

    skew: int = 0
    count: int = 0

    def reset(self) -> None:
        self.skew = 0
        self.count = 0


def pps_edge_is_live(*, recv_wait_s: float, since_last_marker_s: float | None) -> bool:
    """
    True when a PPS marker is being processed as it happens.

    While the loop works through queued blocks, RMC says "now" but the edges are
    old, so RMC cannot be compared with them (Dec 5 lab-pluto-02).
    """
    return (
        recv_wait_s >= _LIVE_RECV_WAIT_S
        and since_last_marker_s is not None
        and 0.7 <= since_last_marker_s <= 1.3
    )


def coerce_pps_host_second(
    *,
    rmc_host_s: int | None,
    radio_propagated_s: int | None,
    streak: RmcSkewStreak,
    live: bool,
) -> tuple[int | None, str, bool]:
    """
    Choose the UTC second for a radio PPS edge.

    Returns ``(host_s, reason, rebind_host0)``. Pass ``rmc_host_s=None`` when the
    newest RMC is stale.

    The radio's PPS count is kept unless RMC disagrees by the same number of
    seconds on ``_RMC_CONFIRM_EDGES`` consecutive live edges; then RMC wins,
    whichever direction the count is off.
    """
    if radio_propagated_s is None:
        streak.reset()
        if rmc_host_s is None:
            return None, "no_host_sec", False
        return int(rmc_host_s), "rmc_bind_host0", True
    radio = int(radio_propagated_s)
    if rmc_host_s is None:
        streak.reset()
        return radio, "radio_propagate", False
    rmc = int(rmc_host_s)
    skew = rmc - radio
    if skew == 0:
        streak.reset()
        return rmc, "rmc_agrees_radio", True
    if not live:
        streak.reset()
        return radio, f"rmc_hold_catchup(rmc={rmc},radio={radio})", False
    streak.count = streak.count + 1 if skew == streak.skew else 1
    streak.skew = skew
    if streak.count < _RMC_CONFIRM_EDGES:
        return (
            radio,
            f"rmc_hold_unconfirmed(rmc={rmc},radio={radio},{streak.count}/{_RMC_CONFIRM_EDGES})",
            False,
        )
    streak.reset()
    return rmc, f"rmc_rebind_confirmed(rmc={rmc},radio={radio})", True


def _apply_confirmed_rebind(state: StreamTrap, *, epoch: int, skew: int) -> None:
    """Rename the edges that confirmed the offset; distrust a capture already open."""
    left = _RMC_CONFIRM_EDGES - 1
    for i in range(len(state.pps_anchors) - 1, -1, -1):
        if left <= 0:
            break
        a = state.pps_anchors[i]
        if int(a.epoch) == int(epoch):
            state.pps_anchors[i] = replace(a, host_unix_s=int(a.host_unix_s) + int(skew))
            left -= 1
    if state.mode == "Active" and state.mlat_timing_ok:
        state.mlat_timing_ok = False
        state.iq_time_source = "untrusted_pps_rebind"
        _log.warning("PPS second corrected during Active — capture marked mlat_timing_ok=false")


_pending_close_lock = threading.Lock()
_pending_close_threads: list[threading.Thread] = []


def _track_close_thread(thread: threading.Thread) -> None:
    with _pending_close_lock:
        alive = [t for t in _pending_close_threads if t.is_alive()]
        alive.append(thread)
        _pending_close_threads[:] = alive


def join_pending_closes(*, timeout_s: float | None = 120.0) -> None:
    """Wait for background capture writers (shutdown / tests)."""
    with _pending_close_lock:
        threads = list(_pending_close_threads)
    for t in threads:
        t.join(timeout=timeout_s)


@dataclass(frozen=True)
class _CaptureSnapshot:
    """Immutable Active-capture payload for background WAV/sidecar write."""

    iq: bytes
    iq_rx2: bytes | None
    sample_rate: int
    active_blocks: int
    iq_start_ns: int | None
    open_unix_s: int | None
    mlat_timing_ok: bool
    iq_time_source: str
    channel_snr_peak_db: list[float]
    channel_first_hot_sample: list[int | None]
    channel_last_hot_sample: list[int]
    host_gps_status: str
    host_gps_reason: str
    host_gps_lat: float | None
    host_gps_lon: float | None
    host_gps_alt_m: float | None
    last_meta: dict[str, Any]
    hang_s: float
    trimmed_s: float


def _reset_active_capture(state: StreamTrap) -> None:
    state.mode = "Idle"
    state.active_iq = bytearray()
    state.active_iq_rx2 = bytearray()
    state.active_blocks = 0
    state.cold_iq_s = 0.0
    state.iq_start_ns = None
    state.open_unix_s = None
    state.mlat_timing_ok = False
    state.iq_time_source = "unset"
    state.channel_snr_peak_db = []
    state.channel_first_hot_sample = []
    state.channel_last_hot_sample = []


def _snapshot_active_capture(
    state: StreamTrap,
    *,
    sample_rate: int,
    hang_s: float,
    trimmed_s: float,
) -> _CaptureSnapshot | None:
    if not state.active_iq:
        return None
    iq_rx2: bytes | None = None
    if state.active_iq_rx2:
        if len(state.active_iq_rx2) == len(state.active_iq):
            iq_rx2 = bytes(state.active_iq_rx2)
        else:
            _log.warning(
                "RX2 length %d != RX1 %d (channel count changed mid-capture?) — dropping RX2",
                len(state.active_iq_rx2),
                len(state.active_iq),
            )
    return _CaptureSnapshot(
        iq=bytes(state.active_iq),
        iq_rx2=iq_rx2,
        sample_rate=int(sample_rate),
        active_blocks=int(state.active_blocks),
        iq_start_ns=int(state.iq_start_ns) if state.iq_start_ns is not None else None,
        open_unix_s=int(state.open_unix_s) if state.open_unix_s is not None else None,
        mlat_timing_ok=bool(state.mlat_timing_ok),
        iq_time_source=str(state.iq_time_source or "unset"),
        channel_snr_peak_db=list(state.channel_snr_peak_db),
        channel_first_hot_sample=list(state.channel_first_hot_sample),
        channel_last_hot_sample=list(state.channel_last_hot_sample),
        host_gps_status=str(state.host_gps_fix),
        host_gps_reason=str(state.host_gps_reason),
        host_gps_lat=state.host_gps_lat,
        host_gps_lon=state.host_gps_lon,
        host_gps_alt_m=state.host_gps_alt_m,
        last_meta=dict(state.last_meta or {}),
        hang_s=float(hang_s),
        trimmed_s=float(trimmed_s),
    )


# RMC is 1 Hz. Re-reading the same second this long means the port went quiet
# (sticky buffer) or the receiver stopped producing fixes.
_GPS_POS_STALE_S = 2.5


def _clear_gps_position(state: StreamTrap) -> None:
    state.host_gps_lat = None
    state.host_gps_lon = None
    state.host_gps_alt_m = None
    state.host_gps_pos_unix_s = None
    state.host_gps_pos_mono = None


def _note_gps_position(state: StreamTrap, fix: dict[str, Any] | None) -> None:
    """Keep receiver lat/lon/alt from a live fix; drop them when the fix is gone."""
    if not fix:
        return
    status = str(fix.get("status") or "?")
    if status == "V":
        _clear_gps_position(state)
        return
    lat, lon = fix.get("lat"), fix.get("lon")
    unix_s = fix.get("nmea_unix_s", fix.get("unix_s"))
    if status != "A" or lat is None or lon is None or unix_s is None:
        return
    now = time.monotonic()
    sec = int(unix_s)
    if state.host_gps_pos_unix_s is not None and sec == int(state.host_gps_pos_unix_s):
        age = now - float(state.host_gps_pos_mono or now)
        if age > _GPS_POS_STALE_S:
            if state.host_gps_lat is not None:
                _log.warning(
                    "GNRMC position stale (second %s unchanged for %.1fs) — dropping lat/lon/alt",
                    sec,
                    age,
                )
            state.host_gps_lat = None
            state.host_gps_lon = None
            state.host_gps_alt_m = None
            return
    else:
        state.host_gps_pos_unix_s = sec
        state.host_gps_pos_mono = now
    state.host_gps_lat = float(lat)
    state.host_gps_lon = float(lon)
    alt = fix.get("alt_m")
    state.host_gps_alt_m = float(alt) if alt is not None else None


def _invalidate_timing(state: StreamTrap, *, epoch: int, reason: str) -> None:
    """GPS not trusted: clear host0 / anchors for naming; demote open Active for MLAT."""
    _clear_epoch_host_base(state, epoch)
    state.host_gps_reason = reason
    state.rmc_skew.reset()
    _log.warning("GPS timing dropped (%s) — no UTC second until RMC is valid again", reason)
    if state.mode == "Active" and state.mlat_timing_ok:
        state.mlat_timing_ok = False
        state.iq_time_source = f"untrusted_{reason}"
        _log.warning(
            "GPS timing lost (%s) during Active — capture marked mlat_timing_ok=false",
            reason,
        )


def ctl_json(sock: zmq.Socket, obj: dict[str, Any]) -> dict[str, Any]:
    sock.send_string(json.dumps(obj))
    return json.loads(sock.recv_string())


def xo_status(
    sock: zmq.Socket, *, sample_rate_hz: int | None = None
) -> dict[str, Any]:
    """Poll / prepare xo_correct via pluto_ctld (no SSH)."""
    body: dict[str, Any] = {"op": "xo_status"}
    if sample_rate_hz is not None:
        body["sample_rate_hz"] = int(sample_rate_hz)
    return ctl_json(sock, body)


def stream_start(
    sock: zmq.Socket,
    *,
    connect: str,
    freq_hz: int,
    sample_rate_hz: int,
    gain_db: float,
    block_ms: int,
    blocks: int,
    channels: int = 1,
    rx_port: int = 1,
) -> dict[str, Any]:
    req: dict[str, Any] = {
        "op": "stream_start",
        "connect": connect,
        "freq_hz": int(freq_hz),
        "sample_rate_hz": int(sample_rate_hz),
        "gain_db": float(gain_db),
        "channels": int(channels),
        "block_ms": int(block_ms),
        "blocks": int(blocks),
    }
    if int(rx_port) != 1:
        req["rx_port"] = int(rx_port)
    return ctl_json(sock, req)


def _stream_start_rejects_rx2(err: str) -> bool:
    """pluto_ctld errors that mean "this radio cannot do channels=2" (fall back to RX1 only)."""
    e = err.lower()
    return "2r2t" in e or "rx2" in e or "channels" in e


def stream_stop(sock: zmq.Socket) -> dict[str, Any]:
    return ctl_json(sock, {"op": "stream_stop"})


def _trim_stream_hang_tail(
    state: StreamTrap,
    sample_rate: int,
    *,
    enabled: bool,
    max_trim_s: float,
) -> float:
    """
    Drop trailing cold IQ that was only kept to satisfy hang detection.

    Trims ``min(cold_iq_s, max_trim_s)`` so hang can stay long for end detection
    without cutting deep into the call. Returns seconds trimmed.
    """
    if not enabled:
        return 0.0
    cap = float(max_trim_s)
    if cap <= 0.0 or sample_rate <= 0:
        return 0.0
    trim_s = min(float(state.cold_iq_s), cap)
    if trim_s <= 0.0:
        return 0.0
    nbytes = int(trim_s * float(sample_rate) * 4.0)
    nbytes -= nbytes % 4
    # Keep a tiny pad so we never wipe a short capture entirely.
    min_keep = max(4, int(0.05 * float(sample_rate)) * 4)
    max_trim = max(0, len(state.active_iq) - min_keep)
    nbytes = min(nbytes, max_trim)
    if nbytes <= 0:
        return 0.0
    del state.active_iq[-nbytes:]
    if state.active_iq_rx2:
        del state.active_iq_rx2[len(state.active_iq) :]
    return float(nbytes) / (4.0 * float(sample_rate))


def _write_capture_from_snapshot(
    snap: _CaptureSnapshot,
    *,
    cfg: dict[str, Any],
    cfg_path: str,
    args: argparse.Namespace,
    rx_lo_hz: float,
    channel_hz: float,
    snr_thresh: float,
    channel_freqs_hz: list[float] | tuple[float, ...] | None,
    hang_tail_trim_s: float,
    channel_active_lead_s: float,
    channel_active_trail_s: float | None,
    interferometer: dict[str, Any] | None = None,
) -> str | None:
    """Disk + process spawn for one capture (safe off the stream thread)."""
    sample_rate = int(snap.sample_rate)
    if sample_rate <= 0 or not snap.iq:
        return None
    open_unix = int(snap.open_unix_s or time.time())
    timing_ok = bool(snap.mlat_timing_ok) and snap.iq_start_ns is not None
    t0_gps = (
        int(snap.iq_start_ns // 1_000_000_000) if timing_ok else int(open_unix)
    )
    gps_ns0 = int(snap.iq_start_ns) if timing_ok else None
    out_dir = captures_dir(cfg)
    wav_path = os.path.join(out_dir, f"{open_unix}_{t0_gps}.wav")
    n = ci16_le_to_stereo_pcm16(snap.iq, sample_rate, wav_path)
    rx2_path: str | None = None
    if snap.iq_rx2:
        rx2_path = os.path.splitext(wav_path)[0] + "_rx2.wav"
        ci16_le_to_stereo_pcm16(snap.iq_rx2, sample_rate, rx2_path)
    iq_src = str(
        snap.iq_time_source or ("host_gnrmc_pps" if timing_ok else "untrusted")
    )
    pluto_meta = {
        "global": {
            "core:sample_rate": float(sample_rate),
            "timing:health": {
                "pps_present": True,
                "degraded": not timing_ok,
                "host_gps_status": snap.host_gps_status,
                "host_gps_reason": snap.host_gps_reason,
            },
        },
        "captures": [
            {
                "gpsanchor:gps_ns0": gps_ns0,
                "gpsanchor:method": iq_src,
                "gpsanchor:second_source": "host_gnrmc" if timing_ok else "none",
                "gpsanchor:coarse_skew_s": 0,
                "core:frequency": float(rx_lo_hz),
            }
        ],
    }
    write_rx_sidecar(
        wav_path,
        rx_lo_hz=rx_lo_hz,
        channel_freq_hz=channel_hz,
        sample_rate_hz=sample_rate,
        open_unix_s=open_unix,
        t0_gps=t0_gps,
        gps_ns0=gps_ns0,
        t0_source=iq_src,
        iq_time_source=iq_src,
        pluto_meta=pluto_meta,
        schedule={
            "source": "stream",
            "blocks": snap.active_blocks,
            "snr_threshold_db": snr_thresh,
        },
        channel_freqs_hz=channel_freqs_hz,
        mlat_timing_ok=timing_ok,
    )
    side = os.path.splitext(wav_path)[0] + "_rx.json"
    with open(side, encoding="utf-8") as f:
        obj = json.load(f)
    freqs = list(channel_freqs_hz) if channel_freqs_hz else [float(channel_hz)]
    first_hot = list(snap.channel_first_hot_sample)
    last_hot = list(snap.channel_last_hot_sample)
    n_samps = int(n)
    clamp_channel_activity(first_hot, last_hot, n_samps)
    _, peak_map = hot_channels_from_peaks(freqs, snap.channel_snr_peak_db, snr_thresh)
    hot = [
        float(f)
        for i, f in enumerate(freqs)
        if i < len(first_hot) and first_hot[i] is not None
    ]
    if not hot:
        hot, peak_map = hot_channels_from_peaks(
            freqs, snap.channel_snr_peak_db, snr_thresh
        )
    trail = (
        float(channel_active_trail_s)
        if channel_active_trail_s is not None
        else 0.0
    )
    active_ranges = channel_active_sample_ranges(
        freqs,
        first_hot,
        last_hot,
        n_samples_total=n_samps,
        sample_rate_hz=sample_rate,
        lead_s=float(channel_active_lead_s),
        trail_s=trail,
    )
    hot_keys = {str(int(round(float(f)))) for f in hot}
    active_ranges = {k: v for k, v in active_ranges.items() if k in hot_keys}
    obj["snr_threshold_db"] = float(snr_thresh)
    obj["channel_snr_peak_db"] = peak_map
    obj["hot_channel_freqs_hz"] = hot
    obj["channel_active_samples"] = active_ranges
    obj["trap"] = {
        "mode": "stream",
        "blocks": snap.active_blocks,
        "duration_s": n / float(sample_rate),
        "snr_threshold_db": snr_thresh,
        "hang_s": snap.hang_s,
        "hang_tail_trimmed_s": round(snap.trimmed_s, 3),
        "hang_tail_trim_s": float(hang_tail_trim_s),
        "stream_status_tail": snap.last_meta,
        "hot_channel_freqs_hz": hot,
        "channel_snr_peak_db": peak_map,
        "channel_active_samples": active_ranges,
    }
    obj["mlat_timing_ok"] = bool(timing_ok)
    obj["rx_port"] = int(getattr(args, "rx_port", None) or 1)
    if rx2_path is not None:
        obj["iq_channels"] = 2
        obj["iq_rx2_wav"] = os.path.basename(rx2_path)
        if interferometer:
            obj["interferometer"] = dict(interferometer)
    obj["host_gps_status"] = snap.host_gps_status
    obj["host_gps_reason"] = snap.host_gps_reason
    if (
        snap.host_gps_lat is not None
        and snap.host_gps_lon is not None
        and snap.host_gps_alt_m is not None
    ):
        obj["lat"] = float(snap.host_gps_lat)
        obj["lon"] = float(snap.host_gps_lon)
        obj["alt_m"] = float(snap.host_gps_alt_m)
    else:
        _log.warning(
            "no live GNRMC lat/lon and GGA altitude at close — "
            "upload will not send a receiver position"
        )
    with open(side, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, default=str)
        f.write("\n")
    _log.info(
        "closed %s samples=%d blocks=%d dur=%.2fs iq_start=%s mlat_ok=%s "
        "pos=%s hot=%s ranges=%s",
        wav_path,
        n,
        snap.active_blocks,
        n / float(sample_rate),
        f"{snap.iq_start_ns / 1e9:.9f}" if snap.iq_start_ns is not None else "none",
        timing_ok,
        (
            f"{snap.host_gps_lat:.5f},{snap.host_gps_lon:.5f},{snap.host_gps_alt_m:.1f}m"
            if (
                snap.host_gps_lat is not None
                and snap.host_gps_lon is not None
                and snap.host_gps_alt_m is not None
            )
            else "none"
        ),
        ",".join(f"{f/1e6:.3f}" for f in hot) or "-",
        {k: f"{v['start_s']:.2f}-{v['end_s']:.2f}s" for k, v in active_ranges.items()},
    )
    if not timing_ok:
        _log.warning(
            "mlat_timing_ok=false (%s / %s) — uploading as single-site (no MLAT pair)",
            snap.iq_time_source,
            snap.host_gps_reason,
        )
    if not args.no_process:
        from process_queue import max_concurrent_from_cfg, spawn_process_recording

        script = os.path.join(CLIENT_DIR, "lib", "process_recording.py")
        cmd = [sys.executable, script, "-f", wav_path, "--config", cfg_path]
        env = os.environ.copy()
        env["GUARDPOLICE_CONFIG"] = cfg_path
        # Read again on purpose: process_max_concurrent may be edited while running and applies
        # to the next recording. The job itself reads its settings when it starts.
        try:
            cfg_lim = load_config(cfg_path)
        except (OSError, ValueError):
            cfg_lim = cfg
        spawn_process_recording(
            cmd,
            cwd=CLIENT_DIR,
            env=env,
            max_concurrent=max_concurrent_from_cfg(cfg_lim),
        )
    return wav_path


def close_recording(
    state: StreamTrap,
    *,
    cfg: dict[str, Any],
    cfg_path: str,
    args: argparse.Namespace,
    rx_lo_hz: float,
    channel_hz: float,
    snr_thresh: float,
    channel_freqs_hz: list[float] | tuple[float, ...] | None = None,
    trim_hang_tail: bool = True,
    hang_tail_trim_s: float = 0.35,
    channel_active_lead_s: float = 0.0,
    channel_active_trail_s: float | None = None,
    sync: bool = False,
    interferometer: dict[str, Any] | None = None,
) -> str | None:
    """
    End an Active capture.

    Snapshots IQ + timing, resets the trap to Idle immediately, then writes the
    WAV/sidecar (and spawns ``process_recording``) either inline (``sync=True``,
    shutdown) or on a daemon thread so the iqwire loop never stalls on disk I/O.
    """
    if not state.active_iq:
        return None
    sample_rate = int(round(state.sample_rate or args.sample_rate))
    trimmed_s = _trim_stream_hang_tail(
        state,
        sample_rate,
        enabled=trim_hang_tail,
        max_trim_s=hang_tail_trim_s,
    )
    if trimmed_s > 0:
        _log.info(
            "trimmed %.2fs hang-tail static from recording (cap=%.2fs)",
            trimmed_s,
            hang_tail_trim_s,
        )
    snap = _snapshot_active_capture(
        state,
        sample_rate=sample_rate,
        hang_s=float(args.hang),
        trimmed_s=trimmed_s,
    )
    _reset_active_capture(state)
    if snap is None:
        return None

    write_kwargs = dict(
        cfg=cfg,
        cfg_path=cfg_path,
        args=args,
        rx_lo_hz=rx_lo_hz,
        channel_hz=channel_hz,
        snr_thresh=snr_thresh,
        channel_freqs_hz=channel_freqs_hz,
        hang_tail_trim_s=hang_tail_trim_s,
        channel_active_lead_s=channel_active_lead_s,
        channel_active_trail_s=channel_active_trail_s,
        interferometer=interferometer,
    )
    if sync:
        return _write_capture_from_snapshot(snap, **write_kwargs)

    _log.info(
        "queued capture write iq_bytes=%d blocks=%d iq_start=%s (async; stream Idle)",
        len(snap.iq),
        snap.active_blocks,
        f"{snap.iq_start_ns / 1e9:.9f}" if snap.iq_start_ns is not None else "none",
    )

    def _worker() -> None:
        try:
            _write_capture_from_snapshot(snap, **write_kwargs)
        except Exception:
            _log.exception("async capture write failed")

    thread = threading.Thread(
        target=_worker,
        name="gp-close-recording",
        daemon=True,
    )
    _track_close_thread(thread)
    thread.start()
    return None



def add_arguments(p: argparse.ArgumentParser) -> None:
    g = p.add_mutually_exclusive_group()
    g.add_argument("--freq-mhz", type=float)
    g.add_argument("--preset", choices=sorted(_DEFAULT_PRESETS_MHZ.keys()))
    p.add_argument(
        "--freqs-mhz",
        default=None,
        help="Comma-separated MHz list for multi-channel (overrides --freq-mhz/preset/config freq)",
    )
    p.add_argument("--sample-rate", type=int, default=None)
    p.add_argument("--gain", type=float, default=None)
    p.add_argument(
        "--rx-port",
        type=int,
        choices=(1, 2),
        default=None,
        help="single-channel input to record: 1 or 2 (default pluto.rx_port, else 1); "
        "2 asks a 2R2T radio for RX2 only when firmware supports rx_port",
    )
    p.add_argument("--block-ms", type=int, default=100)
    p.add_argument("--blocks", type=int, default=8, help="kernel DMA blocks queued")
    p.add_argument("--snr-threshold", type=float, default=None)
    p.add_argument(
        "--hang",
        type=float,
        default=1.0,
        help="Close after this many seconds of cold IQ (sample time, not wall clock)",
    )
    p.add_argument(
        "--preroll-sec",
        type=float,
        default=0.0,
        help="IQ kept before trigger (0 = start at trigger; preroll is mostly static)",
    )
    p.add_argument(
        "--max-record-s",
        type=float,
        default=None,
        help=(
            f"Close a recording after this many seconds (config max_record_s, default "
            f"{DEFAULT_MAX_RECORD_S:g}; capped at {MAX_RECORD_S_CAP:g})"
        ),
    )
    p.add_argument(
        "--keep-hang-tail",
        action="store_true",
        help="Keep trailing hang-time static in the WAV (default: trim it)",
    )
    p.add_argument(
        "--hang-tail-trim-s",
        type=float,
        default=None,
        help="Max seconds of trailing hang static to trim (config hang_tail_trim_s)",
    )
    p.add_argument("--host", default=None, help="pluto_ctld host")
    p.add_argument(
        "--port",
        type=int,
        default=None,
        help="pluto_ctld control port (default: pluto.ctl_port / pluto.port, else 5562)",
    )
    p.add_argument(
        "--bind",
        default=None,
        help=(
            "Host IP the radio connects to (config pluto.bind, else auto from "
            "route to pluto.host, else 192.168.2.10)"
        ),
    )
    p.add_argument(
        "--pull-port",
        type=int,
        default=None,
        help="ZMQ PULL port for IQ (config pluto.pull_port, default 5563)",
    )
    p.add_argument(
        "--sync-sdr-clock",
        action="store_true",
        help="Set SDR wall clock from host (also pluto.sync_sdr_clock in config)",
    )
    p.add_argument("--no-process", action="store_true")
    p.add_argument("--max-seconds", type=float, default=0.0, help="Stop after N seconds (0=forever)")
    p.add_argument(
        "--iq-silence-s",
        type=float,
        default=None,
        help=(
            "Exit if no iqwire block arrives for this many seconds "
            "(default: pluto.iq_silence_s, else 5). Detects unplug/stall."
        ),
    )
    p.add_argument(
        "--no-wait-xo",
        action="store_true",
        help="Do not wait for xo_correct LOCKED at stream rate before stream_start",
    )
    p.add_argument(
        "--xo-wait-s",
        type=float,
        default=None,
        help="Seconds to wait for xo LOCKED before stream_start (default 90; config pluto.xo_wait_s)",
    )
    p.add_argument(
        "--monitor-port",
        type=int,
        default=None,
        help=(
            "Web monitor port: status, config editor and spectrum (config monitor.port, "
            "default 8780; 0 disables). Spectra only use CPU while a browser shows them"
        ),
    )


def run(args: argparse.Namespace, ctx: dict[str, Any]) -> int:
    from gp_config import (
        gps_serial_port,
        interferometer_section,
        pluto_ctl_port,
        pluto_gain_db,
        pluto_rx_channels,
        pluto_rx_port,
    )

    cfg = ctx["cfg"]
    cfg_path = ctx["config_path"]
    pcfg = _pluto_cfg(cfg)
    _log.info("using config %s", cfg_path)

    rx_tap = None
    if args.monitor_port is None or args.monitor_port > 0:
        from rx_monitor import start_passive

        rx_tap = start_passive(cfg, cfg_path, port=args.monitor_port)
    ctx["tap"] = rx_tap

    def _phase(pid: str, state: str, detail: str = "") -> None:
        if rx_tap is not None:
            rx_tap.board.phase(pid, state, detail)

    def _restart_requested() -> bool:
        return rx_tap is not None and rx_tap.restart.is_set()

    _phase("config", "running", cfg_path)
    cli_max_record_s = args.max_record_s
    args.max_record_s = resolve_max_record_s(args.max_record_s, cfg)
    _log.info("max_record_s=%.1f", args.max_record_s)
    rx_channels = pluto_rx_channels(pcfg)
    try:
        rx_port = int(args.rx_port) if args.rx_port is not None else pluto_rx_port(pcfg)
    except ValueError as e:
        _log.error("%s", e)
        return 2
    if rx_channels == 2 and rx_port != 1:
        _log.warning("rx_port=%d ignored with rx_channels=2 (RX1 stays the reference)", rx_port)
        rx_port = 1
    args.rx_port = rx_port
    if rx_port == 2:
        _log.info(
            "recording RX2 only; rx_delay was calibrated on RX1's path, so recalibrate if RX2's cable differs"
        )
    interferometer = interferometer_section(cfg) if rx_channels == 2 else None
    if rx_channels == 2 and interferometer is None:
        _log.warning(
            "pluto.rx_channels=2 but no valid interferometer block (spacing_m, baseline_azimuth_deg) — "
            "RX2 will be recorded locally but the server cannot use it for bearings"
        )

    cli_freqs = None
    if args.freqs_mhz:
        cli_freqs = [float(x) for x in str(args.freqs_mhz).replace(";", ",").split(",") if x.strip()]
    freqs_mhz = resolve_freqs_mhz(
        cfg,
        cli_freq_mhz=args.freq_mhz,
        cli_freqs_mhz=cli_freqs,
        preset_mhz=float(_DEFAULT_PRESETS_MHZ[args.preset]) if args.preset else None,
    )
    # Prefer pluto.sample_rate_hz (what operators edit). stream_sample_rate_hz is
    # only a stream-specific override when both differ on purpose.
    sample_rate = int(
        args.sample_rate
        or pcfg.get("sample_rate_hz")
        or pcfg.get("stream_sample_rate_hz", 2_048_000)
    )
    plan = build_channel_plan(cfg, freqs_mhz=freqs_mhz, sample_rate_hz=sample_rate)
    popts = process_opts_from_cfg(cfg)
    channel_hz = plan.primary_hz
    rx_lo_hz = plan.rx_lo_hz
    # CLI --gain overrides; else pluto.gain_db (legacy top-level gain as fallback).
    gain_db = float(
        args.gain if args.gain is not None else pluto_gain_db(cfg, pcfg, default=30.0)
    )
    snr_thresh = float(
        args.snr_threshold if args.snr_threshold is not None else cfg.get("snr_threshold_db", 12)
    )
    trim_hang_tail = bool(cfg.get("trim_hang_tail", True)) and not bool(args.keep_hang_tail)
    hang_tail_trim_s = float(
        args.hang_tail_trim_s
        if args.hang_tail_trim_s is not None
        else cfg.get("hang_tail_trim_s", 0.35)
    )
    channel_active_lead_s = float(cfg.get("channel_active_lead_s", 0.0))
    _trail_cfg = cfg.get("channel_active_trail_s", None)
    channel_active_trail_s = float(_trail_cfg) if _trail_cfg is not None else 0.0
    _log.info(
        "channel plan: LO=%.6f MHz channels=%s MHz trim_hang_tail=%s cap=%.2fs "
        "active_lead=%.3fs active_trail=%s",
        rx_lo_hz / 1e6,
        ",".join(f"{f/1e6:.3f}" for f in plan.freqs_hz),
        trim_hang_tail,
        hang_tail_trim_s,
        channel_active_lead_s,
        f"{channel_active_trail_s:.3f}s"
        if channel_active_trail_s is not None
        else "auto",
    )
    host = args.host or pcfg.get("host") or "192.168.2.1"
    bind_ip = (
        args.bind
        or pcfg.get("bind")
        or local_bind_ip_for(str(host))
    )
    pull_port = int(
        args.pull_port
        if args.pull_port is not None
        else pcfg.get("pull_port", 5563)
    )
    ctl_port = int(args.port if args.port is not None else pluto_ctl_port(pcfg))
    connect = f"tcp://{bind_ip}:{pull_port}"
    _log.info("ctl host=%s:%d IQ PULL bind=%s:%d", host, ctl_port, bind_ip, pull_port)
    _phase(
        "config",
        "ok",
        f"{os.path.basename(cfg_path)}: {', '.join(f'{f/1e6:.3f}' for f in plan.freqs_hz)} MHz, "
        f"LO {rx_lo_hz/1e6:.3f} MHz, {sample_rate/1e6:g} MS/s, gain {gain_db:g} dB, RX{rx_port}",
    )
    if rx_tap is not None:
        rx_tap.board.set_live(lo_mhz=rx_lo_hz / 1e6, gain_db=gain_db, threshold_db=snr_thresh)

    if args.sync_sdr_clock or bool(pcfg.get("sync_sdr_clock", cfg.get("sync_sdr_clock", False))):
        _phase("clock_sync", "running", host)
        sync_sdr_clock(host)
        _phase("clock_sync", "ok", f"set from this host's clock ({host})")
    else:
        _phase("clock_sync", "skipped", "pluto.sync_sdr_clock is off")

    _phase("radio", "running", f"pluto_ctld at {host}:{ctl_port}")
    ctl = _zmq_req(host, ctl_port, rcv_ms=20_000)
    try:
        pong = ping_ctl(ctl)
    except Exception as e:
        _log.error("ping failed: %s", e)
        _phase("radio", "failed", f"no answer from pluto_ctld at {host}:{ctl_port}: {e}")
        return 2
    caps = pong.get("caps") or []
    if "stream" not in caps:
        _log.error("pluto_ctld lacks stream cap (got %s). Install v2.2.0+ drop-in.", caps)
        _phase("radio", "failed", "pluto_ctld has no stream support")
        return 2
    _log.info("pluto_ctld caps=%s", caps)
    _phase("radio", "ok", f"pluto_ctld at {host}:{ctl_port}")
    rx2_only_fw = "rx_port" in caps

    wait_xo = not bool(args.no_wait_xo) and not bool(
        pcfg.get("no_wait_xo", cfg.get("no_wait_xo", False))
    )
    xo_wait_s = float(
        args.xo_wait_s
        if args.xo_wait_s is not None
        else pcfg.get("xo_wait_s", 90.0)
    )
    caps = pong.get("caps") if isinstance(pong.get("caps"), list) else []
    if wait_xo:
        if "xo_status" not in caps:
            _log.error(
                "pluto_ctld lacks xo_status cap (caps=%s) — install the v2.3.0+ "
                "drop-in, or pass --no-wait-xo for undisciplined RF-only tests",
                caps,
            )
            ctl.close(0)
            return 2
        _log.info(
            "waiting for xo_correct LOCKED at fs=%d (timeout=%.0fs) before stream_start",
            sample_rate,
            xo_wait_s,
        )
        xo_t0 = time.monotonic()
        _phase("xo_lock", "running", f"waiting up to {xo_wait_s:.0f} s")

        def _xo_progress(xo: dict[str, Any]) -> None:
            if rx_tap is None:
                return
            st = str(xo.get("state") or "?")
            rx_tap.board.set_live(xo_state=st, xo_raw=xo)
            _phase("xo_lock", "running", f"{st} after {time.monotonic() - xo_t0:.0f} of {xo_wait_s:.0f} s")

        locked = wait_xo_locked_at_rate(
            ctl, sample_rate, timeout_s=xo_wait_s, on_poll=_xo_progress, abort=_restart_requested
        )
        if _restart_requested():
            ctl.close(0)
            return EXIT_RESTART
        if not locked:
            _log.error(
                "refusing stream_start until xo_correct is LOCKED at fs=%d "
                "(fix PPS/path above, or pass --no-wait-xo for undisciplined RF-only tests)",
                sample_rate,
            )
            last = (rx_tap.board.live.get("xo_state") if rx_tap is not None else None) or "?"
            _phase("xo_lock", "failed", f"not locked after {xo_wait_s:.0f} s (last state {last}); the service will retry")
            ctl.close(0)
            return 2
        _phase("xo_lock", "ok", f"locked after {time.monotonic() - xo_t0:.0f} s")
    else:
        _log.warning("skipping xo_correct wait (--no-wait-xo)")
        _phase("xo_lock", "skipped", "pluto.no_wait_xo is on: timing is undisciplined")

    pull = zmq.Context.instance().socket(zmq.PULL)
    pull.RCVTIMEO = 1000
    pull.RCVHWM = 200
    pull.bind(f"tcp://{bind_ip}:{pull_port}")
    _log.info("PULL bound %s — starting stream LO=%.3f MHz fs=%d", connect, rx_lo_hz / 1e6, sample_rate)
    _phase("stream", "running", f"IQ to {connect}")

    resp: dict[str, Any] | None = None
    for attempt in range(1, 6):
        try:
            resp = stream_start(
                ctl,
                connect=connect,
                freq_hz=int(round(rx_lo_hz)),
                sample_rate_hz=sample_rate,
                gain_db=gain_db,
                block_ms=int(args.block_ms),
                blocks=int(args.blocks),
                channels=2 if (rx_channels == 2 or (rx_port == 2 and not rx2_only_fw)) else 1,
                rx_port=2 if (rx_port == 2 and rx2_only_fw) else 1,
            )
        except Exception as e:
            _log.error("stream_start failed: %s", e)
            pull.close(0)
            ctl.close(0)
            return 2
        if "error" not in resp:
            break
        err = str(resp.get("error", ""))
        _log.warning("stream_start attempt %d: %s", attempt, err)
        if rx_port == 2 and _stream_start_rejects_rx2(err):
            _log.error("rx_port=2 needs a radio in 2R2T mode, and this one refused RX2 (%s)", err)
            pull.close(0)
            ctl.close(0)
            return 2
        if rx_channels == 2 and _stream_start_rejects_rx2(err):
            _log.warning("radio refused channels=2 (%s) — falling back to RX1 only", err)
            rx_channels = 1
            continue
        if "PPS" in err or "pps" in err:
            time.sleep(1.2)
            continue
        pull.close(0)
        ctl.close(0)
        return 2
    if resp is None or "error" in resp:
        _log.error("stream_start failed after retries: %s", resp)
        pull.close(0)
        ctl.close(0)
        return 2
    _log.info("stream_start ok: %s", json.dumps(resp.get("stream", resp))[:300])
    _log.info(
        "rx_channels=%d rx_port=%d%s",
        rx_channels,
        rx_port,
        (
            f" interferometer spacing={interferometer['spacing_m']:.3f}m "
            f"baseline_az={interferometer['baseline_azimuth_deg']:.1f}deg"
            if rx_channels == 2 and interferometer
            else ""
        ),
    )
    if rx_channels != 2:
        interferometer = None
    stream_info = resp.get("stream") or {}
    streamed_channels = stream_info.get("channels")
    streamed_port = stream_info.get("rx_port")
    if rx_port == 2:
        if rx2_only_fw:
            if streamed_channels is not None and int(streamed_channels) != 1:
                _log.error("rx_port=2 expected 1 streamed channel, got %s; stopping", streamed_channels)
                stream_stop(ctl)
                pull.close(0)
                ctl.close(0)
                return 2
            if streamed_port is not None and int(streamed_port) != 2:
                _log.error("rx_port=2 but the radio reports rx_port=%s; stopping", streamed_port)
                stream_stop(ctl)
                pull.close(0)
                ctl.close(0)
                return 2
        elif streamed_channels is not None and int(streamed_channels) != 2:
            _log.error("rx_port=2 but the radio is streaming %s channel(s); stopping", streamed_channels)
            stream_stop(ctl)
            pull.close(0)
            ctl.close(0)
            return 2
        elif not rx2_only_fw:
            _log.warning(
                "firmware lacks rx_port: streaming both inputs (twice the network rate) and discarding RX1"
            )
    actual_fs = (resp.get("stream") or {}).get("sample_rate_hz")
    if actual_fs and abs(float(actual_fs) - float(sample_rate)) > 1000:
        _log.warning(
            "radio sample_rate_hz readback %.0f != requested %d — using readback for WAV timing",
            float(actual_fs),
            sample_rate,
        )
        sample_rate = int(round(float(actual_fs)))
    n_stream_ch = 2 if (rx_channels == 2 or (rx_port == 2 and not rx2_only_fw)) else 1
    _phase("stream", "ok", f"{n_stream_ch} channel(s) at {sample_rate/1e6:g} MS/s to {connect}")
    _phase("receiving", "running", "waiting for the first IQ block")

    preroll_bytes = int(args.preroll_sec * sample_rate * 4)
    state = StreamTrap(preroll=deque())
    stop = {"flag": False}
    restart = False
    recordings = 0

    def apply_live(new_cfg: dict[str, Any], paths: list[str]) -> None:
        """Apply settings saved from the web page between recordings."""
        nonlocal snr_thresh, trim_hang_tail, hang_tail_trim_s, channel_active_lead_s
        nonlocal channel_active_trail_s, plan, channel_hz, popts, gain_db, interferometer
        applied: list[str] = []
        restart_paths: list[str] = []
        overridden: list[str] = []
        todo = set(paths)

        def take(path: str, cli_set: bool = False) -> bool:
            if path not in todo:
                return False
            todo.discard(path)
            if cli_set:
                overridden.append(path)
                return False
            applied.append(path)
            return True

        if take("snr_threshold_db", args.snr_threshold is not None):
            snr_thresh = float(new_cfg.get("snr_threshold_db", 12))
        if take("max_record_s", cli_max_record_s is not None):
            args.max_record_s = resolve_max_record_s(None, new_cfg)
        if take("trim_hang_tail", bool(args.keep_hang_tail)):
            trim_hang_tail = bool(new_cfg.get("trim_hang_tail", True))
        if take("hang_tail_trim_s", args.hang_tail_trim_s is not None):
            hang_tail_trim_s = float(new_cfg.get("hang_tail_trim_s", 0.35))
        if take("channel_active_lead_s"):
            channel_active_lead_s = float(new_cfg.get("channel_active_lead_s", 0.0))
        if take("channel_active_trail_s"):
            channel_active_trail_s = float(new_cfg.get("channel_active_trail_s") or 0.0)
        snr_keys = [p for p in ("snr_fft_size", "snr_tail_only") if p in todo]
        for p in snr_keys:
            take(p)
        if snr_keys:
            popts = process_opts_from_cfg(new_cfg)
        plan_keys = [p for p in PLAN_KEYS if p in todo]
        if plan_keys:
            todo.difference_update(plan_keys)
            if args.freq_mhz or args.freqs_mhz or args.preset:
                overridden.extend(plan_keys)
            else:
                new_plan = build_channel_plan(
                    new_cfg, freqs_mhz=resolve_freqs_mhz(new_cfg), sample_rate_hz=plan.sample_rate_hz
                )
                if abs(new_plan.rx_lo_hz - plan.rx_lo_hz) > 1.0:
                    restart_paths.extend(plan_keys)
                    _log.info(
                        "new channel plan moves the LO to %.6f MHz; restart to retune",
                        new_plan.rx_lo_hz / 1e6,
                    )
                else:
                    plan = new_plan
                    channel_hz = plan.primary_hz
                    state.preroll.clear()
                    applied.extend(plan_keys)
        if "pluto.gain_db" in todo:
            todo.discard("pluto.gain_db")
            if args.gain is not None:
                overridden.append("pluto.gain_db")
            else:
                want = pluto_gain_db(new_cfg, _pluto_cfg(new_cfg), default=30.0)
                ok, detail = set_radio_gain(host, want)
                _log.info("live gain change to %g dB: %s", want, detail)
                if ok:
                    gain_db = want
                    applied.append("pluto.gain_db")
                else:
                    restart_paths.append("pluto.gain_db")
        ifm_keys = [p for p in todo if p.startswith("interferometer.")]
        if ifm_keys:
            todo.difference_update(ifm_keys)
            if rx_channels == 2:
                interferometer = interferometer_section(new_cfg)
            applied.extend(ifm_keys)
        restart_paths.extend(sorted(todo))

        if applied:
            _log.info("applied live from the web monitor: %s", ", ".join(applied))
            rx_tap.board.note_config("Applied live: " + ", ".join(applied))
        if overridden:
            _log.warning("not applied (set by a command-line flag of this service): %s", ", ".join(overridden))
            rx_tap.board.note_config(
                "Not applied because the service sets them with command-line flags: " + ", ".join(overridden)
            )
        if restart_paths:
            rx_tap.board.note_config("Needs a trap restart: " + ", ".join(restart_paths), restart_paths=restart_paths)
        rx_tap.board.set_live(lo_mhz=rx_lo_hz / 1e6, gain_db=gain_db, threshold_db=snr_thresh)

    gps_ser = None
    serial_port = gps_serial_port(cfg) or ""
    if serial_port:
        try:
            gps_ser = open_gps_serial(serial_port, timeout=0.05)
            _log.info("host GPS serial %s (periodic gps=A/V in blk lines)", serial_port)
        except Exception as e:
            _log.warning("host GPS serial unavailable (%s); gps=? in timing log", e)

    def _on_sig(_s, _f):
        stop["flag"] = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    t_start = time.monotonic()
    blocks = 0
    # No iqwire for this long ⇒ radio gone / stream stalled (unplug, crash, USB drop).
    iq_silence_s = float(
        args.iq_silence_s
        if args.iq_silence_s is not None
        else pcfg.get("iq_silence_s", 5.0)
    )
    iq_silence_s = max(1.0, iq_silence_s)
    last_iq_mono = time.monotonic()
    silence_warned = False
    stream_lost = False
    _log.info("IQ silence watchdog=%.1fs (exit if no blocks)", iq_silence_s)
    try:
        while not stop["flag"]:
            if args.max_seconds and (time.monotonic() - t_start) >= float(args.max_seconds):
                _log.info("max-seconds reached")
                break
            if _restart_requested():
                _log.warning("restarting at the web monitor's request")
                restart = True
                break
            recv_t0 = time.monotonic()
            try:
                parts = pull.recv_multipart()
            except zmq.Again:
                quiet = time.monotonic() - last_iq_mono
                if quiet >= iq_silence_s:
                    _log.error(
                        "no IQ for %.1fs — radio stream lost (unplugged, stalled, or "
                        "pluto_ctld died); exiting",
                        quiet,
                    )
                    _phase("receiving", "failed", f"no IQ for {quiet:.0f} s: stream lost")
                    stream_lost = True
                    break
                if quiet >= min(2.0, iq_silence_s * 0.4) and not silence_warned:
                    _log.warning(
                        "no IQ for %.1fs (will exit after %.1fs of silence)",
                        quiet,
                        iq_silence_s,
                    )
                    silence_warned = True
                continue
            recv_wait_s = time.monotonic() - recv_t0
            if len(parts) != 2:
                _log.warning("unexpected multipart len=%d", len(parts))
                continue
            try:
                blk = split_rx2(parse_iqw_message(parts[0], parts[1]))
                tap_rx1, tap_rx2 = blk.iq, blk.iq_rx2
                if rx_port == 2 and blk.iq_rx2 is not None:
                    blk = keep_rx2_only(blk)
            except Exception as e:
                _log.warning("iqwire parse failed: %s", e)
                continue
            last_iq_mono = time.monotonic()
            silence_warned = False
            blocks += 1
            if blocks == 1:
                _phase("receiving", "ok", "IQ blocks arriving")
            if rx_tap is not None and state.mode == "Idle":
                pending_cfg = rx_tap.take_config()
                if pending_cfg is not None:
                    try:
                        apply_live(*pending_cfg)
                    except Exception as e:
                        _log.exception("applying config from the web monitor failed")
                        rx_tap.board.note_config(f"Live apply failed ({e}); restart to use the saved config",
                                                 restart_paths=pending_cfg[1])
            if blk.center_freq_hz:
                rx_lo_hz = float(blk.center_freq_hz)
            if blk.sample_rate_hz:
                state.sample_rate = float(blk.sample_rate_hz)
            state.center_freq = rx_lo_hz

            mixes = tuple(float(f) - float(rx_lo_hz) for f in plan.freqs_hz)
            snr, sig_db, noise_db, best_i, all_snrs = estimate_snr_db_multi(
                blk.iq,
                int(round(blk.sample_rate_hz or sample_rate)),
                mixes,
                channel_hz=plan.channel_lpf_hz,
                fft_size=popts.snr_fft_size,
                tail_only=popts.snr_tail_only,
            )
            hot = snr >= snr_thresh
            if rx_tap is not None and rx_tap.store.watched():
                rx_tap.offer(
                    tap_rx1,
                    tap_rx2,
                    rx_lo_hz,
                    blk.sample_rate_hz or sample_rate,
                    {
                        "stats": {"gain0": gain_db, "gain1": gain_db if tap_rx2 is not None else None},
                        "trap": {
                            "mode": state.mode,
                            "freqs_hz": list(plan.freqs_hz),
                            "snr_db": [float(s) for s in all_snrs],
                            "threshold_db": snr_thresh,
                            "rx_port": rx_port,
                        },
                    },
                )
            now_mono = time.monotonic()
            gps_status: dict[str, Any] | None = None
            # Every block, so RMC arrival times are known to about one block.
            if gps_ser is not None:
                gps_status = peek_gnrmc_fix(gps_ser)
                if float(gps_status.get("age_s", 0.0)) > _RMC_LOST_S:
                    gps_status.update(status="?", unix_s=None, reason="rmc_lost")
                state.host_gps_fix = str(gps_status.get("status") or "?")
                state.host_gps_reason = str(gps_status.get("reason") or "?")
                _note_gps_position(state, gps_status)
                if gps_status.get("unix_s") is None:
                    # Void / missing: do not keep naming seconds from a frozen host0.
                    if state.epoch_host_unix_s.get(int(blk.epoch)) is not None or (
                        state.last_epoch_host_unix_s is not None
                    ):
                        _invalidate_timing(
                            state,
                            epoch=int(blk.epoch),
                            reason=str(gps_status.get("reason") or "void"),
                        )

            # PPS-edge naming: wait for post-PPS RMC and resolve N vs N-1.
            pps_fix: dict[str, Any] | None = None
            name_pps = gps_ser is not None and (
                blk.epoch_start
                or blk.pps_marker_count > 0
                or (
                    state.last_epoch is not None
                    and int(blk.epoch) != int(state.last_epoch)
                )
            )
            if name_pps and (
                gps_status is None or gps_status.get("unix_s") is not None
            ):
                pps_fix = peek_gnrmc_for_pps(gps_ser)
                if pps_fix.get("stale"):
                    _log.warning(
                        "newest RMC (second %s) is %.2fs old at a PPS edge — not using it",
                        pps_fix.get("nmea_unix_s"),
                        float(pps_fix.get("age_s", 0.0)),
                    )
                    pps_fix.update(unix_s=None, pps_name_reason="rmc_stale")
                state.host_gps_fix = str(pps_fix.get("status") or state.host_gps_fix)
                _note_gps_position(state, pps_fix)
                if pps_fix.get("pps_name_reason"):
                    state.host_gps_reason = str(pps_fix.get("pps_name_reason"))
                elif pps_fix.get("reason"):
                    state.host_gps_reason = str(pps_fix.get("reason"))

            if blk.epoch_start or (
                state.last_epoch is not None and int(blk.epoch) != int(state.last_epoch)
            ):
                if blk.epoch_start:
                    # Trust iqwire XO_LOCKED (refreshed each epoch by stream_core).
                    state.xo_locked = bool(blk.xo_locked)
                    state.xo_state = "LOCKED" if blk.xo_locked else "UNLOCKED"
                state.last_epoch_mono = now_mono
                state.last_epoch_t0_ns = int(blk.epoch_t0_ns)
                host_s = None
                if pps_fix is not None and pps_fix.get("unix_s") is not None:
                    host_s = int(pps_fix["unix_s"])
                if host_s is not None:
                    radio_s0 = int(blk.epoch_t0_ns) // 1_000_000_000
                    _set_epoch_host0(
                        state,
                        epoch=int(blk.epoch),
                        host_unix_s=host_s,
                        radio_unix_s=radio_s0,
                        epoch_t0_ns=int(blk.epoch_t0_ns),
                    )
                    _remember_pps_anchor(
                        state,
                        PpsAnchor(
                            epoch=int(blk.epoch),
                            sample_index=0,
                            host_unix_s=int(host_s),
                            radio_unix_s=radio_s0,
                            tick=0,
                        ),
                    )
                else:
                    _clear_epoch_host_base(state, int(blk.epoch))
                    if gps_ser is not None:
                        _log.warning(
                            "epoch %s open without trusted GNRMC (%s/%s) — "
                            "no host0; MLAT gated until fix returns",
                            blk.epoch,
                            state.host_gps_fix,
                            state.host_gps_reason,
                        )
            # Mid-epoch PPS markers: re-anchors for free-running stream time.
            # See coerce_pps_host_second for when RMC may move the count.
            for samp_i, radio_s, tick in blk.pps_anchors_radio_sec():
                state.last_epoch_mono = now_mono
                propagated = _host_sec_for_radio_pps(
                    state,
                    epoch=int(blk.epoch),
                    radio_unix_s=int(radio_s),
                    epoch_t0_ns=int(blk.epoch_t0_ns),
                )
                rmc_s = (
                    int(pps_fix["unix_s"])
                    if pps_fix is not None and pps_fix.get("unix_s") is not None
                    else None
                )
                since_marker = (
                    None
                    if state.last_marker_mono is None
                    else now_mono - state.last_marker_mono
                )
                state.last_marker_mono = now_mono
                host_s, how, rebind = coerce_pps_host_second(
                    rmc_host_s=rmc_s,
                    radio_propagated_s=propagated,
                    streak=state.rmc_skew,
                    live=pps_edge_is_live(
                        recv_wait_s=recv_wait_s, since_last_marker_s=since_marker
                    ),
                )
                if host_s is None:
                    continue
                if rebind:
                    prev = state.epoch_host_unix_s.get(int(blk.epoch))
                    _set_epoch_host0(
                        state,
                        epoch=int(blk.epoch),
                        host_unix_s=int(host_s),
                        radio_unix_s=int(radio_s),
                        epoch_t0_ns=int(blk.epoch_t0_ns),
                    )
                    if prev is None:
                        _log.info(
                            "GPS A recovered: re-anchored host0 at ep=%d radio_s=%s "
                            "host_s=%s (%s)",
                            int(blk.epoch),
                            radio_s,
                            host_s,
                            how,
                        )
                    elif how.startswith("rmc_rebind_confirmed"):
                        _apply_confirmed_rebind(
                            state, epoch=int(blk.epoch), skew=int(host_s) - int(propagated)
                        )
                        _log.warning(
                            "PPS host_sec corrected to RMC=%s (%s) ep=%d radio_s=%s "
                            "samp=%d prev_host0=%s — rebinding host0",
                            host_s,
                            how,
                            int(blk.epoch),
                            radio_s,
                            int(samp_i),
                            prev,
                        )
                elif how.startswith("rmc_hold"):
                    _log.warning(
                        "PPS host_sec kept radio-propagated=%s (%s) ep=%d radio_s=%s "
                        "samp=%d recv_wait=%.3fs since_marker=%s — not rebinding host0",
                        host_s,
                        how,
                        int(blk.epoch),
                        radio_s,
                        int(samp_i),
                        recv_wait_s,
                        "?" if since_marker is None else f"{since_marker:.2f}s",
                    )
                _remember_pps_anchor(
                    state,
                    PpsAnchor(
                        epoch=int(blk.epoch),
                        sample_index=int(samp_i),
                        host_unix_s=int(host_s),
                        radio_unix_s=int(radio_s),
                        tick=int(tick),
                    ),
                )

            if blocks % 10 == 1 or hot or state.mode == "Active":
                snr_by_ch = " ".join(
                    f"{f/1e6:.3f}={s:.1f}"
                    for f, s in zip(plan.freqs_hz, all_snrs)
                )
                if state.last_epoch_mono is None:
                    pps_txt = "pps=?"
                else:
                    age = now_mono - float(state.last_epoch_mono)
                    pps_txt = f"pps={'ok' if age <= 2.0 else 'STALE'}(age={age:.1f}s)"
                if state.xo_state:
                    xo_txt = f"xo={state.xo_state}"
                elif state.xo_locked is True:
                    xo_txt = "xo=LOCKED"
                elif state.xo_locked is False:
                    xo_txt = "xo=UNLOCKED"
                else:
                    xo_txt = "xo=?"
                if (
                    state.host_gps_lat is not None
                    and state.host_gps_lon is not None
                    and state.host_gps_alt_m is not None
                ):
                    gps_txt = (
                        f"gps={state.host_gps_fix}"
                        f"@{state.host_gps_lat:.5f},{state.host_gps_lon:.5f}"
                        f",{state.host_gps_alt_m:.1f}m"
                    )
                else:
                    gps_txt = f"gps={state.host_gps_fix} pos=none"
                rmc_txt = "rmc=none"
                if gps_ser is not None:
                    gst = nmea_stats(gps_ser)
                    if gst.rmc_mono is not None:
                        rmc_txt = f"rmc={gst.rmc_time or 'blank'}(age={time.monotonic() - gst.rmc_mono:.2f}s)"
                if rx_tap is not None:
                    rx_tap.board.set_live(
                        mode=state.mode,
                        xo_state=xo_txt.split("=", 1)[1],
                        pps=pps_txt.split("=", 1)[1],
                        gps=gps_txt.split("=", 1)[1],
                        snr_db={f"{f/1e6:.3f}": round(float(s), 1) for f, s in zip(plan.freqs_hz, all_snrs)},
                        blocks=blocks,
                        lo_mhz=rx_lo_hz / 1e6,
                        gain_db=gain_db,
                        threshold_db=snr_thresh,
                        recordings=recordings,
                    )
                _log.info(
                    "blk seq=%d ep=%d n=%d snr=%.1f dB best=%.3fMHz [%s] mode=%s%s%s %s %s %s %s",
                    blk.seq,
                    blk.epoch,
                    blk.nsamples,
                    snr,
                    plan.freqs_hz[best_i] / 1e6,
                    snr_by_ch,
                    state.mode,
                    " HOT" if hot else "",
                    " EPOCH" if blk.epoch_start else "",
                    xo_txt,
                    pps_txt,
                    gps_txt,
                    rmc_txt,
                )

            block_s = float(blk.nsamples) / float(blk.sample_rate_hz or sample_rate)
            if state.last_epoch is not None and blk.epoch != state.last_epoch:
                if state.mode == "Active":
                    _log.warning(
                        "stream epoch gap during Active (%s -> %s); keeping recording open",
                        state.last_epoch,
                        blk.epoch,
                    )
            state.last_epoch = int(blk.epoch)

            if state.mode == "Idle":
                if preroll_bytes > 0:
                    state.preroll.append((blk, snr, list(all_snrs)))
                    while True:
                        total = sum(len(b.iq) for b, _s, _a in state.preroll)
                        if total <= preroll_bytes or len(state.preroll) <= 1:
                            break
                        state.preroll.popleft()
                if hot:
                    state.mode = "Active"
                    state.active_iq = bytearray()
                    state.active_iq_rx2 = bytearray()
                    state.active_blocks = 0
                    state.cold_iq_s = 0.0
                    state.open_unix_s = int(time.time())
                    state.last_hot_mono = time.monotonic()
                    state.channel_snr_peak_db = merge_channel_snr_peaks(None, all_snrs)
                    state.channel_first_hot_sample, state.channel_last_hot_sample = (
                        empty_channel_activity(len(plan.freqs_hz))
                    )
                    # Start at trigger block; optionally prepend Idle IQ.
                    kept: list[tuple] = list(state.preroll) if preroll_bytes > 0 else []
                    if not kept or kept[-1][0] is not blk:
                        kept.append((blk, snr, list(all_snrs)))
                    first = kept[0][0]
                    fs_blk = float(first.sample_rate_hz or state.sample_rate or sample_rate)
                    s0 = int(first.sample0)
                    et0 = int(first.epoch_t0_ns)
                    et0_frac_ns = et0 % 1_000_000_000
                    s0_ns = int(round((s0 / fs_blk) * 1e9)) if fs_blk > 0 else 0
                    host_sec = state.epoch_host_unix_s.get(int(first.epoch))
                    if host_sec is None:
                        host_sec = state.last_epoch_host_unix_s
                    # Prefer nearest prior PPS marker (host second + offset/fs).
                    # Never fall back to wall or SDR CLOCK_REALTIME for MLAT time.
                    marked = gps_ns_from_pps_anchors(
                        state.pps_anchors,
                        epoch=int(first.epoch),
                        sample_index=s0,
                        sample_rate_hz=fs_blk,
                    )
                    pps_samp = None
                    state.mlat_timing_ok = False
                    if marked is not None:
                        state.iq_start_ns, anc = marked
                        state.iq_time_source = "host_gnrmc_pps_marker"
                        host_sec = int(anc.host_unix_s)
                        pps_samp = int(anc.sample_index)
                        state.mlat_timing_ok = True
                    elif host_sec is not None:
                        state.iq_start_ns = (
                            int(host_sec) * 1_000_000_000 + et0_frac_ns + s0_ns
                        )
                        state.iq_time_source = "host_gnrmc_pps"
                        state.mlat_timing_ok = True
                    else:
                        state.iq_start_ns = None
                        state.iq_time_source = "untrusted_no_host_gnrmc"
                        state.mlat_timing_ok = False
                        _log.warning(
                            "Active start without trusted host GNRMC for epoch %s "
                            "(gps=%s/%s) — local capture only, mlat_timing_ok=false",
                            first.epoch,
                            state.host_gps_fix,
                            state.host_gps_reason,
                        )
                    off = 0
                    for b, _s, snrs in kept:
                        n_blk = len(b.iq) // 4
                        state.active_iq.extend(b.iq)
                        if b.iq_rx2 is not None:
                            state.active_iq_rx2.extend(b.iq_rx2)
                        state.active_blocks += 1
                        state.channel_snr_peak_db = merge_channel_snr_peaks(
                            state.channel_snr_peak_db, snrs
                        )
                        update_channel_activity(
                            state.channel_first_hot_sample,
                            state.channel_last_hot_sample,
                            offset=off,
                            n_samples=n_blk,
                            snrs_db=snrs,
                            threshold_db=snr_thresh,
                        )
                        off += n_blk
                    pre_s = max(
                        0.0,
                        (len(state.active_iq) - len(blk.iq))
                        / 4.0
                        / float(state.sample_rate or sample_rate),
                    )
                    state.preroll.clear()
                    _log.info(
                        "Active start iq_start=%s source=%s mlat_ok=%s host_sec=%s "
                        "sample0=%d pps_samp=%s et0_frac_ns=%d s0_ns=%d fs=%.0f "
                        "preroll=%.2fs trigger=%.3fMHz",
                        f"{state.iq_start_ns / 1e9:.9f}"
                        if state.iq_start_ns is not None
                        else "none",
                        state.iq_time_source,
                        state.mlat_timing_ok,
                        host_sec,
                        s0,
                        pps_samp,
                        et0_frac_ns,
                        s0_ns,
                        fs_blk,
                        pre_s,
                        plan.freqs_hz[best_i] / 1e6,
                    )
            else:
                off = len(state.active_iq) // 4
                n_blk = len(blk.iq) // 4
                state.active_iq.extend(blk.iq)
                if blk.iq_rx2 is not None:
                    state.active_iq_rx2.extend(blk.iq_rx2)
                state.active_blocks += 1
                state.channel_snr_peak_db = merge_channel_snr_peaks(
                    state.channel_snr_peak_db, all_snrs
                )
                update_channel_activity(
                    state.channel_first_hot_sample,
                    state.channel_last_hot_sample,
                    offset=off,
                    n_samples=n_blk,
                    snrs_db=all_snrs,
                    threshold_db=snr_thresh,
                )
                if hot:
                    state.last_hot_mono = time.monotonic()
                    state.cold_iq_s = 0.0
                else:
                    state.cold_iq_s += block_s
                dur = len(state.active_iq) / 4.0 / float(state.sample_rate or sample_rate)
                hung = state.cold_iq_s >= float(args.hang)
                over = dur >= float(args.max_record_s)
                if hung or over:
                    _log.info(
                        "closing Active (%s) dur=%.2fs cold_iq=%.2fs blocks=%d",
                        "max_record_s" if over else "hang",
                        dur,
                        state.cold_iq_s,
                        state.active_blocks,
                    )
                    close_recording(
                        state,
                        cfg=cfg,
                        cfg_path=cfg_path,
                        args=args,
                        rx_lo_hz=rx_lo_hz,
                        channel_hz=channel_hz,
                        snr_thresh=snr_thresh,
                        channel_freqs_hz=plan.freqs_hz,
                        trim_hang_tail=trim_hang_tail,
                        hang_tail_trim_s=hang_tail_trim_s,
                        channel_active_lead_s=channel_active_lead_s,
                        channel_active_trail_s=channel_active_trail_s,
                        interferometer=interferometer,
                    )
                    recordings += 1
                    if rx_tap is not None:
                        rx_tap.board.set_live(recordings=recordings, last_recording=time.time(), mode=state.mode)
    finally:
        if state.mode == "Active" and state.active_iq:
            _log.info("flushing Active on shutdown")
            close_recording(
                state,
                cfg=cfg,
                cfg_path=cfg_path,
                args=args,
                rx_lo_hz=rx_lo_hz,
                channel_hz=channel_hz,
                snr_thresh=snr_thresh,
                channel_freqs_hz=plan.freqs_hz,
                trim_hang_tail=trim_hang_tail,
                hang_tail_trim_s=hang_tail_trim_s,
                channel_active_lead_s=channel_active_lead_s,
                channel_active_trail_s=channel_active_trail_s,
                sync=True,
                interferometer=interferometer,
            )
        join_pending_closes(timeout_s=120.0)
        if gps_ser is not None:
            try:
                gps_ser.close()
            except Exception:
                pass
        try:
            st = stream_stop(ctl)
            _log.info("stream_stop: %s", json.dumps(st.get("stream", st))[:240])
        except Exception as e:
            _log.warning("stream_stop failed: %s", e)
        pull.close(0)
        ctl.close(0)
    if restart:
        return EXIT_RESTART
    return 3 if stream_lost else 0
