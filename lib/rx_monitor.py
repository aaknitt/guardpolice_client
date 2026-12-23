#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Live RX troubleshooting monitor for the Pluto / LibreSDR receiver.

Serves a browser page over plain HTTP with three tabs:

- Status: the trap's startup steps (radio, PPS lock, stream), live timing and
  GPS state, recent log messages and why the previous run ended.
- Spectrum: spectrum + waterfall for RX1 and RX2, RX1/RX2 coherence, ADC clip
  and level readouts.
- Config: a form for the config file, laid out by ``config_schema.json`` (see
  ``config_editor.py``). Changes apply live where the trap can, otherwise the
  page offers a restart.

Where it listens comes from ``monitor.bind`` (``localhost`` by default,
``tailnet`` for this node's Tailscale address, ``all``, or IP addresses) and
``monitor.port`` (default 8780). Two ways to run it:

Passive (built into the trap): ``guardpolice_client.py`` starts it before it
talks to the radio, so startup and PPS-lock progress are visible, and feeds it
the blocks it is already receiving. Spectra are only computed while a browser
is on the Spectrum tab, so an unwatched monitor costs nothing.

Standalone (trap stopped): full control of LO, rate, gain and AGC plus a gain
sweep, talking to the radio through the stock IIO daemon (pyadi-iio). Radio
address, sample rate, gain, LO (from the listen frequencies) and port come
from the same config file as the trap; flags override them::

    python3 lib/rx_monitor.py -c ./config_pluto.json      # then open http://localhost:8780/
    python3 lib/rx_monitor.py -c ./config_pluto.json --lo-mhz 121.1 --gain 50 --bind tailnet

The standalone monitor cannot share the radio with guardpolice_client.py /
level_cal_app.py / aoa_calibrate.py and refuses to start while they run. The
radio's previous LO, rate and gain settings are put back on exit.

Coherence: with one antenna teed to both inputs, anything arriving through
the antenna is identical on RX1 and RX2 (coherence near 1), while each
receiver's own noise is independent (coherence near 0). A high coherence in
empty spectrum means the noise floor comes in through the antenna/feedline,
so more gain will not lift weak signals out of it.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import logging
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

_log = logging.getLogger("guardpolice.rx_monitor")

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
PAGE_PATH = os.path.join(_THIS_DIR, "rx_monitor_page.html")
TAILNET = ipaddress.ip_network("100.64.0.0/10")
TAILNET_RETRY_S = 15.0
TRAP_PHASES = (
    ("config", "Config loaded"),
    ("clock_sync", "Radio clock set"),
    ("radio", "Radio control link"),
    ("xo_lock", "Clock locked to GPS PPS"),
    ("stream", "Stream started"),
    ("receiving", "Receiving"),
)
STANDALONE_PHASES = (("radio", "Radio (IIO)"),)
ADC_FS = 2048.0
CONFLICTING = ("guardpolice_client.py", "level_cal_app.py", "aoa_calibrate.py")
SWEEP_GAINS = (0, 10, 20, 30, 40, 50, 55, 60, 65, 71)
VIEWER_TIMEOUT_S = 3.0
DISPLAY_KEYS = {"avg", "marker_hz", "marker_bw_hz"}
RADIO_KEYS = {"lo_hz", "rate_hz", "gain0", "gain1", "agc"}


def radio_defaults(cfg: dict) -> dict:
    """Radio URI, rate, gain, LO, primary listen frequency and port, resolved as the trap does."""
    from gp_channel_plan import build_channel_plan, resolve_freqs_mhz
    from gp_config import monitor_settings, pluto_gain_db, pluto_section

    pcfg = pluto_section(cfg)
    rate = int(pcfg.get("sample_rate_hz") or pcfg.get("stream_sample_rate_hz", 2_048_000))
    plan = build_channel_plan(cfg, freqs_mhz=resolve_freqs_mhz(cfg), sample_rate_hz=rate)
    bind, port = monitor_settings(cfg)
    return {
        "uri": f"ip:{pcfg.get('host') or '192.168.2.1'}",
        "rate_hz": rate,
        "gain_db": pluto_gain_db(cfg, pcfg, default=30.0),
        "lo_hz": float(plan.rx_lo_hz),
        "marker_hz": float(plan.primary_hz),
        "bind": bind,
        "port": port or 8780,
    }


def conflicting_processes() -> list[str]:
    try:
        out = subprocess.run(["ps", "-eo", "pid=,args="], capture_output=True, text=True).stdout
    except OSError:
        return []
    me = os.getpid()
    hits = []
    for line in out.splitlines():
        pid, _, args = line.strip().partition(" ")
        if pid.isdigit() and int(pid) != me and any(c in args for c in CONFLICTING):
            hits.append(line.strip())
    return hits


def ci16_to_complex(buf: bytes, n: int | None = None) -> np.ndarray:
    count = -1 if n is None else 2 * int(n)
    raw = np.frombuffer(buf, dtype="<i2", count=count)
    return raw.astype(np.float32).view(np.complex64)


class Analyzer:
    """Averaged RX1/RX2 spectra, coherence and level stats for display."""

    def __init__(self, nfft: int = 2048):
        self.nfft = nfft
        self.window = np.blackman(nfft).astype(np.float32)
        self.wnorm = float(np.sum(self.window) ** 2)
        self.reset()

    def reset(self) -> None:
        self.p0 = self.p1 = None
        self.cxx = self.cyy = self.cxy = None
        self.key = None

    def segment_spectra(self, a: np.ndarray, b: np.ndarray | None):
        n = self.nfft
        k = len(a) // n
        w = self.window
        A = np.fft.fftshift(np.fft.fft((a[: k * n] / ADC_FS).reshape(k, n) * w, axis=1), axes=1)
        sxx = np.mean(np.abs(A) ** 2, 0) / self.wnorm
        if b is None:
            return sxx, None, None
        B = np.fft.fftshift(np.fft.fft((b[: k * n] / ADC_FS).reshape(k, n) * w, axis=1), axes=1)
        syy = np.mean(np.abs(B) ** 2, 0) / self.wnorm
        sxy = np.mean(A * np.conj(B), 0) / self.wnorm
        return sxx, syy, sxy

    def inner_mask(self, rate_hz: float) -> np.ndarray:
        offs = (np.arange(self.nfft) - self.nfft // 2) * rate_hz / self.nfft
        return (np.abs(offs) < 0.4 * rate_hz) & (np.abs(offs) > 20e3)

    def process(self, a: np.ndarray, b: np.ndarray | None, lo_hz: float, rate_hz: float, st: dict) -> dict:
        key = (round(lo_hz), round(rate_hz), b is None)
        if key != self.key:
            self.reset()
            self.key = key
        sxx, syy, sxy = self.segment_spectra(a, b)
        if self.p0 is None:
            self.p0, self.p1 = sxx, syy
            self.cxx, self.cyy, self.cxy = sxx, syy, sxy
        else:
            alpha = 1.0 - float(st.get("avg", 0.5))
            self.p0 = self.p0 + alpha * (sxx - self.p0)
            if b is not None:
                self.p1 = self.p1 + alpha * (syy - self.p1)
                beta = 0.15
                self.cxx = self.cxx + beta * (sxx - self.cxx)
                self.cyy = self.cyy + beta * (syy - self.cyy)
                self.cxy = self.cxy + beta * (sxy - self.cxy)
        inner = self.inner_mask(rate_hz)
        d0 = 10 * np.log10(self.p0 + 1e-30)
        d1 = coh = None
        stats = {"floor0": float(np.median(d0[inner]))}
        if b is not None:
            d1 = 10 * np.log10(self.p1 + 1e-30)
            coh = np.abs(self.cxy) ** 2 / np.maximum(self.cxx * self.cyy, 1e-30)
            stats["floor1"] = float(np.median(d1[inner]))
            stats["coh_floor"] = float(np.median(coh[inner]))
        if st.get("marker_hz"):
            stats["marker"] = self._marker(lo_hz, rate_hz, st, d0, d1, coh)
        return {
            "lo_hz": lo_hz,
            "rate_hz": rate_hz,
            "settings": st,
            "psd0": np.round(d0, 1).tolist(),
            "psd1": None if d1 is None else np.round(d1, 1).tolist(),
            "coh": None if coh is None else np.round(coh, 3).tolist(),
            "stats": stats,
        }

    def _marker(self, lo_hz, rate_hz, st, d0, d1, coh) -> dict:
        freqs = lo_hz + (np.arange(self.nfft) - self.nfft // 2) * rate_hz / self.nfft
        f = float(st["marker_hz"])
        half = float(st.get("marker_bw_hz", 10e3)) / 2
        chan = np.abs(freqs - f) <= half
        near = (np.abs(freqs - f) <= 150e3) & (np.abs(freqs - f) > 3 * half)
        if not chan.any() or not near.any():
            return {"freq_hz": f, "out_of_span": True}
        out = {"freq_hz": f}
        for i, d in enumerate((d0, d1)):
            if d is None:
                continue
            lin = 10 ** (d[chan] / 10)
            local_floor = float(np.median(d[near]))
            out[f"peak{i}"] = round(float(np.max(d[chan])), 1)
            out[f"chan_dbfs{i}"] = round(float(10 * np.log10(np.sum(lin) + 1e-30)), 1)
            out[f"local_floor{i}"] = round(local_floor, 1)
            out[f"snr{i}"] = round(float(np.max(d[chan])) - local_floor, 1)
        if coh is not None:
            out["coh"] = round(float(np.max(coh[chan])), 3)
        return out


def level_stats(a: np.ndarray, b: np.ndarray | None) -> dict:
    out = {}
    for i, x in enumerate((a, b)):
        if x is None:
            continue
        f = x.view(np.float32) if x.dtype == np.complex64 else np.concatenate([x.real, x.imag])
        out[f"total{i}"] = float(10 * np.log10(np.mean(f.astype(np.float32) ** 2) * 2 / ADC_FS**2 + 1e-30))
        out[f"peak{i}"] = float(np.max(np.abs(f)) / ADC_FS)
        out[f"clip{i}"] = int(np.count_nonzero(np.abs(f) >= 2047))
    return out


class FrameStore:
    """Latest frame for the web page, plus when a browser last asked for one."""

    def __init__(self):
        self.lock = threading.Lock()
        self.frame: dict | None = None
        self.seq = 0
        self.last_view = 0.0

    def publish(self, frame: dict) -> None:
        with self.lock:
            frame["seq"] = self.seq
            self.seq += 1
            self.frame = frame

    def touch(self) -> None:
        self.last_view = time.monotonic()

    def watched(self) -> bool:
        return time.monotonic() - self.last_view < VIEWER_TIMEOUT_S


def last_exit_path() -> str:
    from gp_logging import repo_log_dir

    return os.path.join(repo_log_dir(), "last_exit.json")


def read_last_exit() -> dict | None:
    try:
        with open(last_exit_path(), encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def write_last_exit(info: dict) -> None:
    path = last_exit_path()
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path + ".tmp", "w", encoding="utf-8") as f:
            json.dump(info, f, indent=1)
        os.replace(path + ".tmp", path)
    except OSError as e:
        _log.warning("could not record exit status in %s: %s", path, e)


class StatusBoard:
    """Startup steps, live readings, recent log lines and config notes for the Status tab."""

    def __init__(self, role: str, phases: tuple[tuple[str, str], ...]):
        self.lock = threading.Lock()
        self.role = role
        self.started = time.time()
        self.phases = [{"id": k, "title": t, "state": "pending", "detail": "", "time": None} for k, t in phases]
        self.live: dict = {}
        self.events: deque = deque(maxlen=150)
        self.config: dict = {"restart_needed": [], "notes": []}
        self.previous_exit = read_last_exit() if role == "trap" else None

    def phase(self, pid: str, state: str, detail: str = "") -> None:
        with self.lock:
            for p in self.phases:
                if p["id"] == pid:
                    p.update(state=state, detail=detail, time=time.time())

    def failed_phase(self) -> dict | None:
        with self.lock:
            for p in self.phases:
                if p["state"] in ("running", "failed"):
                    return dict(p)
        return None

    def set_live(self, **kv) -> None:
        with self.lock:
            self.live.update(kv)
            self.live["updated"] = time.time()

    def add_event(self, level: str, msg: str, when: float | None = None) -> None:
        with self.lock:
            self.events.append({"time": when or time.time(), "level": level, "msg": msg})

    def recent_events(self, n: int = 25) -> list[dict]:
        with self.lock:
            return list(self.events)[-n:]

    def note_config(self, msg: str, *, restart_paths: list[str] | None = None) -> None:
        with self.lock:
            self.config["notes"] = (self.config["notes"] + [{"time": time.time(), "msg": msg}])[-10:]
            for p in restart_paths or ():
                if p not in self.config["restart_needed"]:
                    self.config["restart_needed"].append(p)

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "role": self.role,
                "pid": os.getpid(),
                "started": self.started,
                "now": time.time(),
                "phases": [dict(p) for p in self.phases],
                "live": dict(self.live),
                "events": list(self.events),
                "config": {"restart_needed": list(self.config["restart_needed"]), "notes": list(self.config["notes"])},
                "previous_exit": self.previous_exit,
            }


class BoardLogHandler(logging.Handler):
    """Copies the trap's INFO+ log lines (except the per-block status line) to the Status tab."""

    def __init__(self, board: StatusBoard):
        super().__init__(logging.INFO)
        self.board = board

    def emit(self, record: logging.LogRecord) -> None:
        try:
            msg = record.getMessage()
            if msg.startswith("blk seq="):
                return
            self.board.add_event(record.levelname, msg, record.created)
        except Exception:
            pass


def tailnet_ipv4() -> str | None:
    """This node's Tailscale IPv4 address, or None while Tailscale is down."""
    try:
        out = subprocess.run(["tailscale", "ip", "-4"], capture_output=True, text=True, timeout=3).stdout
        for tok in out.split():
            try:
                if ipaddress.ip_address(tok) in TAILNET:
                    return tok
            except ValueError:
                continue
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr", "show"], capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    for line in out.splitlines():
        parts = line.split()
        if "inet" in parts:
            addr = parts[parts.index("inet") + 1].split("/")[0]
            try:
                if ipaddress.ip_address(addr) in TAILNET:
                    return addr
            except ValueError:
                continue
    return None


def resolve_bind(names: list[str]) -> tuple[list[str], list[str]]:
    """(addresses to listen on, names not resolvable yet) for ``monitor.bind`` entries."""
    if "all" in names:
        return ["0.0.0.0"], []
    addrs: list[str] = []
    waiting: list[str] = []
    for name in names:
        if name == "localhost":
            addr = "127.0.0.1"
        elif name == "tailnet":
            addr = tailnet_ipv4()
            if addr is None:
                waiting.append(name)
                continue
        else:
            addr = name
        if addr not in addrs:
            addrs.append(addr)
    return addrs, waiting


class WebServer:
    """One HTTP server per listen address; rebinds on config changes and waits for Tailscale."""

    def __init__(self, src):
        self.src = src
        self.lock = threading.Lock()
        self.servers: dict[str, ThreadingHTTPServer] = {}
        self.names: list[str] = []
        self.port = 0
        self.waiting: list[str] = []
        self.errors: dict[str, str] = {}
        self._retry: threading.Thread | None = None

    def apply(self, names: list[str], port: int) -> None:
        with self.lock:
            self.names, self.port = list(names), int(port)
            want, self.waiting = resolve_bind(self.names) if self.port > 0 else ([], [])
            self.errors = {}
            for addr in list(self.servers):
                if addr not in want or self.servers[addr].server_address[1] != self.port:
                    self._close(addr)
            for addr in want:
                if addr not in self.servers:
                    self._open(addr)
            if self.waiting and (self._retry is None or not self._retry.is_alive()):
                self._retry = threading.Thread(target=self._retry_loop, name="rx_monitor_bind", daemon=True)
                self._retry.start()
        for name in self.waiting:
            _log.warning("monitor: no %s address yet; will listen there once it appears", name)

    def _open(self, addr: str) -> None:
        try:
            srv = ThreadingHTTPServer((addr, self.port), make_handler(self.src))
        except OSError as e:
            self.errors[addr] = str(e)
            _log.warning("monitor: cannot listen on %s:%d (%s)", addr, self.port, e)
            return
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, name=f"rx_monitor_http_{addr}", daemon=True).start()
        self.servers[addr] = srv
        _log.info("monitor listening on http://%s:%d/", addr, self.port)

    def _close(self, addr: str) -> None:
        srv = self.servers.pop(addr)
        threading.Thread(target=lambda: (srv.shutdown(), srv.server_close()), daemon=True).start()

    def _retry_loop(self) -> None:
        while True:
            time.sleep(TAILNET_RETRY_S)
            with self.lock:
                if not self.waiting:
                    return
                names, port = self.names, self.port
            self.apply(names, port)

    def close(self) -> None:
        with self.lock:
            self.waiting = []
            for addr in list(self.servers):
                srv = self.servers.pop(addr)
                srv.shutdown()
                srv.server_close()

    def describe(self) -> dict:
        with self.lock:
            urls = [f"http://{a if a != '0.0.0.0' else socket.gethostname()}:{self.port}/" for a in self.servers]
            return {"bind": list(self.names), "port": self.port, "urls": urls, "waiting": list(self.waiting), "errors": dict(self.errors)}


def note_saved(board: StatusBoard, result: dict, *, trap_running: bool) -> None:
    """Tell the Status/Config tabs what a saved change needs."""
    a = result.get("apply", {})
    if a.get("next_recording"):
        board.note_config("Used from the next recording processed: " + ", ".join(a["next_recording"]))
    if a.get("monitor"):
        board.note_config("Web monitor address/port changed: " + ", ".join(a["monitor"]))
    if trap_running:
        if a.get("live"):
            board.note_config("Applying at the next idle moment (no recording open): " + ", ".join(a["live"]))
        if a.get("restart"):
            board.note_config("Needs a receiver restart: " + ", ".join(a["restart"]), restart_paths=a["restart"])
    else:
        trap = a.get("live", []) + a.get("restart", [])
        if trap:
            board.note_config("Saved; the receiver reads these when it starts (this standalone monitor does not use them): " + ", ".join(trap))


class Monitor:
    """Standalone mode: owns the radio through IIO and lets the page retune it."""

    passive = False
    board: StatusBoard | None = None
    editor = None
    web: WebServer | None = None

    def config_saved(self, result: dict, cfg: dict) -> None:
        note_saved(self.board, result, trap_running=False)

    def request_restart(self) -> bool:
        return False

    def __init__(self, uri: str, lo_hz: float, rate_hz: float, gain_db: float, nfft: int):
        import adi

        self.sdr = adi.ad9361(uri=uri)
        s = self.sdr
        self.saved = {
            "rx_lo": s.rx_lo,
            "sample_rate": s.sample_rate,
            "rx_rf_bandwidth": s.rx_rf_bandwidth,
            "gain_control_mode_chan0": s.gain_control_mode_chan0,
            "gain_control_mode_chan1": s.gain_control_mode_chan1,
            "rx_hardwaregain_chan0": s.rx_hardwaregain_chan0,
            "rx_hardwaregain_chan1": s.rx_hardwaregain_chan1,
        }
        self.analyzer = Analyzer(nfft)
        s.rx_enabled_channels = [0, 1]
        s.rx_buffer_size = nfft * 16
        self.settings = {
            "lo_hz": float(lo_hz),
            "rate_hz": float(rate_hz),
            "gain0": float(gain_db),
            "gain1": float(gain_db),
            "agc": "manual",
            "avg": 0.5,
            "marker_hz": None,
            "marker_bw_hz": 10_000.0,
        }
        self._apply_radio(self.settings)
        self.store = FrameStore()
        self.lock = threading.Lock()
        self.pending: dict = {}
        self.sweep_request = False
        self.sweep_result: dict | None = None
        self.stop = threading.Event()

    def _apply_radio(self, st: dict) -> None:
        s = self.sdr
        s.sample_rate = int(st["rate_hz"])
        s.rx_rf_bandwidth = int(st["rate_hz"])
        s.rx_lo = int(st["lo_hz"])
        s.gain_control_mode_chan0 = st["agc"]
        s.gain_control_mode_chan1 = st["agc"]
        if st["agc"] == "manual":
            s.rx_hardwaregain_chan0 = st["gain0"]
            s.rx_hardwaregain_chan1 = st["gain1"]
        self._flush = 2

    def restore(self) -> None:
        s = self.sdr
        try:
            s.rx_destroy_buffer()
        except Exception:
            pass
        for k in ("sample_rate", "rx_rf_bandwidth", "rx_lo", "gain_control_mode_chan0", "gain_control_mode_chan1"):
            setattr(s, k, self.saved[k])
        if self.saved["gain_control_mode_chan0"] == "manual":
            s.rx_hardwaregain_chan0 = self.saved["rx_hardwaregain_chan0"]
        if self.saved["gain_control_mode_chan1"] == "manual":
            s.rx_hardwaregain_chan1 = self.saved["rx_hardwaregain_chan1"]

    def update(self, changes: dict) -> dict:
        changes = {k: v for k, v in changes.items() if k in DISPLAY_KEYS | RADIO_KEYS}
        with self.lock:
            self.pending.update(changes)
        return changes

    def request_sweep(self) -> bool:
        with self.lock:
            self.sweep_request = True
            self.sweep_result = None
        return True

    def sweep_status(self) -> dict | None:
        with self.lock:
            return {"pending": True} if self.sweep_request else self.sweep_result

    def _read(self) -> tuple[np.ndarray, np.ndarray]:
        while self._flush > 0:
            self.sdr.rx()
            self._flush -= 1
        a, b = self.sdr.rx()
        return a, b

    def _rssi(self) -> tuple[str, str]:
        out = []
        for ch in ("voltage0", "voltage1"):
            try:
                out.append(self.sdr._ctrl.find_channel(ch, False).attrs["rssi"].value)
            except Exception:
                out.append("?")
        return out[0], out[1]

    def _gain_sweep(self, st: dict) -> dict:
        s = self.sdr
        an = self.analyzer
        inner = an.inner_mask(st["rate_hz"])
        rows = []
        for g in SWEEP_GAINS:
            s.gain_control_mode_chan0 = "manual"
            s.gain_control_mode_chan1 = "manual"
            s.rx_hardwaregain_chan0 = g
            s.rx_hardwaregain_chan1 = g
            time.sleep(0.25)
            self._flush = 8
            sxx = syy = sxy = None
            for _ in range(4):
                a, b = self._read()
                x, y, xy = an.segment_spectra(a, b)
                sxx = x if sxx is None else sxx + x
                syy = y if syy is None else syy + y
                sxy = xy if sxy is None else sxy + xy
            coh = np.abs(sxy) ** 2 / np.maximum(sxx * syy, 1e-30)
            lv = level_stats(a, b)
            rows.append({
                "gain": g,
                "floor0": round(float(np.median(10 * np.log10(sxx[inner] / 4 + 1e-30))), 1),
                "floor1": round(float(np.median(10 * np.log10(syy[inner] / 4 + 1e-30))), 1),
                "coh": round(float(np.median(coh[inner])), 3),
                "peak_fs": round(max(lv["peak0"], lv["peak1"]), 3),
            })
        self._apply_radio(st)
        an.reset()
        return {"lo_hz": st["lo_hz"], "rate_hz": st["rate_hz"], "rows": rows, "time": time.time()}

    def run(self) -> None:
        while not self.stop.is_set():
            with self.lock:
                changes, self.pending = self.pending, {}
                do_sweep, self.sweep_request = self.sweep_request, False
            if changes:
                self.settings.update(changes)
                if RADIO_KEYS & changes.keys():
                    try:
                        self._apply_radio(self.settings)
                    except Exception as exc:
                        print(f"radio rejected {changes}: {exc}", file=sys.stderr)
                    self.analyzer.reset()
            st = dict(self.settings)
            if do_sweep:
                try:
                    res = self._gain_sweep(st)
                except Exception as exc:
                    res = {"error": str(exc)}
                with self.lock:
                    self.sweep_result = res
                continue
            try:
                a, b = self._read()
            except Exception as exc:
                print(f"rx error: {exc}", file=sys.stderr)
                time.sleep(0.5)
                continue
            frame = self.analyzer.process(a, b, st["lo_hz"], st["rate_hz"], st)
            frame["stats"].update(level_stats(a, b))
            r0, r1 = self._rssi()
            frame["stats"].update({
                "rssi0": r0,
                "rssi1": r1,
                "gain0": self.sdr.rx_hardwaregain_chan0,
                "gain1": self.sdr.rx_hardwaregain_chan1,
            })
            frame["passive"] = False
            self.store.publish(frame)


class PassiveTap:
    """Read-only monitor fed by guardpolice_client.py with the blocks it already has.

    ``offer`` is called once per iqwire block from the trap's receive loop. With
    no browser on the page it returns after one clock comparison; otherwise it
    hands the block to a worker thread (dropping it if the worker is still busy),
    so the trap never waits on the monitor.
    """

    passive = True
    web: WebServer | None = None

    def __init__(self, board: StatusBoard, editor=None, nfft: int = 2048, segments: int = 16):
        self.analyzer = Analyzer(nfft)
        self.samples = nfft * segments
        self.store = FrameStore()
        self.board = board
        self.editor = editor
        self.settings = {"avg": 0.5, "marker_hz": None, "marker_bw_hz": 10_000.0}
        self.lock = threading.Lock()
        self.slot = None
        self.pending_cfg: tuple[dict, list[str]] | None = None
        self.restart = threading.Event()
        self.ready = threading.Event()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="rx_monitor", daemon=True)
        self.thread.start()

    def config_saved(self, result: dict, cfg: dict) -> None:
        live = result.get("apply", {}).get("live", [])
        if live:
            with self.lock:
                prev = self.pending_cfg[1] if self.pending_cfg else []
                self.pending_cfg = (cfg, prev + [p for p in live if p not in prev])
        note_saved(self.board, result, trap_running=True)

    def take_config(self) -> tuple[dict, list[str]] | None:
        """(new config, live paths) saved since the last call, for the trap's receive loop."""
        if self.pending_cfg is None:
            return None
        with self.lock:
            item, self.pending_cfg = self.pending_cfg, None
        return item

    def request_restart(self) -> bool:
        self.board.note_config("Restart requested from the web page")
        _log.warning("restart requested from the web monitor")
        self.restart.set()
        return True

    def offer(self, iq_rx1: bytes, iq_rx2: bytes | None, lo_hz: float, rate_hz: float, info: dict) -> None:
        if not self.store.watched():
            return
        with self.lock:
            self.slot = (iq_rx1, iq_rx2, float(lo_hz), float(rate_hz), info)
        self.ready.set()

    def update(self, changes: dict) -> dict:
        changes = {k: v for k, v in changes.items() if k in DISPLAY_KEYS}
        with self.lock:
            self.settings.update(changes)
        return changes

    def request_sweep(self) -> bool:
        return False

    def sweep_status(self) -> dict | None:
        return None

    def _run(self) -> None:
        while not self.stop.is_set():
            if not self.ready.wait(0.5):
                continue
            with self.lock:
                item, self.slot = self.slot, None
                st = dict(self.settings)
                self.ready.clear()
            if item is None:
                continue
            iq1, iq2, lo_hz, rate_hz, info = item
            try:
                a = ci16_to_complex(iq1, self.samples)
                b = ci16_to_complex(iq2, self.samples) if iq2 is not None else None
                frame = self.analyzer.process(a, b, lo_hz, rate_hz, st)
                frame["stats"].update(level_stats(ci16_to_complex(iq1), ci16_to_complex(iq2) if iq2 is not None else None))
                frame["stats"].update(info.get("stats", {}))
                frame["trap"] = info.get("trap", {})
                frame["passive"] = True
                self.store.publish(frame)
            except Exception:
                _log.exception("rx monitor frame failed")


def make_handler(src):
    store = src.store

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                try:
                    with open(PAGE_PATH, "rb") as f:
                        body = f.read()
                except OSError:
                    return self.send_error(500, "rx_monitor_page.html missing")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            elif self.path.startswith("/frame"):
                store.touch()
                after = -1
                if "after=" in self.path:
                    try:
                        after = int(self.path.split("after=", 1)[1])
                    except ValueError:
                        pass
                deadline = time.time() + 2.0
                while time.time() < deadline:
                    with store.lock:
                        f = store.frame
                    if f is not None and f["seq"] != after:
                        return self._json(f)
                    time.sleep(0.02)
                self.send_response(204)
                self.end_headers()
            elif self.path == "/sweep":
                self._json(src.sweep_status())
            elif self.path == "/status":
                snap = src.board.snapshot()
                snap["host"] = socket.gethostname()
                snap["web"] = src.web.describe() if src.web else {}
                self._json(snap)
            elif self.path == "/config":
                if src.editor is None:
                    return self._json({"error": "no config file"}, 404)
                try:
                    self._json(src.editor.view())
                except (OSError, ValueError) as e:
                    self._json({"error": f"cannot read config: {e}"}, 500)
            else:
                self.send_error(404)

        def do_POST(self):
            if self.headers.get("X-GP-Monitor") != "1":
                return self._json({"error": "missing X-GP-Monitor header"}, 403)
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return self._json({"error": "bad json"}, 400)
            if self.path == "/set":
                self._json({"ok": True, "applied": src.update(body)})
            elif self.path == "/sweep":
                ok = src.request_sweep()
                self._json({"ok": ok} if ok else {"error": "gain sweep needs the standalone monitor"}, 200 if ok else 409)
            elif self.path == "/config":
                if src.editor is None:
                    return self._json({"error": "no config file"}, 404)
                try:
                    result, new_cfg = src.editor.save(body.get("changes"))
                except (OSError, ValueError) as e:
                    return self._json({"ok": False, "errors": {"": f"cannot save: {e}"}}, 500)
                if new_cfg is not None:
                    _log.info("config saved from the web monitor: %s", ", ".join(result["changed"]))
                    src.config_saved(result, new_cfg)
                    if "monitor" in result["apply"] and src.web is not None:
                        from gp_config import monitor_settings

                        src.web.apply(*monitor_settings(new_cfg))
                        result["web"] = src.web.describe()
                self._json(result)
            elif self.path == "/restart":
                ok = src.request_restart()
                self._json({"ok": True} if ok else {"ok": False, "error": "only the receiver can be restarted from here"}, 200 if ok else 409)
            else:
                self.send_error(404)

    return Handler


def attach_board(board: StatusBoard) -> None:
    logging.getLogger("guardpolice").addHandler(BoardLogHandler(board))


def start_passive(cfg: dict, cfg_path: str | None, *, port: int | None = None) -> PassiveTap | None:
    """Start the trap's monitor (status, config, read-only spectrum); None if it is off or cannot listen."""
    from config_editor import ConfigEditor
    from gp_config import monitor_settings

    try:
        bind, cfg_port = monitor_settings(cfg)
    except ValueError as e:
        _log.warning("%s; web monitor on localhost only", e)
        bind, cfg_port = ["localhost"], 8780
    port = cfg_port if port is None else int(port)
    if port <= 0:
        _log.info("web monitor off (monitor.port 0)")
        return None
    board = StatusBoard("trap", TRAP_PHASES)
    attach_board(board)
    tap = PassiveTap(board, ConfigEditor(cfg_path) if cfg_path else None)
    tap.web = WebServer(tap)
    tap.web.apply(bind, port)
    w = tap.web.describe()
    if not w["urls"] and not w["waiting"]:
        _log.warning("web monitor could not listen on %s port %d", ", ".join(bind), port)
        tap.stop.set()
        return None
    return tap


def main() -> int:
    from config_editor import ConfigEditor
    from gp_config import add_config_argument, apply_config_arg, load_config

    ap = argparse.ArgumentParser(description="Live spectrum/waterfall RX troubleshooting monitor (web UI)")
    ap.add_argument("--uri", default=None, help="IIO URI (default: ip:<pluto.host> from config)")
    ap.add_argument("--lo-mhz", type=float, default=None, help="RX LO in MHz (default: the trap's LO for the config's listen frequencies)")
    ap.add_argument("--rate", type=float, default=None, help="sample rate in S/s (default: pluto.sample_rate_hz)")
    ap.add_argument("--gain", type=float, default=None, help="manual RX gain for both channels in dB (default: pluto.gain_db)")
    ap.add_argument("--fft", type=int, default=2048, help="FFT size")
    ap.add_argument("--bind", default=None, help="comma-separated localhost / tailnet / all / IP addresses (default: monitor.bind, else localhost)")
    ap.add_argument("--port", type=int, default=None, help="web port (default: monitor.port, else 8780)")
    ap.add_argument("--force", action="store_true", help="start even if a trap/calibration process is running")
    add_config_argument(ap)
    args = ap.parse_args()

    try:
        cfg_path = apply_config_arg(args)
        defaults = radio_defaults(load_config(cfg_path))
    except (OSError, ValueError) as e:
        print(f"cannot read config: {e}", file=sys.stderr)
        return 2
    uri = args.uri or defaults["uri"]
    rate = float(args.rate or defaults["rate_hz"])
    gain = float(args.gain if args.gain is not None else defaults["gain_db"])
    lo_hz = args.lo_mhz * 1e6 if args.lo_mhz is not None else defaults["lo_hz"]
    port = int(args.port or defaults["port"])
    bind = [b.strip() for b in args.bind.split(",") if b.strip()] if args.bind else defaults["bind"]

    hits = conflicting_processes()
    if hits and not args.force:
        print(
            "The radio is in use by:\n  " + "\n  ".join(hits)
            + "\nIts built-in monitor is on monitor.port (default 8780) of this node."
            + "\nStop it first for full control (or pass --force).",
            file=sys.stderr,
        )
        return 2

    def _interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)

    print(f"config {cfg_path}")
    print(f"Connecting to {uri} (LO {lo_hz / 1e6:.3f} MHz, {rate / 1e6:.3f} MS/s, gain {gain:g} dB) ...")
    board = StatusBoard("standalone", STANDALONE_PHASES)
    attach_board(board)
    mon = Monitor(uri, lo_hz, rate, gain, args.fft)
    board.phase("radio", "ok", uri)
    mon.board = board
    mon.editor = ConfigEditor(cfg_path)
    if args.lo_mhz is None:
        mon.settings["marker_hz"] = defaults["marker_hz"]
    worker = threading.Thread(target=mon.run, daemon=True)
    worker.start()
    mon.web = WebServer(mon)
    mon.web.apply(bind, port)
    w = mon.web.describe()
    if not w["urls"] and not w["waiting"]:
        print(f"cannot listen on {', '.join(bind)} port {port}: {w['errors']}", file=sys.stderr)
        mon.stop.set()
        worker.join(timeout=3)
        mon.restore()
        return 2
    print("RX monitor on " + "  ".join(w["urls"]) + (f"  (waiting for {', '.join(w['waiting'])})" if w["waiting"] else ""))
    print("Ctrl-C to stop and restore radio settings")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        mon.stop.set()
        worker.join(timeout=3)
        mon.web.close()
        mon.restore()
        print("Radio settings restored.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
