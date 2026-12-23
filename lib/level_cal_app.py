#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Localhost GUI for per-site received-level calibration.

  python3 lib/level_cal_app.py -c ./config_pluto.json
  then open http://127.0.0.1:8765/
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, urlparse

from gp_config import add_config_argument, apply_config_arg, load_config, pluto_gain_db
from gp_logging import configure_logging
from level_cal import (
    local_adsb_available,
    DEFAULT_MAX_DWELL_S,
    DEFAULT_MIN_LEVEL_SPAN_DB,
    DEFAULT_MIN_TRANSMISSIONS,
    append_log,
    apply_label,
    audio_to_pcm16_wav,
    default_sessions_root,
    find_transmission,
    fit_level_model,
    import_recordings,
    load_session,
    new_session,
    public_state,
    refresh_freq_coverage,
    save_session,
    scan_processed,
    snapshot_new_captures,
    suggest_gain_change,
    write_session_config,
)

_log = logging.getLogger("guardpolice.level_cal_app")
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_CLIENT_DIR = os.path.dirname(_THIS_DIR)
_HTML_PATH = os.path.join(_THIS_DIR, "level_cal.html")


def _read_json_body(handler: BaseHTTPRequestHandler) -> dict[str, Any]:
    n = int(handler.headers.get("Content-Length") or 0)
    if n <= 0:
        return {}
    raw = handler.rfile.read(n)
    if not raw:
        return {}
    obj = json.loads(raw.decode("utf-8"))
    return obj if isinstance(obj, dict) else {}


def site_from_config(cfg: dict[str, Any]) -> dict[str, Any] | None:
    upload = cfg.get("upload") if isinstance(cfg.get("upload"), dict) else {}
    pos = (upload or {}).get("dev_position")
    if not isinstance(pos, dict):
        return None
    try:
        return {
            "lat": float(pos["lat"]),
            "lon": float(pos["lon"]),
            "alt_m": float(pos["alt_m"]) if pos.get("alt_m") is not None else None,
        }
    except (KeyError, TypeError, ValueError):
        return None


def radio_busy() -> str | None:
    try:
        out = subprocess.check_output(["ps", "-eo", "pid,args"], text=True)
    except (OSError, subprocess.CalledProcessError):
        return None
    for line in out.splitlines():
        if "guardpolice_client.py" in line and "level_cal_app.py" not in line:
            return line.strip()
    return None


class CalApp:
    def __init__(self, *, config_path: str, host: str, port: int, auto_gain: bool = False) -> None:
        self.config_path = os.path.abspath(config_path)
        self.host = host
        self.port = port
        self.auto_gain = bool(auto_gain)
        self.lock = threading.RLock()
        self.session: dict[str, Any] | None = None
        self.worker: threading.Thread | None = None
        self.stop_flag = threading.Event()
        self.skip_flag = threading.Event()
        self.proc: subprocess.Popen[Any] | None = None
        self.base_cfg = load_config(self.config_path)

    def defaults(self) -> dict[str, Any]:
        cfg = self.base_cfg
        upload = cfg.get("upload") if isinstance(cfg.get("upload"), dict) else {}
        freqs = cfg.get("freqs_mhz") if isinstance(cfg.get("freqs_mhz"), list) else []
        if not freqs and cfg.get("freq") is not None:
            freqs = [cfg.get("freq")]
        adsb = cfg.get("dump1090_json_file")
        adsb_ok = local_adsb_available(str(adsb) if adsb else None)
        return {
            "config_path": self.config_path,
            "node_id": (upload or {}).get("node_id") or "",
            "gain_db": pluto_gain_db(cfg),
            "freqs_mhz": freqs or [123.7, 125.35, 126.875],
            "adsb_path": adsb or "",
            "adsb_ok": adsb_ok,
            "adsb_fallback": "opensky",
            "site": site_from_config(cfg),
            "min_transmissions": DEFAULT_MIN_TRANSMISSIONS,
            "min_level_span_db": DEFAULT_MIN_LEVEL_SPAN_DB,
            "max_dwell_s": DEFAULT_MAX_DWELL_S,
            "auto_gain": self.auto_gain,
            "radio_busy": radio_busy(),
            "sessions_root": default_sessions_root(),
        }

    def state(self) -> dict[str, Any]:
        with self.lock:
            extra = {
                "defaults": self.defaults(),
                "capturing": bool(self.worker and self.worker.is_alive()),
            }
            return public_state(self.session, extra)

    def open_session(self, session_dir: str) -> dict[str, Any]:
        session = load_session(session_dir)
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise RuntimeError("stop the current capture before opening another session")
            self.session = session
            if session.get("state") == "capturing":
                session["state"] = "review"
                append_log(session, "session reopened after capture was interrupted")
                save_session(session)
        return session

    def start_capture(self, body: dict[str, Any]) -> dict[str, Any]:
        busy = radio_busy()
        if busy:
            raise RuntimeError(f"radio already in use: {busy}")
        freqs = _parse_freqs(body.get("freqs"))
        if not freqs:
            raise ValueError("enter at least one frequency in MHz")
        config_path = os.path.abspath(str(body.get("config_path") or self.config_path))
        cfg = load_config(config_path)
        self.base_cfg = cfg
        self.config_path = config_path
        gain_db = float(body.get("gain_db") if body.get("gain_db") is not None else pluto_gain_db(cfg))
        adsb_path = str(body.get("adsb_path") or cfg.get("dump1090_json_file") or "").strip() or None
        upload = cfg.get("upload") if isinstance(cfg.get("upload"), dict) else {}
        node_id = str(body.get("node_id") or (upload or {}).get("node_id") or "node")
        stamp = time.strftime("%Y%m%dT%H%M%S")
        session_dir = os.path.join(default_sessions_root(), f"{node_id}_{stamp}")
        session = new_session(
            session_dir=session_dir,
            freqs_mhz=freqs,
            config_path=config_path,
            node_id=node_id,
            gain_db=gain_db,
            adsb_path=adsb_path,
            min_transmissions=int(body.get("min_transmissions") or DEFAULT_MIN_TRANSMISSIONS),
            min_level_span_db=float(body.get("min_level_span_db") or DEFAULT_MIN_LEVEL_SPAN_DB),
            max_dwell_s=float(body.get("max_dwell_s") or DEFAULT_MAX_DWELL_S),
            site=site_from_config(cfg),
        )
        if "auto_gain" in body:
            session["settings"]["auto_gain"] = bool(body.get("auto_gain"))
        else:
            session["settings"]["auto_gain"] = bool(self.auto_gain)
        session["state"] = "capturing"
        append_log(
            session,
            f"capture start freqs={','.join(f'{f:.3f}' for f in freqs)} gain={gain_db:g}"
            + (" auto-gain on" if session["settings"]["auto_gain"] else " auto-gain off"),
        )
        if not local_adsb_available(adsb_path):
            append_log(session, "local ADS-B unavailable; snapshots will use OpenSky")
        save_session(session)
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise RuntimeError("capture already running")
            self.session = session
            self.stop_flag.clear()
            self.skip_flag.clear()
            self.worker = threading.Thread(target=self._capture_loop, daemon=True)
            self.worker.start()
        return session

    def stop_capture(self) -> None:
        self.stop_flag.set()
        self._stop_trap()

    def skip_freq(self) -> None:
        self.skip_flag.set()
        self._stop_trap()

    def _stop_trap(self) -> None:
        proc = self.proc
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.send_signal(signal.SIGTERM)
        except OSError:
            pass

    def _capture_loop(self) -> None:
        session = self.session
        if session is None:
            return
        try:
            for freq_row in session["freqs"]:
                if self.stop_flag.is_set():
                    break
                freq = float(freq_row["mhz"])
                self._run_one_freq(session, freq_row, freq)
            with self.lock:
                session["current_freq_mhz"] = None
                session["freq_started_unix"] = None
                session["state"] = "review"
                append_log(session, "capture finished; review transmissions and label matches")
                save_session(session)
        except Exception as e:
            _log.exception("capture failed")
            with self.lock:
                session["state"] = "review"
                session["error"] = str(e)
                append_log(session, f"capture error: {e}")
                save_session(session)
        finally:
            self._stop_trap()
            self.proc = None

    def _start_trap(self, session: dict[str, Any], freq: float):
        cfg_path = os.path.join(session["session_dir"], "capture_config.json")
        write_session_config(
            self.base_cfg,
            dest_path=cfg_path,
            recordings_dir=os.path.join(session["session_dir"], "recordings"),
            freq_mhz=freq,
            gain_db=float(session["gain_db"]),
            adsb_path=session.get("adsb_path"),
        )
        cmd = [
            sys.executable,
            os.path.join(_CLIENT_DIR, "guardpolice_client.py"),
            "-c",
            cfg_path,
            "--freq-mhz",
            f"{freq:.6f}",
            "--gain",
            str(session["gain_db"]),
        ]
        env = os.environ.copy()
        env["GUARDPOLICE_CONFIG"] = cfg_path
        log_path = os.path.join(session["session_dir"], f"trap_{int(round(freq * 1e6))}.log")
        log_f = open(log_path, "a", encoding="utf-8")
        self.proc = subprocess.Popen(
            cmd,
            cwd=_CLIENT_DIR,
            env=env,
            stdout=log_f,
            stderr=subprocess.STDOUT,
        )
        return log_f

    def _maybe_adjust_gain(self, session: dict[str, Any], freq: float) -> bool:
        settings = session.get("settings") or {}
        if not settings.get("auto_gain", False):
            return False
        decision = suggest_gain_change(session.get("transmissions") or [], float(session["gain_db"]))
        if not decision:
            return False
        new_gain = float(decision["gain_db"])
        with self.lock:
            session["gain_db"] = new_gain
            append_log(session, decision["reason"])
            save_session(session)
        self._stop_trap()
        if self.proc is not None:
            try:
                self.proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.proc = None
        time.sleep(1.0)
        return True

    def _run_one_freq(self, session: dict[str, Any], freq_row: dict[str, Any], freq: float) -> None:
        self.skip_flag.clear()
        settings = session["settings"]
        started = time.time()
        with self.lock:
            freq_row["status"] = "capturing"
            freq_row["message"] = "parking"
            session["current_freq_mhz"] = freq
            session["freq_started_unix"] = started
            append_log(session, f"parked on {freq:.3f} MHz at gain {float(session['gain_db']):g} dB")
            save_session(session)
        log_f = None
        try:
            while True:
                log_f = self._start_trap(session, freq)
                gain_restart = False
                while True:
                    if self.proc is None or self.proc.poll() is not None:
                        with self.lock:
                            code = None if self.proc is None else self.proc.returncode
                            append_log(session, f"trap exited on {freq:.3f} MHz code={code}")
                            save_session(session)
                        break
                    with self.lock:
                        snapshot_new_captures(session)
                        scan_processed(session)
                        cov = refresh_freq_coverage(session, freq)
                        elapsed = time.time() - started
                        freq_row["message"] = (
                            f"{cov['n']} tx, span {cov['level_span_db']:.1f} dB, "
                            f"{cov['level_bins']} level bins, gain {float(session['gain_db']):g} dB, {elapsed:.0f}s"
                        )
                        save_session(session)
                    if self.stop_flag.is_set() or self.skip_flag.is_set():
                        self._stop_trap()
                    elif cov["enough"]:
                        with self.lock:
                            append_log(session, f"{freq:.3f} MHz has enough level diversity")
                            save_session(session)
                        self._stop_trap()
                    elif elapsed >= float(settings.get("max_dwell_s") or DEFAULT_MAX_DWELL_S):
                        if freq_row.get("status") == "capturing" and not freq_row.get("dwell_logged"):
                            with self.lock:
                                freq_row["dwell_logged"] = True
                                append_log(session, f"{freq:.3f} MHz dwell limit reached")
                                save_session(session)
                        self._stop_trap()
                    elif self._maybe_adjust_gain(session, freq):
                        gain_restart = True
                        break
                    if self.proc is not None and self.proc.poll() is not None:
                        break
                    time.sleep(0.5)
                if log_f is not None:
                    log_f.close()
                    log_f = None
                if gain_restart and not self.stop_flag.is_set() and not self.skip_flag.is_set():
                    continue
                break
            deadline = time.time() + 45.0
            while time.time() < deadline:
                with self.lock:
                    snapshot_new_captures(session)
                    added = scan_processed(session)
                    save_session(session)
                if added == 0 and not _pending_captures(session):
                    break
                time.sleep(0.5)
        finally:
            if self.proc and self.proc.poll() is None:
                self._stop_trap()
                try:
                    self.proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
            if log_f is not None:
                log_f.close()
            with self.lock:
                snapshot_new_captures(session)
                scan_processed(session)
                cov = refresh_freq_coverage(session, freq)
                if cov["enough"]:
                    freq_row["status"] = "done"
                    freq_row["message"] = "enough transmissions and level spread"
                else:
                    freq_row["status"] = "incomplete"
                    freq_row["message"] = (
                        f"stopped with {cov['n']} tx, span {cov['level_span_db']:.1f} dB"
                    )
                save_session(session)
            self.proc = None


def _pending_captures(session: dict[str, Any]) -> bool:
    cap = os.path.join(session["session_dir"], "recordings", "captures")
    rec = os.path.join(session["session_dir"], "recordings")
    if not os.path.isdir(cap):
        return False
    known = {tx.get("id") for tx in session.get("transmissions") or []}
    for fn in os.listdir(cap):
        if not fn.endswith("_rx.json"):
            continue
        # processed products use the GNSS pulse stem, not always the open_t0 stem
        rx_path = os.path.join(cap, fn)
        try:
            with open(rx_path, encoding="utf-8") as f:
                rx = json.load(f)
        except (OSError, json.JSONDecodeError):
            return True
        pulse = rx.get("gnss_pulse_filename_anchor_unix_s") or rx.get("t0_gps")
        if pulse is None:
            return True
        tx_id = str(int(pulse))
        if tx_id not in known:
            # still processing, or processing skipped a short slice
            proc = rx.get("process_recording")
            if isinstance(proc, dict):
                # processed but maybe no emit for this channel
                continue
            return True
    # also wait if a full-rate wav exists without rx sidecar
    for fn in os.listdir(cap):
        if fn.endswith(".wav") and not os.path.isfile(os.path.join(cap, fn[:-4] + "_rx.json")):
            return True
    return False


def _parse_freqs(raw: Any) -> list[float]:
    if isinstance(raw, list):
        parts = raw
    else:
        text = str(raw or "").replace(";", ",").replace(" ", ",")
        parts = [p for p in text.split(",") if p.strip()]
    out: list[float] = []
    for p in parts:
        f = float(p)
        if f <= 0:
            raise ValueError(f"invalid frequency {p}")
        if f not in out:
            out.append(f)
    return out


def make_handler(app: CalApp) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:
            _log.info("%s - " + fmt, self.address_string(), *args)

        def _send(self, code: int, body: bytes, content_type: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code: int, obj: Any) -> None:
            self._send(code, json.dumps(obj).encode("utf-8"), "application/json")

        def do_GET(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            if parsed.path in ("/", "/index.html"):
                with open(_HTML_PATH, "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
                return
            if parsed.path == "/api/state":
                self._json(200, app.state())
                return
            if parsed.path == "/api/audio":
                qs = parse_qs(parsed.query)
                tx_id = (qs.get("id") or [""])[0]
                with app.lock:
                    session = app.session
                    tx = find_transmission(session, tx_id) if session else None
                if not tx or not tx.get("audio_path") or not os.path.isfile(tx["audio_path"]):
                    self._json(404, {"error": "audio not found"})
                    return
                try:
                    wav = audio_to_pcm16_wav(tx["audio_path"])
                except Exception as e:
                    self._json(500, {"error": str(e)})
                    return
                self._send(200, wav, "audio/wav")
                return
            if parsed.path == "/api/output":
                with app.lock:
                    session = app.session
                    cal = (session or {}).get("calibration")
                if not cal:
                    self._json(404, {"error": "no calibration output yet"})
                    return
                self._send(
                    200,
                    json.dumps(cal, indent=2).encode("utf-8"),
                    "application/json",
                )
                return
            self._json(404, {"error": "not found"})

        def do_POST(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            try:
                body = _read_json_body(self)
            except json.JSONDecodeError:
                self._json(400, {"error": "invalid JSON"})
                return
            try:
                if parsed.path == "/api/start":
                    session = app.start_capture(body)
                    self._json(200, public_state(session, {"defaults": app.defaults()}))
                    return
                if parsed.path == "/api/stop":
                    app.stop_capture()
                    self._json(200, app.state())
                    return
                if parsed.path == "/api/skip":
                    app.skip_freq()
                    self._json(200, app.state())
                    return
                if parsed.path == "/api/open":
                    session = app.open_session(str(body.get("session_dir") or ""))
                    self._json(200, public_state(session, {"defaults": app.defaults()}))
                    return
                if parsed.path == "/api/import":
                    with app.lock:
                        session = app.session
                        if session is None:
                            session_dir = str(body.get("session_dir") or "")
                            if session_dir:
                                session = load_session(session_dir)
                                app.session = session
                            else:
                                raise RuntimeError("open or start a session before importing")
                        n = import_recordings(session, str(body.get("recordings_dir") or ""))
                        session["state"] = "review"
                        save_session(session)
                    self._json(200, {"imported": n, **app.state()})
                    return
                if parsed.path == "/api/label":
                    with app.lock:
                        if app.session is None:
                            raise RuntimeError("no session")
                        tx = apply_label(
                            app.session,
                            str(body.get("id") or ""),
                            hex_id=body.get("hex"),
                            unmatched=bool(body.get("unmatched")),
                        )
                    self._json(200, {"transmission": tx, **app.state()})
                    return
                if parsed.path == "/api/fit":
                    with app.lock:
                        if app.session is None:
                            raise RuntimeError("no session")
                        result = fit_level_model(app.session)
                    self._json(200, {"calibration": result, **app.state()})
                    return
            except Exception as e:
                self._json(400, {"error": str(e)})
                return
            self._json(404, {"error": "not found"})

    return Handler


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Level calibration localhost GUI")
    add_config_argument(p)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--session", default=None, help="Open an existing session directory")
    p.add_argument(
        "--auto-gain",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Adjust RX gain during capture. Default is --no-auto-gain.",
    )
    args = p.parse_args(argv)
    configure_logging()
    cfg_path = apply_config_arg(args)
    if not os.path.isfile(cfg_path):
        fallback = os.path.join(_CLIENT_DIR, "config_pluto.json")
        if os.path.isfile(fallback):
            cfg_path = fallback
        else:
            _log.error("config not found: %s", cfg_path)
            return 2
    app = CalApp(config_path=cfg_path, host=args.host, port=args.port, auto_gain=bool(args.auto_gain))
    if args.session:
        app.open_session(args.session)
    httpd = ThreadingHTTPServer((args.host, args.port), make_handler(app))
    _log.info("level calibration GUI http://%s:%d/", args.host, args.port)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.stop_capture()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
