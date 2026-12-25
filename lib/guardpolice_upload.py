#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Multipart POST to GuardPolice POST /v1/captures (see openapi_upload.json)."""

from __future__ import annotations

import contextlib
import json
import logging
import os
import shutil
import subprocess
import sys
import uuid
import wave
from datetime import datetime, timezone
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import urljoin
from urllib.request import Request, urlopen

from gp_config import CLIENT_DIR

_log = logging.getLogger(__name__)


def _ensure_root_logging() -> None:
    if not logging.getLogger().handlers:
        from gp_logging import configure_logging

        configure_logging()


def _upload_config(cfg: dict[str, Any]) -> dict[str, Any]:
    u = cfg.get("upload")
    if not isinstance(u, dict):
        return {}
    return u


def _cleanup_config(cfg: dict[str, Any]) -> dict[str, Any]:
    c = cfg.get("cleanup")
    if not isinstance(c, dict):
        return {}
    return c


def min_upload_duration_s(cfg: dict[str, Any] | None) -> float | None:
    """Minimum channel duration that may be uploaded, or None when the gate is off.

    ``upload.min_duration_s`` unset, null, or 0 leaves every capture eligible.
    A bad value is ignored so a typo cannot drop every upload.
    """
    raw = _upload_config(cfg or {}).get("min_duration_s")
    if raw is None or raw == "":
        return None
    try:
        val = float(raw)
    except (TypeError, ValueError):
        _log.warning("upload.min_duration_s %r is not a number; ignoring", raw)
        return None
    if val != val or val <= 0.0:  # NaN or non-positive
        if val != val or val < 0.0:
            _log.warning("upload.min_duration_s %r is not usable; ignoring", raw)
        return None
    return val


def wav_duration_s(path: str) -> float | None:
    """Duration of a PCM WAV, or None if it cannot be read."""
    try:
        with wave.open(path, "rb") as w:
            rate = int(w.getframerate())
            if rate <= 0:
                return None
            return float(w.getnframes()) / float(rate)
    except (OSError, wave.Error, EOFError):
        return None


def _ts_to_iso8601_utc(t: float) -> str:
    """UTC ISO-8601 with sub-second digits (microsecond resolution from POSIX time)."""
    return (
        datetime.fromtimestamp(t, tz=timezone.utc)
        .isoformat(timespec="microseconds")
        .replace("+00:00", "Z")
    )


def _center_freq_hz_from_config(cfg: dict[str, Any]) -> int:
    """Legacy single-freq configs use ``freq`` (MHz); multi-freq uses ``freqs_mhz``."""
    if cfg.get("freq") is not None:
        try:
            mhz = float(cfg.get("freq"))
        except (TypeError, ValueError):
            mhz = 0.0
        if mhz > 0:
            return int(round(mhz * 1e6))
    raw = cfg.get("freqs_mhz")
    if isinstance(raw, (list, tuple)) and raw:
        try:
            mhz = float(raw[0])
        except (TypeError, ValueError):
            mhz = 0.0
        if mhz > 0:
            return int(round(mhz * 1e6))
    return 0


def _resolve_center_freq_hz(
    cfg: dict[str, Any], center_freq_hz: float | int | None
) -> int:
    if center_freq_hz is not None:
        try:
            hz = int(round(float(center_freq_hz)))
        except (TypeError, ValueError):
            hz = 0
        if hz >= 1:
            return hz
    hz = _center_freq_hz_from_config(cfg)
    if hz < 1:
        raise ValueError(
            "center_freq_hz is required (pass channel freq, or set config "
            "freq / freqs_mhz)"
        )
    return hz


def dump1090_json_to_adsb_snapshot(path: str | None) -> list[dict[str, Any]] | None:
    if not path or not os.path.isfile(path):
        return None
    try:
        with open(path) as f:
            raw = json.load(f)
    except (OSError, json.JSONDecodeError):
        return None
    ac_list = raw.get("aircraft")
    if not isinstance(ac_list, list) or not ac_list:
        return None
    rows: list[dict[str, Any]] = []
    for a in ac_list:
        if not isinstance(a, dict):
            continue
        lat, lon = a.get("lat"), a.get("lon")
        # dump1090 / readsb: barometric/geom altitudes are in feet; convert to metres for the API
        alt_raw = a.get("alt_baro", a.get("alt_geom"))
        alt_m: float | None
        if alt_raw is None or alt_raw == "ground":
            alt_m = None
        else:
            try:
                feet = float(alt_raw)
            except (TypeError, ValueError):
                alt_m = None
            else:
                alt_m = feet * 0.3048
        fl = a.get("flight")
        if isinstance(fl, str):
            tail = fl.strip() or None
        else:
            tail = None
        hdg = a.get("track", a.get("mag_heading"))
        try:
            heading_deg = float(hdg) if hdg is not None else None
        except (TypeError, ValueError):
            heading_deg = None
        try:
            speed_knots = float(a["gs"]) if a.get("gs") is not None else None
        except (TypeError, ValueError, KeyError):
            speed_knots = None
        row: dict[str, Any] = {
            "hex": a.get("hex"),
            "tail": tail,
            "lat": float(lat) if lat is not None else None,
            "lon": float(lon) if lon is not None else None,
            "alt_m": alt_m,
            "heading_deg": heading_deg,
            "speed_knots": speed_knots,
        }
        if any(v is not None for v in row.values()):
            rows.append(row)
    return rows or None


def _wav_to_mp3_ffmpeg(wav_path: str, mp3_path: str) -> None:
    if not shutil.which("ffmpeg"):
        raise RuntimeError("ffmpeg not found in PATH; required for MP3 upload")
    cmd = [
        "ffmpeg",
        "-y",
        "-i",
        wav_path,
        "-codec:a",
        "libmp3lame",
        "-qscale:a",
        "2",
        mp3_path,
    ]
    r = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
    )
    if r.returncode != 0:
        raise RuntimeError(
            f"ffmpeg failed ({r.returncode}): {r.stderr or r.stdout or 'no output'}"
        )


def _build_multipart(
    metadata: dict[str, Any],
    iq_path: str,
    audio_path: str,
    iq_rx2_path: str | None = None,
) -> tuple[bytes, str]:
    """
    Multipart body with three parts: ``metadata`` (JSON form value), ``iq``
    (channel I/Q WAV — stereo I/Q at channel_out_rate_hz), and ``audio``
    (MP3 of the demod audio for streaming/preview). With upload.send_rx2, a
    fourth ``iq_rx2`` diagnostic part (RX2 channel I/Q, same rate/length as ``iq``).
    """
    boundary = f"----WebKitFormBoundary{uuid.uuid4().hex}"
    crlf = b"\r\n"
    bnd = boundary.encode("ascii")
    out = bytearray()

    def add_field(
        name: str, data: bytes, content_type: str | None, filename: str | None
    ) -> None:
        out.extend(b"--" + bnd + crlf)
        if filename is None:
            disp = f'form-data; name="{name}"'
        else:
            disp = f'form-data; name="{name}"; filename="{filename}"'
        out.extend(f"Content-Disposition: {disp}\r\n".encode("utf-8"))
        if content_type:
            out.extend(f"Content-Type: {content_type}\r\n".encode("ascii"))
        out.extend(crlf)
        out.extend(data)
        out.extend(crlf)

    # No filename: this part must be a normal form *value* (str), not UploadFile. The ingest
    # server should use `metadata: str = Form()` and CaptureIngestMetadata.model_validate_json(metadata)
    # (or read a JSON UploadFile in the handler, but then the route must not type it as
    # CaptureIngestMetadata in the function signature for automatic validation).
    add_field(
        "metadata",
        json.dumps(metadata, separators=(",", ":"), ensure_ascii=False).encode("utf-8"),
        "application/json",
        None,
    )
    with open(iq_path, "rb") as f:
        iq_data = f.read()
    add_field("iq", iq_data, "audio/wav", os.path.basename(iq_path) or "iq.wav")
    with open(audio_path, "rb") as f:
        mp3_data = f.read()
    add_field("audio", mp3_data, "audio/mpeg", os.path.basename(audio_path) or "audio.mp3")
    if iq_rx2_path:
        with open(iq_rx2_path, "rb") as f:
            rx2_data = f.read()
        add_field("iq_rx2", rx2_data, "audio/wav", os.path.basename(iq_rx2_path) or "iq_rx2.wav")
    out.extend(b"--" + bnd + b"--" + crlf)
    return bytes(out), boundary


def _dev_position_override(up: dict[str, Any]) -> tuple[float, float, float] | None:
    """
    Optional ``upload.dev_position`` stand-in for the live GPS fix.

    Ignored unless ``enabled`` is true. When enabled, lat, lon, and alt_m are
    all required and replace the NMEA position for this upload.
    """
    raw = up.get("dev_position")
    if not isinstance(raw, dict) or not raw.get("enabled"):
        return None
    lat, lon, alt_m = raw.get("lat"), raw.get("lon"), raw.get("alt_m")
    if lat is None or lon is None or alt_m is None:
        raise ValueError(
            "upload.dev_position.enabled requires lat, lon, and alt_m"
        )
    try:
        return float(lat), float(lon), float(alt_m)
    except (TypeError, ValueError) as e:
        raise ValueError("upload.dev_position lat/lon/alt_m must be numbers") from e


def _nmea_position_from_rx_sidecar(
    recording_wav_path: str,
) -> tuple[float, float, float] | None:
    """Receiver lat/lon (GNRMC) and altitude (GGA) stamped when the capture closed."""
    side = os.path.splitext(recording_wav_path)[0] + "_rx.json"
    if not os.path.isfile(side):
        return None
    try:
        with open(side, encoding="utf-8") as f:
            obj = json.load(f)
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(obj, dict):
        return None
    lat, lon, alt_m = obj.get("lat"), obj.get("lon"), obj.get("alt_m")
    if lat is None or lon is None or alt_m is None:
        return None
    try:
        return float(lat), float(lon), float(alt_m)
    except (TypeError, ValueError):
        return None


def _interferometer_from_rx_sidecar(recording_wav_path: str) -> dict[str, Any] | None:
    """Array layout the stream trap stamped at capture close (dual-channel captures only)."""
    side = os.path.splitext(recording_wav_path)[0] + "_rx.json"
    try:
        with open(side, encoding="utf-8") as f:
            obj = json.load(f)
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(obj, dict) or int(obj.get("iq_channels") or 1) != 2:
        return None
    block = obj.get("interferometer")
    return dict(block) if isinstance(block, dict) else None


def _direction_report(
    rx1_wav: str, rx2_wav: str | None, freq_hz: float, interferometer: dict[str, Any] | None
) -> dict[str, Any] | None:
    """This node's direction estimate, or ``None`` (logged) when uncalibrated or rejected."""
    if not rx2_wav or not interferometer:
        return None
    _wip = os.path.join(CLIENT_DIR, "wip")
    if _wip not in sys.path:
        sys.path.append(_wip)
    from aoa_direction import direction_from_wavs

    try:
        direction, reasons = direction_from_wavs(rx1_wav, rx2_wav, float(freq_hz), interferometer)
    except Exception as e:  # never block the TDOA upload on the AOA estimate
        _log.warning("direction estimate failed: %s", e)
        return None
    if direction is None:
        _log.info("no direction reported: %s", ", ".join(reasons))
        return None
    h = direction["hypotheses"]
    _log.info(
        "direction: %d cone(s), half-angle %s ±%.1f° about %.1f°",
        len(h),
        "/".join(f"{x['half_angle_deg']:.1f}" for x in h),
        max(x["sigma_deg"] for x in h),
        h[0]["axis_az_deg"],
    )
    return direction


def post_capture(
    *,
    cfg: dict[str, Any],
    channel_iq_wav: str,
    demod_audio_wav: str,
    iq_start_unix: float,
    adsb_json_path: str | None = None,
    center_freq_hz: float | int | None = None,
    mlat_timing_ok: bool = True,
    lat: float | None = None,
    lon: float | None = None,
    alt_m: float | None = None,
    channel_iq_rx2_wav: str | None = None,
    interferometer: dict[str, Any] | None = None,
    software_delay_s: float | None = None,
    software_chain: str | None = None,
) -> None:
    """
    POST multipart to /v1/captures. Raises on configuration or HTTP error.

    Body parts: ``metadata`` (JSON), ``iq`` (channel stereo I/Q WAV for MLAT),
    ``audio`` (MP3 of the demod audio for playback). With ``channel_iq_rx2_wav`` and a
    calibrated ``interferometer`` block, ``metadata.direction`` carries this node's own
    direction estimate (see ``aoa_direction``). ``upload.send_rx2: true`` additionally uploads
    the RX2 channel I/Q as an ``iq_rx2`` diagnostic part.

    Absolute channel level, the pre-normalize channel peak, RX gain, and peak SNR
    are copied from the processed JSON beside ``channel_iq_wav``. The WAV itself
    stays peak-normalized for correlation.
    """
    _ensure_root_logging()
    up = _upload_config(cfg)
    if not up.get("enabled"):
        return

    base = str(up.get("base_url", "")).rstrip("/")
    if not base:
        raise ValueError("upload.base_url is required when upload.enabled is true")

    if lat is None or lon is None or alt_m is None:
        raise ValueError(
            "receiver lat/lon from a live GNRMC fix and altitude from GGA are required "
            "when upload is enabled, unless upload.dev_position.enabled is true"
        )
    try:
        node = {
            "lat": float(lat),
            "lon": float(lon),
            "alt_m": float(alt_m),
        }
    except (TypeError, ValueError) as e:
        raise ValueError("NMEA lat/lon/alt_m must be numbers") from e
    if up.get("node_id"):
        node["node_id"] = str(up.get("node_id"))
    if software_delay_s is not None:
        from gp_config import rx_delay_section

        rx_delay = rx_delay_section(cfg)
        rx_delay["software_delay_s"] = float(software_delay_s)
        if software_chain:
            rx_delay["software_chain"] = str(software_chain)
        node["rx_delay"] = rx_delay

    have_rx2 = bool(channel_iq_rx2_wav) and os.path.isfile(str(channel_iq_rx2_wav))
    rx2_abs = os.path.abspath(str(channel_iq_rx2_wav)) if have_rx2 and up.get("send_rx2") is True else None

    if not shutil.which("ffmpeg"):
        raise RuntimeError("ffmpeg not found in PATH; MP3 encoding is required for upload")

    freq_hz = _resolve_center_freq_hz(cfg, center_freq_hz)
    direction = _direction_report(channel_iq_wav, channel_iq_rx2_wav, freq_hz, interferometer) if have_rx2 else None

    mp3_path = demod_audio_wav.rsplit(".", 1)[0] + "_upload.mp3"
    _wav_to_mp3_ffmpeg(demod_audio_wav, mp3_path)
    try:
        event_uuid = str(uuid.uuid4())
        metadata: dict[str, Any] = {
            "event_uuid": event_uuid,
            "iq_start_at": _ts_to_iso8601_utc(iq_start_unix),
            "center_freq_hz": int(freq_hz),
            "nodes": [node],
            # False ⇒ server must not discovery-pair / XCOR this capture (single-site only).
            "mlat_timing_ok": bool(mlat_timing_ok),
        }
        if direction is not None:
            metadata["direction"] = direction
        if rx2_abs is not None:
            metadata["capture_format_version"] = 2
            _log.info("POST includes iq_rx2 diagnostic (%s)", os.path.basename(rx2_abs))
        level_meta = _channel_level_metadata(channel_iq_wav)
        if level_meta:
            metadata.update(level_meta)
            node.update(level_meta)
        snr_meta = _channel_snr_metadata(channel_iq_wav)
        if snr_meta:
            node.update(snr_meta)
        guess = _range_guess_for_upload(cfg, level_meta, freq_hz)
        if guess:
            node.update(guess)
            _log.info(
                "range guess %.1f NM (%.0f-%.0f NM) from level calibration",
                guess["range_guess_nm"],
                guess["range_guess_lo_nm"],
                guess["range_guess_hi_nm"],
            )
        _log.info(
            "POST iq_start_at=%s center_freq_hz=%d mlat_timing_ok=%s (iq_start_unix=%.9f)",
            metadata["iq_start_at"],
            int(freq_hz),
            bool(mlat_timing_ok),
            float(iq_start_unix),
        )
        snap_path = adsb_json_path
        if snap_path and os.path.isfile(snap_path):
            snap = dump1090_json_to_adsb_snapshot(snap_path)
            if snap:
                metadata["adsb_snapshot"] = snap

        url = urljoin(base + "/", "v1/captures")
        token = up.get("bearer_token") or up.get("api_bearer")
        timeout = float(up.get("timeout_s", 120.0))
        # "iq" multipart part carries channel stereo I/Q for server XCOR/MLAT.
        iq_abs = os.path.abspath(channel_iq_wav)
        mp3_abs = os.path.abspath(mp3_path)
        mjson = json.dumps(metadata, separators=(",", ":"), ensure_ascii=False)

        def _http_post_urlopen() -> None:
            body, boundary = _build_multipart(metadata, iq_abs, mp3_abs, rx2_abs)
            req = Request(
                url,
                data=body,
                method="POST",
                headers={
                    "Content-Type": f"multipart/form-data; boundary={boundary}",
                },
            )
            if token:
                req.add_header("Authorization", f"Bearer {token}")
            with urlopen(req, timeout=timeout) as resp:
                _ = resp.read()

        def _http_post_requests_mod(mod: Any) -> None:
            """Use requests multipart; metadata part is (None, json, 'application/json') = form value, not a file upload."""
            headers: dict[str, str] = {}
            if token:
                headers["Authorization"] = f"Bearer {token}"
            with contextlib.ExitStack() as stack:
                f_iq = stack.enter_context(open(iq_abs, "rb"))
                f_audio = stack.enter_context(open(mp3_abs, "rb"))
                files: list[tuple[str, tuple[str | None, object, str]]] = [
                    ("metadata", (None, mjson, "application/json")),
                    (
                        "iq",
                        (os.path.basename(iq_abs) or "iq.wav", f_iq, "audio/wav"),
                    ),
                    (
                        "audio",
                        (os.path.basename(mp3_abs) or "audio.mp3", f_audio, "audio/mpeg"),
                    ),
                ]
                if rx2_abs is not None:
                    f_rx2 = stack.enter_context(open(rx2_abs, "rb"))
                    files.append(
                        (
                            "iq_rx2",
                            (os.path.basename(rx2_abs) or "iq_rx2.wav", f_rx2, "audio/wav"),
                        )
                    )
                r = mod.post(
                    url, files=files, headers=headers, timeout=timeout
                )
            if r.status_code >= 400:
                raise RuntimeError(
                    f"HTTP {r.status_code} from {url}: {r.text or r.reason}"
                )

        try:
            import requests  # type: ignore[import-not-found,import-untyped]
        except ImportError:
            try:
                _http_post_urlopen()
            except HTTPError as e:
                err_body = e.read().decode("utf-8", errors="replace")
                raise RuntimeError(
                    f"HTTP {e.code} from {url}: {err_body}"
                ) from e
            except URLError as e:
                raise RuntimeError(f"Request failed: {e.reason}") from e
        else:
            _http_post_requests_mod(requests)
    finally:
        if _should_delete_temp_upload_mp3(cfg):
            try:
                if os.path.isfile(mp3_path):
                    os.remove(mp3_path)
            except OSError:
                pass


def _should_delete_temp_upload_mp3(cfg: dict[str, Any]) -> bool:
    c = _cleanup_config(cfg)
    if not c:
        return True
    return bool(c.get("delete_temp_upload_mp3", True))


def _safe_remove(path: str, label: str) -> None:
    if not path or not os.path.isfile(path):
        return
    try:
        os.remove(path)
        _log.info("cleanup: removed %s %s", label, path)
    except OSError as e:
        _log.error("cleanup: could not remove %s: %s", path, e)


def apply_configured_file_cleanup(
    cfg: dict[str, Any],
    *,
    full_rate_iq_wav: str,
    channel_iq_wav: str,
    demod_audio_wav: str,
    output_json: str,
    recording_wav_path: str,
    upload_succeeded: bool | None,
    channel_iq_rx2_wav: str | None = None,
    full_rate_iq_rx2_wav: str | None = None,
) -> None:
    """
    Delete local artifacts per ``cleanup`` in config. Call after processing (and after upload if used).

    ``upload_succeeded`` is None if upload was not attempted, True on HTTP success, False on failure/skip.
    If ``only_after_successful_upload`` is true, deletions run only when ``upload_succeeded is True``.
    """
    c = _cleanup_config(cfg)
    if not c:
        return
    if c.get("only_after_successful_upload", False) and upload_succeeded is not True:
        return

    if c.get("delete_full_rate_iq_wav", False):
        _safe_remove(os.path.abspath(full_rate_iq_wav), "full-rate I/Q")
        if full_rate_iq_rx2_wav:
            _safe_remove(os.path.abspath(full_rate_iq_rx2_wav), "full-rate RX2 I/Q")
    if c.get("delete_channel_iq_wav", False):
        _safe_remove(os.path.abspath(channel_iq_wav), "channel I/Q")
        if channel_iq_rx2_wav:
            _safe_remove(os.path.abspath(channel_iq_rx2_wav), "channel RX2 I/Q")
    if c.get("delete_demod_audio_wav", False):
        _safe_remove(os.path.abspath(demod_audio_wav), "demod audio (WAV)")
    if c.get("delete_output_json", False):
        _safe_remove(os.path.abspath(output_json), "output JSON")
    if c.get("delete_adsb_sidecar_json", False):
        side = os.path.splitext(recording_wav_path)[0] + ".json"
        _safe_remove(os.path.abspath(side), "ADS-B sidecar")


def _processed_json_for_channel_wav(channel_iq_wav: str) -> str:
    path = os.path.abspath(channel_iq_wav)
    if path.endswith("_channel.wav"):
        return path[: -len("_channel.wav")] + ".json"
    if path.endswith("_channel_rx2.wav"):
        return path[: -len("_channel_rx2.wav")] + ".json"
    return os.path.splitext(path)[0] + ".json"


def _range_guess_for_upload(
    cfg: dict[str, Any],
    level_meta: dict[str, Any],
    freq_hz: float | int,
) -> dict[str, Any] | None:
    """Slant-range guess from config ``level_calibration`` (FM) or an ADS-B level fit, if either exists."""
    if not level_meta or level_meta.get("channel_rms_dbfs") is None:
        return None
    if level_meta.get("rx_gain_db") is None:
        return None
    fm_cal = cfg.get("level_calibration")
    if isinstance(fm_cal, dict) and fm_cal.get("source") == "fm_broadcast":
        from fm_level_calibrate import range_guess_from_fm_cal

        guess = range_guess_from_fm_cal(
            fm_cal,
            rms_dbfs=float(level_meta["channel_rms_dbfs"]),
            gain_db=float(level_meta["rx_gain_db"]),
            freq_mhz=float(freq_hz) / 1e6,
            clipped=bool(level_meta.get("channel_clipped")),
        )
        if guess is not None:
            return guess
    from level_cal import load_range_calibration, range_guess_from_level

    cal = load_range_calibration(cfg)
    if cal is None:
        return None
    return range_guess_from_level(
        cal,
        rms_dbfs=float(level_meta["channel_rms_dbfs"]),
        gain_db=float(level_meta["rx_gain_db"]),
        freq_mhz=float(freq_hz) / 1e6,
        clipped=bool(level_meta.get("channel_clipped")),
    )


def _channel_snr_metadata(channel_iq_wav: str) -> dict[str, Any]:
    """Peak SNR from the processed channel JSON, stored on the uploaded node."""
    json_path = _processed_json_for_channel_wav(channel_iq_wav)
    if not os.path.isfile(json_path):
        return {}
    try:
        with open(json_path, encoding="utf-8") as f:
            meta = json.load(f)
    except (OSError, json.JSONDecodeError):
        return {}
    if not isinstance(meta, dict):
        return {}
    out: dict[str, Any] = {}
    for key in ("snr_capture_peak_db", "snr_peak_db", "snr_mean_db"):
        raw = meta.get(key)
        if raw is None:
            continue
        try:
            value = float(raw)
        except (TypeError, ValueError):
            continue
        if key == "snr_mean_db":
            out["snr_mean_db"] = value
        elif "snr_db" not in out:
            out["snr_db"] = value
    return out


def _channel_level_metadata(channel_iq_wav: str) -> dict[str, Any]:
    """Absolute level fields from the processed channel JSON, if present."""
    from channel_level import LEVEL_META_KEYS

    json_path = _processed_json_for_channel_wav(channel_iq_wav)
    if not os.path.isfile(json_path):
        return {}
    try:
        with open(json_path, encoding="utf-8") as f:
            meta = json.load(f)
    except (OSError, json.JSONDecodeError):
        return {}
    if not isinstance(meta, dict) or not meta.get("level_absolute"):
        return {}
    out: dict[str, Any] = {}
    for key in LEVEL_META_KEYS:
        if key in meta and meta[key] is not None:
            out[key] = meta[key]
    return out


def maybe_upload_after_processing(
    *,
    cfg: dict[str, Any],
    channel_iq_wav: str,
    audio_wav: str,
    file_start_time: float,
    recording_wav_path: str,
    center_freq_hz: float | int | None = None,
    mlat_timing_ok: bool = True,
    channel_iq_rx2_wav: str | None = None,
    software_delay_s: float | None = None,
    software_chain: str | None = None,
    duration_s: float | None = None,
) -> bool | None:
    """
    If upload is enabled in config, POST channel I/Q WAV (as the ``iq`` multipart
    part) + an MP3 of the demod audio for playback.
    `recording_wav_path` is the on-disk full-rate capture; sidecar is same stem + .json (dump1090 copy).
    Logs errors; never raises to the caller.

    Returns: ``None`` if upload is disabled, ``True`` on success, ``False`` on skip/failure.
    """
    _ensure_root_logging()
    if not _upload_config(cfg).get("enabled"):
        return None
    if not os.path.isfile(channel_iq_wav):
        _log.error("upload: missing channel IQ file %s; skipping", channel_iq_wav)
        return False
    if not os.path.isfile(audio_wav):
        _log.error("upload: missing demod audio file %s; skipping", audio_wav)
        return False
    sidecar = os.path.splitext(recording_wav_path)[0] + ".json"
    try:
        override = _dev_position_override(_upload_config(cfg))
    except ValueError as e:
        _log.error("upload: %s", e)
        return False
    except Exception as e:
        _log.exception("upload: failed: %s", e)
        return False
    min_s = min_upload_duration_s(cfg)
    if min_s is not None:
        dur = duration_s
        if dur is None:
            dur = wav_duration_s(channel_iq_wav)
        if dur is None:
            _log.warning(
                "upload: min_duration_s=%.3f set but duration of %s is unknown; uploading",
                min_s,
                channel_iq_wav,
            )
        elif float(dur) < min_s:
            _log.info(
                "upload: skipped %.3fs transmission; shorter than min_duration_s=%.3f",
                float(dur),
                min_s,
            )
            return False
    if override is not None:
        lat, lon, alt_m = override
        _log.warning(
            "upload: DEV position override lat=%.6f lon=%.6f alt_m=%.1f "
            "(live GPS fix is not sent)",
            lat,
            lon,
            alt_m,
        )
    else:
        pos = _nmea_position_from_rx_sidecar(recording_wav_path)
        if pos is None:
            _log.error(
                "upload: no live GNRMC lat/lon and GGA altitude in %s_rx.json; skipping",
                os.path.splitext(recording_wav_path)[0],
            )
            return False
        lat, lon, alt_m = pos
    try:
        post_capture(
            cfg=cfg,
            channel_iq_wav=channel_iq_wav,
            demod_audio_wav=audio_wav,
            iq_start_unix=float(file_start_time),
            adsb_json_path=sidecar if os.path.isfile(sidecar) else None,
            center_freq_hz=center_freq_hz,
            mlat_timing_ok=bool(mlat_timing_ok),
            lat=lat,
            lon=lon,
            alt_m=alt_m,
            channel_iq_rx2_wav=channel_iq_rx2_wav,
            interferometer=(
                _interferometer_from_rx_sidecar(recording_wav_path)
                if channel_iq_rx2_wav
                else None
            ),
            software_delay_s=software_delay_s,
            software_chain=software_chain,
        )
        _log.info(
            "upload: posted capture to %s/v1/captures",
            str(cfg.get("upload", {}).get("base_url", "")).rstrip("/"),
        )
        return True
    except Exception as e:
        _log.exception("upload: failed: %s", e)
        return False
