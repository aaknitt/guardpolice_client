import argparse
import json
import logging
import os
import time
from typing import Any

import numpy as np
import soundfile as sf

from gp_logging import configure_logging
from demod_am_from_wav import demod_from_100k_iq_in_memory
from get_ch_bw_from_wav import (
    _channelize_and_resample,
    channelizer_delay,
    default_channel_lpf_hz,
    default_channel_out_rate_hz,
    default_tune_offset_hz,
    write_stereo_iq_wav,
)
from gp_channel_plan import (
    active_sample_union,
    freq_hz_key,
    freq_recordings_dir,
    hot_channels_from_peaks,
    process_opts_from_cfg,
    select_emit_channels_hz,
    slice_iq_for_channel,
)
from guardpolice_upload import apply_configured_file_cleanup, maybe_upload_after_processing
from channel_level import channel_level_record, iq_peak_iq
from gp_config import CLIENT_DIR, add_config_argument, apply_config_arg, load_config, pluto_gain_db
from gp_snr import estimate_snr_db
from recording_stem_epochs import stem_epochs_open_and_gnss

logger = logging.getLogger(__name__)

# Historical RTL PIN-diode search window (archive/find_pps_edge.py).
DEFAULT_TAIL_SEC = 1.0


def _detect_marker_time(fname: str) -> dict[str, Any]:
    """Lazy-load archived RTL PPS template detector (Pluto path never calls this)."""
    import importlib.util

    path = os.path.join(CLIENT_DIR, "archive", "find_pps_edge.py")
    spec = importlib.util.spec_from_file_location("gp_archive_find_pps_edge", path)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot load archived find_pps_edge from {path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.detect_marker_time(fname)

def _rx_sidecar_path(wav_path: str) -> str:
    return os.path.splitext(wav_path)[0] + "_rx.json"


def _rx2_full_rate_path(wav_path: str, rx_side: dict[str, Any]) -> str | None:
    """Full-rate RX2 WAV named by the stream trap sidecar (``iq_rx2_wav``), if present on disk."""
    name = rx_side.get("iq_rx2_wav") if isinstance(rx_side, dict) else None
    if not name:
        return None
    path = os.path.join(os.path.dirname(os.path.abspath(wav_path)), os.path.basename(str(name)))
    return path if os.path.isfile(path) else None


def _load_rx2_window(
    wav_path: str,
    rx_side: dict[str, Any],
    read0: int,
    read1: int,
    samplerate: int,
    expect_n: int,
) -> np.ndarray | None:
    """
    Same [read0, read1) window from the RX2 WAV as complex64, or ``None`` when the capture
    is single-channel or RX2 does not line up with RX1 (rate/length) — RX1 processing is
    never affected.
    """
    path = _rx2_full_rate_path(wav_path, rx_side)
    if path is None:
        return None
    try:
        info = sf.info(path)
        if int(info.samplerate) != int(samplerate) or int(info.channels) < 2:
            logger.warning(
                "RX2 %s rate/channels %s/%s do not match RX1 %s; ignoring RX2",
                path,
                info.samplerate,
                info.channels,
                samplerate,
            )
            return None
        data, _sr = sf.read(path, dtype="float32", always_2d=True, start=int(read0), stop=int(read1))
    except Exception as e:
        logger.warning("RX2 read failed (%s); ignoring RX2", e)
        return None
    if data.shape[0] != int(expect_n):
        logger.warning("RX2 window %d samples != RX1 %d; ignoring RX2", data.shape[0], expect_n)
        return None
    return np.ascontiguousarray(data[:, 0] + 1j * data[:, 1], dtype=np.complex64)


def _read_rx_sidecar(wav_path: str) -> dict | None:
    """Load the `_rx.json` sidecar next to ``wav_path``. Returns None if missing/unreadable."""
    side = _rx_sidecar_path(wav_path)
    if not os.path.isfile(side):
        return None
    try:
        with open(side, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError) as e:
        logger.warning("Could not read %s: %s", side, e)
        return None


def _write_rx_sidecar_processing_debug(
    wav_path: str,
    *,
    iq_timing: dict[str, Any],
    file_start_time: float,
    pulse_time: float | None = None,
) -> None:
    """
    Merge post-process timing/debug into the recorder's ``_rx.json`` sidecar.

    Preserves fields written at capture time (LO, channel, ``pps_pulse_present``, etc.).
    """
    side = _rx_sidecar_path(wav_path)
    merged: dict[str, Any] = dict(_read_rx_sidecar(wav_path) or {})
    proc: dict[str, Any] = {
        "processed_at_unix": time.time(),
        "wav_path": os.path.abspath(wav_path),
        "file_start_time_unix": file_start_time,
        "iq_timing": iq_timing,
    }
    if pulse_time is not None:
        proc["pulse_time_gnss_anchor_unix"] = pulse_time
    merged["process_recording"] = proc
    # Handy top-level aliases for quick inspection (full detail in process_recording.iq_timing).
    merged["pps_pulse_detected"] = bool(iq_timing.get("pps_pulse_detected"))
    if iq_timing.get("pps_pulse_index_samples") is not None:
        merged["pps_pulse_index_samples"] = iq_timing["pps_pulse_index_samples"]
    merged["iq_start_unix_approx"] = file_start_time
    merged["iq_time_source"] = iq_timing.get("iq_time_source")
    if iq_timing.get("gnss_epoch_anchor_from_rename_seconds") is not None:
        merged["gnss_epoch_anchor_from_rename_seconds"] = iq_timing[
            "gnss_epoch_anchor_from_rename_seconds"
        ]
    if iq_timing.get("offset_seconds_subtracted") is not None:
        merged["offset_seconds_subtracted"] = iq_timing["offset_seconds_subtracted"]
    if iq_timing.get("fallback_reason"):
        merged["timing_fallback_reason"] = iq_timing["fallback_reason"]
    try:
        with open(side, "w", encoding="utf-8") as f:
            json.dump(merged, f, indent=2, default=str)
        logger.info("wrote process_recording debug to %s", side)
    except OSError as e:
        logger.warning("Could not write %s: %s", side, e)


def _pps_pulse_was_recorded(wav_path: str) -> bool | None:
    """
    True / False if rx_sidecar explicitly recorded `pps_pulse_present`; None if
    the field is missing (older recording — caller should fall back to default
    'try to find a pulse' behavior).
    """
    m = _read_rx_sidecar(wav_path) or {}
    val = m.get("pps_pulse_present")
    if isinstance(val, bool):
        return val
    return None


def _mix_hz_for_capture(
    wav_path: str, cfg: dict[str, Any], channel_freq_hz: float | None = None
) -> float:
    """
    Frequency shift (Hz) to apply so ``channel_freq`` sits at 0 in the digitized
    baseband. Must match (channel_rf - rx_lo); equals config ``tune_offset_hz`` only if the
    RTL was left at the default LO = channel - offset.
    """
    side = _rx_sidecar_path(wav_path)
    m = _read_rx_sidecar(wav_path) or {}
    lo = m.get("rx_lo_hz")
    ch = channel_freq_hz if channel_freq_hz is not None else m.get("channel_freq_hz")
    if lo is not None and ch is not None:
        mix = float(ch) - float(lo)
        logger.info(
            "channel mix: %.1f Hz (channel %.6f MHz - LO %.6f MHz) [%s]",
            mix,
            float(ch) / 1e6,
            float(lo) / 1e6,
            side,
        )
        return mix
    fallback = float(default_tune_offset_hz(cfg))
    logger.warning(
        "channel mix: %.1f Hz (no %s; using config tune_offset_hz as legacy fallback)",
        fallback,
        side,
    )
    return fallback


def _channels_hz_for_capture(wav_path: str, cfg: dict[str, Any]) -> list[float]:
    m = _read_rx_sidecar(wav_path) or {}
    raw = m.get("channel_freqs_hz")
    if isinstance(raw, list) and raw:
        return [float(x) for x in raw]
    ch = m.get("channel_freq_hz")
    if ch is not None:
        return [float(ch)]
    try:
        from gp_channel_plan import resolve_freqs_mhz

        return [f * 1e6 for f in resolve_freqs_mhz(cfg)]
    except Exception:
        return []


def _snr_threshold_db(cfg: dict[str, Any], sidecar: dict[str, Any] | None) -> float:
    m = sidecar or {}
    if m.get("snr_threshold_db") is not None:
        return float(m["snr_threshold_db"])
    trap = m.get("trap") if isinstance(m.get("trap"), dict) else {}
    if trap.get("snr_threshold_db") is not None:
        return float(trap["snr_threshold_db"])
    return float(cfg.get("snr_threshold_db", 12))


def _snr_window_db(
    iq: np.ndarray,
    sample_rate: int,
    mix_hz: float,
    *,
    channel_lpf_hz: float,
    fft_size: int,
    end: int,
) -> float:
    n = int(iq.size)
    fft_size = int(max(64, fft_size))
    end = max(min(n, int(end)), min(n, fft_size))
    start = max(0, end - fft_size)
    snr, _, _ = estimate_snr_db(
        b"",
        int(sample_rate),
        mix_hz=float(mix_hz),
        channel_hz=float(channel_lpf_hz),
        fft_size=fft_size,
        tail_only=True,
        iq_fc32=iq[start:end],
    )
    return float(snr)


def _peak_snr_from_iq(
    iq: np.ndarray,
    sample_rate: int,
    mix_hz: float,
    *,
    channel_lpf_hz: float,
    fft_size: int,
) -> float:
    """Peak SNR over a few windows — fallback when sidecar has no hot list."""
    n = int(iq.size)
    if n < 64:
        return -99.0
    peaks = [
        _snr_window_db(
            iq,
            sample_rate,
            mix_hz,
            channel_lpf_hz=channel_lpf_hz,
            fft_size=fft_size,
            end=max(min(n, int(n * frac)), min(n, fft_size)),
        )
        for frac in (0.25, 0.5, 0.75, 1.0)
    ]
    return max(peaks) if peaks else -99.0


def _snr_stats_from_fullrate_iq(
    iq: np.ndarray,
    sample_rate: int,
    *,
    mix_hz: float,
    channel_lpf_hz: float,
    fft_size: int,
) -> tuple[float, float, int]:
    """
    Peak and mean SNR over hop windows on a full-rate (pre-decimate) IQ slice.

    Returns (snr_peak_db, snr_mean_db, n_windows).
    """
    n = int(iq.size)
    fft_size = int(max(64, fft_size))
    if n < 64:
        return (-99.0, -99.0, 0)
    hop = max(fft_size // 2, 1)
    vals: list[float] = []
    end = fft_size
    while end <= n:
        vals.append(
            _snr_window_db(
                iq,
                sample_rate,
                mix_hz,
                channel_lpf_hz=channel_lpf_hz,
                fft_size=fft_size,
                end=end,
            )
        )
        end += hop
    if not vals:
        vals.append(
            _snr_window_db(
                iq,
                sample_rate,
                mix_hz,
                channel_lpf_hz=channel_lpf_hz,
                fft_size=fft_size,
                end=n,
            )
        )
    finite = [v for v in vals if v > -90.0]
    if not finite:
        return (-99.0, -99.0, 0)
    return (float(max(finite)), float(sum(finite) / len(finite)), len(finite))


def _emit_channels_hz(
    wav_path: str,
    all_channels_hz: list[float],
    *,
    cfg: dict[str, Any],
    popts: Any,
    iq: np.ndarray | None,
    sample_rate: int,
) -> list[float]:
    """Only freqs that crossed SNR threshold get channel/audio/json products."""
    if len(all_channels_hz) <= 1:
        return list(all_channels_hz)
    side = _read_rx_sidecar(wav_path) or {}
    thresh = _snr_threshold_db(cfg, side)
    if side.get("hot_channel_freqs_hz") or side.get("channel_snr_peak_db"):
        selected = select_emit_channels_hz(
            all_channels_hz, sidecar=side, snr_threshold_db=thresh
        )
        logger.info(
            "channel emit gate (sidecar): thresh=%.1f dB hot=%s peaks=%s",
            thresh,
            ",".join(f"{f/1e6:.3f}" for f in selected) or "-",
            side.get("channel_snr_peak_db"),
        )
        return selected
    # Older captures: re-estimate per-channel peak SNR from the wideband WAV.
    if iq is None:
        logger.warning(
            "no sidecar hot/peaks and IQ not loaded; emitting all plan channels"
        )
        return list(all_channels_hz)
    peaks: list[float] = []
    for ch_hz in all_channels_hz:
        mix = _mix_hz_for_capture(wav_path, cfg, channel_freq_hz=ch_hz)
        peaks.append(
            _peak_snr_from_iq(
                iq,
                int(sample_rate),
                mix,
                channel_lpf_hz=float(popts.channel_lpf_hz or default_channel_lpf_hz(cfg)),
                fft_size=int(popts.snr_fft_size or 4096),
            )
        )
    hot, _peak_map = hot_channels_from_peaks(all_channels_hz, peaks, thresh)
    logger.info(
        "channel emit gate (re-estimated): thresh=%.1f dB peaks=%s hot=%s",
        thresh,
        {freq_hz_key(f): round(p, 1) for f, p in zip(all_channels_hz, peaks)},
        ",".join(f"{f/1e6:.3f}" for f in hot),
    )
    return hot


def _sliding_max_leading(
    a: np.ndarray, window: int, threshold: float
) -> int | None:
    """
    First start index s such that max(a[s : s + window]) < threshold, or None.
    """
    from collections import deque

    n = a.size
    if n < window:
        logger.debug(
            "_sliding_max_leading: segment too short (%d < window %d)", n, window
        )
        return None
    dq: deque[int] = deque()
    for i in range(n):
        while dq and a[dq[-1]] < a[i]:
            dq.pop()
        dq.append(i)
        if dq[0] == i - window:
            dq.popleft()
        if i >= window - 1 and a[dq[0]] < threshold:
            return int(i - window + 1)
    return None


def find_pps_start(mag_vector: np.ndarray, sample_rate_hz: int) -> int | None:
    """Return sample index where PPS-quiet window starts, or None (search last 0.5 s)."""
    mag_data = mag_vector.astype(np.float32, copy=False)
    last_n = int(sample_rate_hz * 0.5)
    last_half_second_data = mag_data[-last_n:]
    start_last_half = mag_data.size - last_half_second_data.size
    vmax = float(np.max(last_half_second_data))
    vmin = float(np.min(last_half_second_data))
    midval = 0.5 * (vmax + vmin)
    logger.info(
        "PPS search (last %.3f s of file): magnitude max=%.5g min=%.5g mid=%.5g samples=%s",
        last_n / sample_rate_hz,
        vmax,
        vmin,
        midval,
        last_half_second_data.size,
    )
    logger.debug(
        "PPS search: abs file index range [%d, %d) (samplerate=%d)",
        start_last_half,
        start_last_half + last_half_second_data.size,
        sample_rate_hz,
    )

    window_size = 22000
    threshold = midval * 0.5
    logger.debug(
        "PPS search: sliding window=%d samples (%.6f s), threshold max<%.8g (~mid*0.5)",
        window_size,
        window_size / sample_rate_hz,
        threshold,
    )
    first_in_segment = _sliding_max_leading(
        last_half_second_data, window_size, threshold
    )
    if first_in_segment is None:
        logger.warning(
            "PPS not detected in last %.3f s: no qualifying window (%d samples)"
            " with max<mids*threshold; leaving iq_time_source to fallback",
            last_n / sample_rate_hz,
            window_size,
        )
        return None
    pulse_idx = int(first_in_segment + start_last_half)
    logger.info(
        "PPS detector: pulse_start_index=%d (%.6f s from WAV start)",
        pulse_idx,
        pulse_idx / sample_rate_hz,
    )
    return pulse_idx


def main() -> int:
    choices = ("DEBUG", "INFO", "WARNING", "ERROR")
    parser = argparse.ArgumentParser(description="Process a WAV capture: channel IQ, demod, upload.")
    parser.add_argument("-f", "--filename", type=str, required=True, help="Full-rate IQ WAV path.")
    add_config_argument(parser)
    parser.add_argument(
        "--console-log-level",
        choices=choices,
        default=os.environ.get("GUARDPOLICE_CONSOLE_LEVEL", "INFO").upper(),
        help="Console log level (default INFO or GUARDPOLICE_CONSOLE_LEVEL).",
    )
    parser.add_argument(
        "--file-log-level",
        choices=choices,
        default=os.environ.get("GUARDPOLICE_FILE_LEVEL", "DEBUG").upper(),
        help="Rotating-file log level (default DEBUG or GUARDPOLICE_FILE_LEVEL).",
    )
    parser.add_argument(
        "--processing-log-file",
        default="",
        metavar="FILE",
        help=(
            "Basename under logfile/ for this process (default from env "
            "GUARDPOLICE_PROCESSING_LOG, else guardpolice_processing.log). "
            "Separate from capture app log to reduce interleaved lines."
        ),
    )

    args = parser.parse_args()
    cfg_path = apply_config_arg(args)
    lf_name = (
        args.processing_log_file.strip()
        or os.environ.get("GUARDPOLICE_PROCESSING_LOG", "").strip()
        or "guardpolice_processing.log"
    )
    lev_c = getattr(logging, args.console_log_level.upper(), logging.INFO)
    lev_f = getattr(logging, args.file_log_level.upper(), logging.DEBUG)
    configure_logging(
        console_level=lev_c,
        file_level=lev_f,
        log_filename=os.path.basename(lf_name),
    )

    fname = args.filename
    logger.info("process_recording starting for %s (config %s)", fname, cfg_path)

    # The one config read for this capture: settings saved while it is processed apply to the next.
    try:
        cfg = load_config(cfg_path)
    except (OSError, json.JSONDecodeError) as e:
        logger.error("config load failed; using defaults: %s", e)
        cfg = {}

    rx_side = _read_rx_sidecar(fname) or {}
    try:
        wav_info = sf.info(fname)
    except Exception as e:
        logger.error("cannot open WAV %s: %s", fname, e)
        return 1
    samplerate = int(wav_info.samplerate)
    n_frames = int(wav_info.frames)
    n_ch = int(wav_info.channels)
    logger.info(
        "WAV info samplerate=%d channels=%d total_samples_per_ch=%s",
        samplerate,
        n_ch,
        n_frames,
    )
    # Full float32 load deferred until after emit-gate / active-window selection.
    mlat_timing_ok = rx_side.get("mlat_timing_ok")
    if mlat_timing_ok is None:
        # Legacy sidecars without the flag: trust exact start when present.
        mlat_timing_ok = rx_side.get("iq_start_unix_exact") is not None
    else:
        mlat_timing_ok = bool(mlat_timing_ok)
    exact_start = rx_side.get("iq_start_unix_exact") if mlat_timing_ok else None
    exact_source = rx_side.get("iq_time_source")
    if not mlat_timing_ok:
        logger.warning(
            "mlat_timing_ok=false in _rx.json — iq_start_unix_exact ignored; "
            "upload allowed as single-site (wall/filename time)"
        )
    # RTL PIN path records a trailing ~1 s PPS watermark and strips it here.
    # Pluto digital-PPS captures set trim_trailing_pps_second=false (short gated
    # bursts have no trailing watermark to remove).
    trim_trailing = rx_side.get("trim_trailing_pps_second")
    if trim_trailing is None:
        trim_trailing = True
    else:
        trim_trailing = bool(trim_trailing)

    pulse_start_index: int | None = None
    marker_source = "none"
    pps_detect_note = ""
    pps_detect_result: dict[str, Any] | None = None
    # The recorder writes pps_pulse_present=False in the _rx.json sidecar when
    # it deliberately skipped the 1PPS pulse cycle (no valid GPS fix at
    # end-of-Active). In that case there is no PPS pulse to find anywhere in
    # the WAV, so running the L1 detector would only produce a spurious anchor
    # locked onto noise. Honor the flag and skip the detector entirely.
    # Pluto path also sets pps_pulse_present=False and supplies iq_start_unix_exact.
    pps_present_flag = _pps_pulse_was_recorded(fname)
    if exact_start is not None:
        pps_detect_note = "rx_sidecar_iq_start_unix_exact"
        logger.info(
            "skipping PPS detector: using iq_start_unix_exact=%.9f (%s)",
            float(exact_start),
            exact_source or "unspecified",
        )
    elif pps_present_flag is False:
        pps_detect_note = "rx_sidecar_pps_pulse_present_false"
        logger.info(
            "skipping PPS detector: _rx.json reports pps_pulse_present=False "
            "(recorder skipped 1PPS_ON because GPS was not valid at end-of-Active)"
        )
    elif n_ch >= 2:
        try:
            pps_detect_result = _detect_marker_time(fname)
            pulse_start_index = pps_detect_result.get("marker_sample_in_file")  # type: ignore[assignment]
            marker_source = str(pps_detect_result.get("marker_source", "none"))
            if pulse_start_index is None:
                pps_detect_note = str(
                    pps_detect_result.get("reason", "marker_not_found")
                )
                logger.warning(
                    "PPS marker not found by template detector (reason=%s)",
                    pps_detect_note,
                )
            else:
                logger.info(
                    "PPS detector (template L1): marker_sample_in_file=%d source=%s marker_time=%.9f s",
                    int(pulse_start_index),
                    marker_source,
                    float(pps_detect_result.get("marker_time_sec", 0.0)),
                )
        except Exception as exc:
            logger.exception("PPS template detector failed: %s", exc)
            pps_detect_note = f"detector_exception:{exc}"
    else:
        logger.warning("IQ WAV has fewer than 2 channels; skipping PPS search")

    iq_timing: dict[str, Any] = {
        "wav_samplerate_hz": int(samplerate),
        "pps_pulse_detected": pulse_start_index is not None,
        "pps_pulse_index_samples": pulse_start_index,
        "pps_search_last_seconds": DEFAULT_TAIL_SEC,
        "pps_detector_method": "template_l1_match",
        "pps_marker_source": marker_source,
        # Recorder's intent: True/False if rx_sidecar declared it, None if the
        # field was missing (older capture). False means the recorder
        # deliberately did not produce a PPS pulse, and we did not run the
        # detector at all.
        "pps_pulse_present_from_sidecar": pps_present_flag,
        "pps_search_note": (
            pps_detect_note
            or "Template L1 matcher over tail segment; pulse must lie in analyzed tail window."
        ),
    }
    if pps_detect_result is not None:
        iq_timing["pps_marker_time_seconds_from_segment_start"] = pps_detect_result.get(
            "marker_time_sec"
        )
        iq_timing["pps_segment_start_sample"] = pps_detect_result.get(
            "segment_start_sample"
        )
        iq_timing["pps_segment_length_samples"] = pps_detect_result.get(
            "segment_length_samples"
        )
        if pps_detect_result.get("tail_sec") is not None:
            iq_timing["pps_search_last_seconds"] = pps_detect_result["tail_sec"]
        for _k in (
            "tail_sec",
            "align_tail_sec",
            "fit_half_window",
            "refine_mode",
            "refine_window_ms",
            "l1_min_time_sec",
            "l1_min_refined_time_sec",
        ):
            if _k in pps_detect_result and pps_detect_result[_k] is not None:
                iq_timing[f"pps_{_k}"] = pps_detect_result[_k]
    wav_stem = os.path.splitext(os.path.basename(fname))[0]
    iq_timing["full_rate_capture_basename_no_ext"] = wav_stem
    _stem_open_s, _stem_gnss_s = stem_epochs_open_and_gnss(wav_stem)
    iq_timing["recording_file_open_unix_s"] = _stem_open_s
    iq_timing["gnss_pulse_filename_anchor_unix_s"] = _stem_gnss_s

    output: dict[str, Any] = {}
    output["original_filename"] = fname
    file_start_time: float | None = None
    if exact_start is not None:
        file_start_time = float(exact_start)
        iq_timing["iq_start_unix_approx"] = file_start_time
        iq_timing["iq_time_source"] = str(exact_source or "pluto_gps_ns0")
        iq_timing["iq_start_unix_exact_from_sidecar"] = file_start_time
        if rx_side.get("t0_gps") is not None:
            iq_timing["t0_gps"] = rx_side.get("t0_gps")
        if rx_side.get("t0_gps_source") is not None:
            iq_timing["t0_gps_source"] = rx_side.get("t0_gps_source")
        logger.info(
            "iq_time_source=%s: exact sidecar start %.9f",
            iq_timing["iq_time_source"],
            file_start_time,
        )
        output["file_start_time"] = file_start_time
        if rx_side.get("t0_gps") is not None:
            output["pulse_time"] = rx_side.get("t0_gps")
    elif pulse_start_index is not None:
        base_nm = os.path.basename(fname)
        stem_no_ext = os.path.splitext(base_nm)[0]
        # rtl_wavetrap rename: recordings/<opened>_<pulse_gnss_epoch_seconds>.wav
        gnss_anchor: float | None = None
        if "_" in stem_no_ext:
            try:
                gnss_anchor = float(stem_no_ext.rsplit("_", 1)[-1])
            except ValueError:
                gnss_anchor = None
        if gnss_anchor is None:
            logger.warning(
                "Could not parse GNSS epoch suffix from basename %s (expected ..._<epoch_seconds>.wav)",
                base_nm,
            )
        else:
            iq_timing["gnss_epoch_anchor_from_rename_seconds"] = int(gnss_anchor)
            file_start_time = gnss_anchor - (pulse_start_index / float(samplerate))
            iq_timing["iq_start_unix_approx"] = file_start_time
            iq_timing["iq_time_source"] = "pps_plus_subsample_offset"
            iq_timing["offset_seconds_subtracted"] = pulse_start_index / float(samplerate)
            logger.info(
                "iq_time_source=pps: gnss_anchor_s=%s offset_subsample=%.9f s -> file_start %.9f",
                gnss_anchor,
                pulse_start_index / float(samplerate),
                file_start_time,
            )
            output["pulse_time"] = gnss_anchor
            output["file_start_time"] = file_start_time

    fallback_reason = ""
    if file_start_time is None:
        base = os.path.basename(fname)
        try:
            stem_epoch = float(base.split("_")[-1].split(".")[0])
            file_start_time = stem_epoch
            iq_timing["iq_start_unix_approx"] = file_start_time
            iq_timing["iq_time_source"] = "filename_second_epoch_fallback"
            fallback_reason = "pps_not_found_or_rename_parse_failed"
            logger.warning(
                "iq_time_source=fallback_filename: second-only epoch=%s (%s)",
                stem_epoch,
                fallback_reason,
            )
        except (ValueError, IndexError):
            file_start_time = float(int(time.time()))
            iq_timing["iq_start_unix_approx"] = file_start_time
            iq_timing["iq_time_source"] = "wall_clock_fallback"
            fallback_reason = "filename_epoch_parse_failed"
            logger.warning(
                "iq_time_source=wall_clock: using int(time.time())=%s (%s)",
                file_start_time,
                fallback_reason,
            )
        iq_timing["fallback_reason"] = fallback_reason

    assert file_start_time is not None
    output["iq_timing"] = iq_timing
    _write_rx_sidecar_processing_debug(
        fname,
        iq_timing=iq_timing,
        file_start_time=file_start_time,
        pulse_time=output.get("pulse_time"),
    )

    if abs(file_start_time - round(file_start_time)) < 1e-7:
        logger.info(
            "Upload iq_start_approx is sub-second-flat (fractional part ~= 0). "
            "If upload shows .000000Z, upstream anchor may be second-only (%s)",
            iq_timing.get("iq_time_source"),
        )
    stem = str(file_start_time).split(".")[0]
    if "." in str(file_start_time):
        logger.warning(
            "Artifact stem truncates fractional seconds (%r -> stem %s). "
            "Full float is iq_timing.iq_start_unix_approx",
            file_start_time,
            stem,
        )

    popts = process_opts_from_cfg(cfg)

    out_rate = int(popts.channel_out_rate_hz or default_channel_out_rate_hz(cfg))
    all_channels_hz = _channels_hz_for_capture(fname, cfg)
    if not all_channels_hz:
        all_channels_hz = [float(cfg.get("freq", 126.875)) * 1e6]

    # Prefer sidecar hot list so we can load only the active window (RAM).
    channels_hz = _emit_channels_hz(
        fname,
        all_channels_hz,
        cfg=cfg,
        popts=popts,
        iq=None,
        sample_rate=int(samplerate),
    )
    usable_end = n_frames
    if trim_trailing:
        num_samples = int(samplerate)
        if n_frames <= num_samples:
            logger.warning(
                "WAV shorter than 1 s (%d frames @ %d Hz); skipping trailing-second trim",
                n_frames,
                samplerate,
            )
        else:
            usable_end = n_frames - num_samples
            logger.info(
                "trailing-second trim: usable frames [0,%d) of %d",
                usable_end,
                n_frames,
            )
    else:
        logger.info("keeping full WAV (trim_trailing_pps_second=false)")

    # Union of per-channel active windows + FIR warm-up pad.
    fir_pad = 4096
    union = active_sample_union(rx_side, channels_hz, n_samples=usable_end)
    if union is not None:
        u0, u1 = union
        read0 = max(0, u0 - fir_pad)
        read1 = min(usable_end, u1)
        logger.info(
            "active-window read samples [%d,%d) (union [%d,%d) pad=%d) of %d usable",
            read0,
            read1,
            u0,
            u1,
            fir_pad,
            usable_end,
        )
    else:
        read0, read1 = 0, usable_end
        logger.info(
            "no channel_active_samples in sidecar; reading usable span [%d,%d)",
            read0,
            read1,
        )

    if read1 <= read0:
        logger.error("empty WAV read window; aborting")
        return 1
    data, sr_read = sf.read(
        fname, dtype="float32", always_2d=True, start=int(read0), stop=int(read1)
    )
    if int(sr_read) != int(samplerate):
        logger.warning("soundfile rate mismatch info=%s read=%s", samplerate, sr_read)
        samplerate = int(sr_read)
    iq_origin = int(read0)
    iq = np.ascontiguousarray(
        data[:, 0] + 1j * data[:, 1], dtype=np.complex64
    )
    del data
    iq_rx2 = _load_rx2_window(fname, rx_side, read0, read1, int(samplerate), iq.size)

    # Legacy captures without sidecar peaks: re-estimate on the loaded window.
    if not (
        rx_side.get("hot_channel_freqs_hz") or rx_side.get("channel_snr_peak_db")
    ):
        channels_hz = _emit_channels_hz(
            fname,
            all_channels_hz,
            cfg=cfg,
            popts=popts,
            iq=iq,
            sample_rate=int(samplerate),
        )

    skipped = [
        f for f in all_channels_hz if int(round(f)) not in {int(round(c)) for c in channels_hz}
    ]
    logger.info(
        "processing channel IQ -> %d S/s demod artifacts stem=%s emit=%d/%d channelizer=%s "
        "(full_approx=%s) emit_mhz=%s skip_mhz=%s",
        out_rate,
        stem,
        len(channels_hz),
        len(all_channels_hz),
        popts.channelizer,
        file_start_time,
        ",".join(f"{f/1e6:.3f}" for f in channels_hz) or "-",
        ",".join(f"{f/1e6:.3f}" for f in skipped) or "-",
    )
    if not channels_hz:
        logger.error("no channels to emit after SNR gate; aborting artifacts")
        return 1

    lpf_hz = float(popts.channel_lpf_hz or default_channel_lpf_hz(cfg))
    software_delay_s, software_chain = channelizer_delay(
        int(samplerate),
        out_rate,
        channel_lpf_hz=lpf_hz,
        channelizer=popts.channelizer,
    )
    logger.info(
        "channelizer delay %.3f us (%s)", software_delay_s * 1e6, software_chain
    )

    channel_wavs: list[str] = []
    audio_outs: list[str] = []
    json_outs: list[str] = []
    mixes: list[float] = []
    channel_meta: list[dict[str, Any]] = []

    rx_side_for_slice = rx_side
    for ch_hz in channels_hz:
        out_dir = freq_recordings_dir(ch_hz, cfg)
        channel_wav = os.path.join(out_dir, f"{stem}_channel.wav")
        audio_out = os.path.join(out_dir, f"{stem}_audio.wav")
        json_out = os.path.join(out_dir, f"{stem}.json")
        mix_hz = _mix_hz_for_capture(fname, cfg, channel_freq_hz=ch_hz)
        iq_ch, start_samp, end_samp = slice_iq_for_channel(
            iq,
            ch_hz,
            sidecar=rx_side_for_slice,
            iq_origin_sample=iq_origin,
            file_n_samples=usable_end,
        )
        if iq_ch.size < 64:
            logger.warning(
                "skip %.3f MHz: active slice too short (%d samples)",
                ch_hz / 1e6,
                int(iq_ch.size),
            )
            continue
        ch_file_start = float(file_start_time) + (float(start_samp) / float(samplerate))
        if end_samp < usable_end or start_samp > 0:
            logger.info(
                "channel %.3f MHz active slice samples [%d,%d) = %.3f-%.3f s of capture "
                "(iq_start=%.6f)",
                ch_hz / 1e6,
                start_samp,
                end_samp,
                start_samp / float(samplerate),
                end_samp / float(samplerate),
                ch_file_start,
            )
        y_ch = _channelize_and_resample(
            iq_ch,
            int(samplerate),
            mix_hz,
            out_rate,
            channel_lpf_hz=lpf_hz,
            channelizer=popts.channelizer,
            sample_origin=int(start_samp),
        )
        demod_from_100k_iq_in_memory(y_ch, out_rate, audio_out, cfg=cfg)
        channel_subtype = str(getattr(popts, "channel_iq_wav_subtype", "PCM_16") or "PCM_16")
        channel_iq_peak = iq_peak_iq(y_ch)
        # Measure before PCM16 write: that file is peak-normalized for xcorr.
        level_fields = channel_level_record(
            y_ch,
            float(out_rate),
            clip_iq=iq_ch,
            subtype=channel_subtype,
            # pluto.gain_db says nothing about another receiver. Without a gain no range guess is made.
            gain_db=pluto_gain_db(cfg) if cfg and (cfg.get("receiver") or "pluto") == "pluto" else None,
        )
        write_stereo_iq_wav(
            channel_wav,
            y_ch,
            out_rate,
            subtype=channel_subtype,
        )
        channel_rx2_wav: str | None = None
        if iq_rx2 is not None:
            iq2_ch, _s2, _e2 = slice_iq_for_channel(
                iq_rx2,
                ch_hz,
                sidecar=rx_side_for_slice,
                iq_origin_sample=iq_origin,
                file_n_samples=usable_end,
            )
            # Identical filter chain + sample_origin so RX1/RX2 stay phase-comparable.
            y2_ch = _channelize_and_resample(
                iq2_ch,
                int(samplerate),
                mix_hz,
                out_rate,
                channel_lpf_hz=lpf_hz,
                channelizer=popts.channelizer,
                sample_origin=int(start_samp),
            )
            channel_rx2_wav = os.path.join(out_dir, f"{stem}_channel_rx2.wav")
            write_stereo_iq_wav(
                channel_rx2_wav,
                y2_ch,
                out_rate,
                subtype=channel_subtype,
                peak_ref=channel_iq_peak,
            )
            del iq2_ch, y2_ch
        ch_out = dict(output)
        ch_out["channel_mix_hz"] = float(mix_hz)
        ch_out["channel_freq_hz"] = float(ch_hz)
        ch_out["audio_filename"] = audio_out
        ch_out["channel_filename"] = channel_wav
        if channel_rx2_wav:
            ch_out["channel_rx2_filename"] = channel_rx2_wav
        ch_out["software_delay_s"] = software_delay_s
        ch_out["software_chain"] = software_chain
        ch_out["full_rate_wav"] = os.path.abspath(fname)
        ch_out["rx_sidecar"] = os.path.abspath(_rx_sidecar_path(fname))
        ch_out["channel_iq_wav_subtype"] = channel_subtype
        ch_out.update(level_fields)
        ch_out["file_start_time"] = ch_file_start
        ch_out["channel_active_start_sample"] = int(start_samp)
        ch_out["channel_active_end_sample"] = int(end_samp)
        ch_out["channel_active_duration_s"] = float(end_samp - start_samp) / float(
            samplerate
        )
        # SNR on full-rate active slice (same estimator as the stream trap). Measuring
        # on already-LPF channel IQ inflates SNR because stopband ≈ empty.
        snr_peak_db, snr_mean_db, snr_windows = _snr_stats_from_fullrate_iq(
            iq_ch,
            int(samplerate),
            mix_hz=float(mix_hz),
            channel_lpf_hz=float(popts.channel_lpf_hz or default_channel_lpf_hz(cfg)),
            fft_size=int(popts.snr_fft_size or 4096),
        )
        side_peaks = (rx_side_for_slice.get("channel_snr_peak_db") or {}) if rx_side_for_slice else {}
        capture_peak = side_peaks.get(freq_hz_key(ch_hz))
        if capture_peak is None:
            capture_peak = side_peaks.get(str(float(ch_hz)))
        ch_out["snr_peak_db"] = float(snr_peak_db)
        ch_out["snr_mean_db"] = float(snr_mean_db)
        ch_out["snr_windows"] = int(snr_windows)
        if capture_peak is not None:
            try:
                ch_out["snr_capture_peak_db"] = float(capture_peak)
            except (TypeError, ValueError):
                pass
        ch_iq_timing = dict(ch_out.get("iq_timing") or output.get("iq_timing") or {})
        ch_iq_timing["iq_start_unix_approx"] = ch_file_start
        ch_iq_timing["full_rate_start_sample"] = int(start_samp)
        ch_iq_timing["full_rate_end_sample"] = int(end_samp)
        ch_out["iq_timing"] = ch_iq_timing
        if pulse_start_index is not None:
            ch_out["xcor_filename"] = channel_wav
            ch_out["xcor_samp_rate"] = out_rate
        with open(json_out, "w") as f:
            json.dump(ch_out, f, default=str, indent=4)
        logger.info(
            "wrote %s snr_peak=%.1f dB snr_mean=%.1f dB (n_win=%d)",
            json_out,
            snr_peak_db,
            snr_mean_db,
            snr_windows,
        )
        channel_wavs.append(channel_wav)
        audio_outs.append(audio_out)
        json_outs.append(json_out)
        mixes.append(mix_hz)
        channel_meta.append(
            {
                "channel_freq_hz": float(ch_hz),
                "mix_hz": float(mix_hz),
                "channel_wav": channel_wav,
                "channel_rx2_wav": channel_rx2_wav,
                "audio_wav": audio_out,
                "json": json_out,
                "xcor_samp_rate": out_rate,
                "active_start_sample": int(start_samp),
                "active_end_sample": int(end_samp),
                "duration_s": float(end_samp - start_samp) / float(samplerate),
                "iq_start_unix": ch_file_start,
                "snr_peak_db": float(snr_peak_db),
                "snr_mean_db": float(snr_mean_db),
            }
        )

    if not channel_wavs:
        logger.error("no channel products written after active-slice gate")
        return 1
    output["channel_mix_hz"] = mixes[0]
    output["channel_mixes_hz"] = mixes
    output["channels"] = channel_meta
    if pulse_start_index is not None:
        output["xcor_filename"] = channel_wavs[0]
        output["xcor_samp_rate"] = out_rate
    output["audio_filename"] = audio_outs[0]
    output["audio_filenames"] = audio_outs
    output["channel_filenames"] = channel_wavs
    json_out = json_outs[0]

    upload_ok: bool | None = None
    for channel_wav, audio_out, meta in zip(channel_wavs, audio_outs, channel_meta):
        ok = maybe_upload_after_processing(
            cfg=cfg,
            channel_iq_wav=channel_wav,
            audio_wav=audio_out,
            file_start_time=float(meta.get("iq_start_unix", file_start_time)),
            recording_wav_path=fname,
            center_freq_hz=meta.get("channel_freq_hz"),
            mlat_timing_ok=bool(mlat_timing_ok),
            channel_iq_rx2_wav=meta.get("channel_rx2_wav"),
            software_delay_s=software_delay_s,
            software_chain=software_chain,
            duration_s=meta.get("duration_s"),
        )
        if ok is True:
            upload_ok = True
        elif ok is False and upload_ok is not True:
            upload_ok = False
        elif ok is None and upload_ok is None:
            upload_ok = None
    logger.info("upload_done state=%s (None=disabled)", upload_ok)

    if cfg:
        for i, (channel_wav, audio_out, json_i, meta) in enumerate(
            zip(channel_wavs, audio_outs, json_outs, channel_meta)
        ):
            cfg_i = dict(cfg)
            if i > 0:
                clean = dict(cfg_i.get("cleanup") or {})
                clean["delete_full_rate_iq_wav"] = False
                clean["delete_adsb_sidecar_json"] = False
                cfg_i["cleanup"] = clean
            apply_configured_file_cleanup(
                cfg_i,
                full_rate_iq_wav=fname,
                channel_iq_wav=channel_wav,
                demod_audio_wav=audio_out,
                output_json=json_i,
                recording_wav_path=fname,
                upload_succeeded=upload_ok,
                channel_iq_rx2_wav=meta.get("channel_rx2_wav"),
                full_rate_iq_rx2_wav=_rx2_full_rate_path(fname, rx_side),
            )
    logger.info("process_recording finished for %s", fname)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
