#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-License-Identifier: GPL-3.0
#
# AM demod: stereo IQ WAV -> 8 kHz mono WAV (32-bit float default, or 16-bit PCM with --pcm16).
# Fast path: NumPy/SciPy (default). Legacy: GNU Radio flowgraph via --gr.

from __future__ import annotations

import argparse
import json
import os
import sys
from fractions import Fraction

import numpy as np

# Shared channel LPF + decimation (2.4 MHz -> 24 kHz) matches the old GR flowgraph.
from get_ch_bw_from_wav import (
    _channelize_and_resample,
    _read_stereo_iq_wav,
    default_channel_lpf_hz,
    CHANNELIZERS,
    default_channelizer,
    default_tune_offset_hz,
)

DEFAULT_INPUT_FILE = "recordings/1738526679.wav"
DEFAULT_SAMP_IN = 2_400_000
# Legacy name: value is the mixer offset in Hz (same as GNU Radio "offset_freq_khz").

# Max linear complex gain in _agc2_loose; overridable via config demod.agc_max_gain
_AGC_MAX_GAIN_DEFAULT = 56.0


def _config_path() -> str:
    """Honor ``--config`` / ``GUARDPOLICE_CONFIG`` via gp_config; else local config.json."""
    try:
        from gp_config import config_path

        return config_path()
    except Exception:
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config.json")


def _demod_config() -> dict:
    try:
        with open(_config_path()) as f:
            o = json.load(f).get("demod", {})
        return o if isinstance(o, dict) else {}
    except (OSError, json.JSONDecodeError):
        return {}


def default_agc_max_gain() -> float:
    """
    Cap pre-envelope AGC (complex) when envelope_mode=aggressive (0.25/median).
    """
    o = _demod_config()
    g = o.get("agc_max_gain", _AGC_MAX_GAIN_DEFAULT)
    try:
        return max(1.0, min(float(g), 10_000.0))
    except (TypeError, ValueError):
        return _AGC_MAX_GAIN_DEFAULT


def default_envelope_mode() -> str:
    """
    "slow" — RTLSDR-Airband-style: IIR of |x| then (env-lpf)/scale (no pre-|x| complex blow-up).
    "aggressive" — legacy: _agc2_loose on I/Q, then |x|.
    """
    o = _demod_config()
    m = o.get("envelope_mode", "slow")
    if m in ("slow", "aggressive"):
        return str(m)
    return "slow"


def default_envelope_iir_b() -> float:
    """First-order IIR: y[n] = (1-b)*y[n-1] + b*x[n] on the magnitude envelope."""
    o = _demod_config()
    try:
        b = float(o.get("envelope_iir_b", 0.005))
    except (TypeError, ValueError):
        b = 0.005
    return max(1e-6, min(b, 0.5))


def default_envelope_divisor() -> float:
    """Airband uses 1.5: (env - carr) / (carr * divisor)."""
    o = _demod_config()
    try:
        d = float(o.get("envelope_divisor", 1.5))
    except (TypeError, ValueError):
        d = 1.5
    return max(0.1, min(d, 20.0))


def default_fine_freq_correct() -> bool:
    o = _demod_config()
    return bool(o.get("fine_freq_correct", True))


def default_fine_freq_max_hz() -> float:
    o = _demod_config()
    try:
        v = float(o.get("fine_freq_max_hz", 2500.0))
    except (TypeError, ValueError):
        v = 2500.0
    return max(0.0, min(v, 12000.0))


def default_fine_freq_method() -> str:
    """
    How to estimate residual offset before de-rotation: fft_peak, phase_median, or
    auto (FFT when possible, else amplitude-weighted phase / median).
    """
    o = _demod_config()
    m = o.get("fine_freq_method", "auto")
    if m == "hybrid":
        m = "auto"
    if m in ("auto", "fft_peak", "phase_median"):
        return str(m)
    return "auto"


def default_enable_complex_dc_blocker() -> bool:
    """
    Pre-envelope complex moving-average subtract at 24 kHz.

    Default **false**: with the channel already mixed to DC, this removes carrier
    energy and distorts strong AM (raspy / “underwater”). Audio DC is already
    handled after the envelope. Keep available for A/B diagnosis only.
    """
    o = _demod_config()
    return bool(o.get("enable_complex_dc_blocker", False))


CHANNEL_RATE = 24_000
AUDIO_RATE = 8_000
# Remove carrier DC from the magnitude; global mean is a poor stand-in for long bursty AM.
_AUDIO_HP_HZ = 100.0
_KAISER_BETA = 8.0
# Int16 out: pre-RF-ADC clipping in *_channel.wav is already baked in; this reduces *demod* edge-clipping
# and harsh peaks. Increase toward 0.95 if output is too quiet. RF overload still needs lower gain.
_AUDIO_HEADROOM = 0.80
# Softer than hard clip(±32767): tames 99.5%–100% energy overs without heavy pumping.
_AUDIO_SOFT_TANH_REF = 26000.0


def default_envelope_8k_hpf_hz(mode: str | None = None) -> float:
    """8 kHz HPF: gentler for slow (post-envelope IIR) vs aggressive (raw |x|)."""
    m = (mode or default_envelope_mode()).lower()
    o = _demod_config()
    if m == "slow":
        try:
            h = float(o.get("envelope_8k_hpf_hz", 50.0))
        except (TypeError, ValueError):
            h = 50.0
    else:
        h = _AUDIO_HP_HZ
    return max(0.0, min(h, 0.45 * float(AUDIO_RATE)))


def _dc_blocker_cc(x: np.ndarray, width: int = 32) -> np.ndarray:
    """
    Highpass via ``x - moving_average(x)`` on I and Q separately. GNU Radio's
    ``dc_blocker_cc`` uses a long-constant recursive form instead; the frequency
    responses differ. Applied *before* ``|x|``, this is not a substitute for
    post-audio DC removal and can change the *magnitude* in ways pure envelope
    demod would not (worth A/B on tough AM).
    """
    from scipy.ndimage import uniform_filter1d

    ur = uniform_filter1d(x.real, width, mode="reflect")
    ui = uniform_filter1d(x.imag, width, mode="reflect")
    return (x.real - ur) + 1j * (x.imag - ui)


def _agc2_loose(x: np.ndarray, *, agc_max_gain: float | None = None) -> np.ndarray:
    m = float(np.median(np.abs(x)))
    if m < 1e-9:
        return x
    cap = float(agc_max_gain if agc_max_gain is not None else default_agc_max_gain())
    # 0.25: more headroom in complex than 0.3 before |x| (fewer edge clips on transients)
    g = 0.25 / m
    g = min(g, cap)
    return x * g


def _resample_cplx(iq: np.ndarray, fs_in: int, fs_out: int) -> np.ndarray:
    from scipy import signal

    F = Fraction(fs_out, fs_in).limit_denominator(1_000_000)
    return signal.resample_poly(
        iq, F.numerator, F.denominator, window=("kaiser", _KAISER_BETA)
    )


def _envelope_to_audio_int16(
    env_8k: np.ndarray, *, hpf_hz: float
) -> np.ndarray:
    """
    Level + optional high-pass. ``hpf_hz`` 0: mean removal only (for already AC
    demod, e.g. slow envelope mode). Else 2nd-order Butterworth highpass.
    """
    from scipy import signal

    a = np.asarray(env_8k, dtype=np.float64, order="C")
    if a.size < 8:
        return np.zeros(a.shape[0], dtype=np.int16)

    if hpf_hz > 1e-6:
        sos = signal.butter(2, hpf_hz, btype="high", fs=AUDIO_RATE, output="sos")
        a = signal.sosfilt(sos, a)
    a = a - float(np.mean(a))
    p99 = float(np.percentile(np.abs(a), 99.5))
    peak = float(np.max(np.abs(a)))
    ref = p99 if p99 > 1e-9 else (peak if peak > 1e-9 else 1.0)
    a = (a / ref) * (32000.0 * _AUDIO_HEADROOM)
    t = _AUDIO_SOFT_TANH_REF
    a = t * np.tanh(a / t)
    return np.clip(a, -32768, 32767).astype(np.int16)


def _envelope_to_audio_float32(env_8k: np.ndarray, *, hpf_hz: float) -> np.ndarray:
    """
    Same chain as int16, but no tanh hard squash: output ~±0.92 nominal so
    waveforms that exceed 16-bit can be inspected without quantizer foldover.
    """
    from scipy import signal

    a = np.asarray(env_8k, dtype=np.float64, order="C")
    if a.size < 8:
        return np.zeros(a.shape[0], dtype=np.float32)

    if hpf_hz > 1e-6:
        sos = signal.butter(2, hpf_hz, btype="high", fs=AUDIO_RATE, output="sos")
        a = signal.sosfilt(sos, a)
    a = a - float(np.mean(a))
    p99 = float(np.percentile(np.abs(a), 99.5))
    peak = float(np.max(np.abs(a)))
    ref = p99 if p99 > 1e-9 else (peak if peak > 1e-9 else 1.0)
    a = (a / ref) * 0.92
    return a.astype(np.float32)


def _write_mono_audio_wav(
    out_path: str, env_8k: np.ndarray, *, use_pcm16: bool, hpf_8k_hz: float
) -> str:
    try:
        import soundfile as sf
    except ImportError as e:
        raise SystemExit("Install soundfile: pip install soundfile") from e

    if use_pcm16:
        audio = _envelope_to_audio_int16(env_8k, hpf_hz=hpf_8k_hz)
        subtype = "PCM_16"
    else:
        audio = _envelope_to_audio_float32(env_8k, hpf_hz=hpf_8k_hz)
        subtype = "FLOAT"
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    sf.write(out_path, audio, AUDIO_RATE, subtype=subtype, format="WAV")
    return out_path




def _estimate_residual_hz_phase(x_24: np.ndarray, fs: float) -> float:
    """
    Median phase-increment. AM causes phase noise at low |x| — weight by
    min(|n|,|n-1|) and ignore the weakest 85% of samples.
    """
    if x_24.size < 4:
        return 0.0
    z = x_24[1:] * np.conj(x_24[:-1])
    magj = np.minimum(np.abs(x_24[1:]), np.abs(x_24[:-1])).astype(np.float64, copy=False)
    m0 = float(np.median(magj)) + 1e-12
    mask = magj > 0.15 * m0
    if np.count_nonzero(mask) < 16:
        mask = np.ones(z.shape, dtype=bool)
    ang = np.angle(z[mask])
    med = float(np.median(ang))
    return med * fs / (2.0 * np.pi)


def _estimate_residual_hz_fft(
    x_24: np.ndarray, fs: float, max_hz: float, *, floor_hz: float = 30.0
) -> float:
    """
    Find strongest spectral line in |f| in [floor_hz, max_hz] — the residual
    carrier when off-center. More stable than raw phase for AM.
    """
    n = int(x_24.size)
    if n < 256:
        return float("nan")
    nseg = min(n, 131072)
    seg = np.asarray(x_24[:nseg], dtype=np.complex128)
    w = np.hanning(nseg)
    s = seg * w
    spec = np.fft.fft(s)
    p = (np.abs(spec) ** 2).astype(np.float64, copy=False)
    freqs = np.fft.fftfreq(nseg, 1.0 / float(fs))
    m = (np.abs(freqs) >= float(floor_hz)) & (np.abs(freqs) <= float(max_hz))
    if not np.any(m):
        return float("nan")
    p2 = p.copy()
    p2[~m] = 0.0
    k = int(np.argmax(p2))
    return float(freqs[k])


def _apply_fine_freq_correction(
    x_24: np.ndarray, max_hz: float, method: str
) -> tuple[np.ndarray, float, str]:
    method_l = (method or "auto").lower()
    fs = float(CHANNEL_RATE)
    est: float
    how = method_l
    if method_l in ("auto", "hybrid"):
        est_fft = _estimate_residual_hz_fft(x_24, fs, max_hz)
        est_ph = _estimate_residual_hz_phase(x_24, fs)
        fft_ok = (
            np.isfinite(est_fft)
            and 30.0 <= abs(est_fft) <= max_hz + 1e-6
        )
        if fft_ok:
            if (
                np.isfinite(est_ph)
                and abs(est_ph) > 20.0
                and abs(est_fft - est_ph) > 300.0
            ):
                # Spurious peak vs AM phase: prefer phase
                est, how = est_ph, "phase_median (disagree w/fft)"
            else:
                est, how = est_fft, "fft_peak"
        elif np.isfinite(est_ph) and abs(est_ph) >= 5.0:
            est, how = est_ph, "phase_median"
        else:
            est, how = (est_ph if np.isfinite(est_ph) else 0.0), "phase_median"
    elif method_l == "fft_peak":
        est = _estimate_residual_hz_fft(x_24, fs, max_hz)
        if not np.isfinite(est):
            est = _estimate_residual_hz_phase(x_24, fs)
            how = "phase_median (fft fallback)"
        else:
            how = "fft_peak"
    else:
        est = _estimate_residual_hz_phase(x_24, fs)
        how = "phase_median"
    if not np.isfinite(est):
        return x_24, 0.0, how
    est = max(-max_hz, min(max_hz, est))
    if abs(est) < 1.0:
        return x_24, 0.0, how
    n = np.arange(x_24.size, dtype=np.float64)
    rot = np.exp(-1j * 2.0 * np.pi * est * n / fs)
    return (x_24 * rot.astype(np.complex64, copy=False)), est, how


def _baseband_24k_to_audio_8k(
    x_24: np.ndarray,
    *,
    envelope_mode: str,
    agc_max_gain: float | None,
    envelope_iir_b: float,
    envelope_divisor: float,
    fine_freq_correct: bool,
    fine_freq_max_hz: float,
    fine_freq_method: str,
) -> np.ndarray:
    """
    Complex at CHANNEL_RATE: optional aggressive pre-|x| AGC, then slow envelope
    tracking (IIR of magnitude, like RTLSDR-Airband) or raw magnitude, then
    resample to AUDIO_RATE.
    """
    from scipy import signal

    x_24 = np.asarray(x_24, dtype=np.complex64)
    if fine_freq_correct:
        x_24, est_hz, fhow = _apply_fine_freq_correction(
            x_24, float(fine_freq_max_hz), fine_freq_method
        )
        if abs(est_hz) >= 15.0:
            print(
                f"demod fine freq: {fhow}  {est_hz:+.1f} Hz  "
                f"(max±{float(fine_freq_max_hz):.0f} Hz search)"
            )
    if envelope_mode == "aggressive":
        x_24 = _agc2_loose(x_24, agc_max_gain=agc_max_gain)
    mag = np.abs(x_24).astype(np.float64, copy=False)
    if envelope_mode == "slow":
        b = float(envelope_iir_b)
        bb = [b]
        aa = [1.0, -(1.0 - b)]
        carr = signal.lfilter(bb, aa, mag)
        a24 = (mag - carr) / (carr * float(envelope_divisor) + 1e-8)
        a24 = np.clip(a24, -0.99, 0.99)
    else:
        a24 = mag
    return signal.resample_poly(
        a24, AUDIO_RATE, CHANNEL_RATE, window=("kaiser", _KAISER_BETA)
    )


def _resolve_envelope_knobs(
    envelope_mode: str | None,
    agc_max_gain: float | None,
    envelope_iir_b: float | None,
    envelope_divisor: float | None,
    hpf_8k_hz: float | None,
    fine_freq_correct: bool | None,
    fine_freq_max_hz: float | None,
    fine_freq_method: str | None,
) -> tuple[str, float | None, float, float, float, bool, float, str]:
    m = (envelope_mode or default_envelope_mode()).lower()
    if m not in ("slow", "aggressive"):
        m = "slow"
    b = float(envelope_iir_b) if envelope_iir_b is not None else default_envelope_iir_b()
    d = float(envelope_divisor) if envelope_divisor is not None else default_envelope_divisor()
    h = float(hpf_8k_hz) if hpf_8k_hz is not None else default_envelope_8k_hpf_hz(m)
    h = max(0.0, min(h, 0.45 * float(AUDIO_RATE)))
    ff = bool(fine_freq_correct) if fine_freq_correct is not None else default_fine_freq_correct()
    fm = float(fine_freq_max_hz) if fine_freq_max_hz is not None else default_fine_freq_max_hz()
    fm = max(0.0, min(fm, 12000.0))
    fmeth = (fine_freq_method or default_fine_freq_method())
    fmeth = fmeth if fmeth in ("auto", "fft_peak", "phase_median", "hybrid") else "auto"
    if fmeth == "hybrid":
        fmeth = "auto"
    return m, agc_max_gain, b, d, h, ff, fm, fmeth


def run_fast(
    input_filename: str,
    offset_freq_hz: int,
    samp_rate: int,
    channel_wav: str | None = None,
    channel_samp_rate: int = 100_000,
    *,
    use_pcm16: bool = False,
    channel_lpf_hz: float | None = None,
    channelizer: str | None = None,
    agc_max_gain: float | None = None,
    envelope_mode: str | None = None,
    envelope_iir_b: float | None = None,
    envelope_divisor: float | None = None,
    hpf_8k_hz: float | None = None,
    fine_freq_correct: bool | None = None,
    fine_freq_max_hz: float | None = None,
    fine_freq_method: str | None = None,
    enable_complex_dc_blocker: bool | None = None,
) -> str:
    out_path = input_filename.replace(".wav", "_audio.wav")
    do_cc_dc = (
        default_enable_complex_dc_blocker()
        if enable_complex_dc_blocker is None
        else bool(enable_complex_dc_blocker)
    )

    if channel_wav:
        if not os.path.isfile(channel_wav):
            raise SystemExit(f"Channel WAV not found: {channel_wav}")
        iq_ch, fs_ch = _read_stereo_iq_wav(channel_wav)
        if fs_ch != channel_samp_rate:
            if abs(fs_ch - channel_samp_rate) / max(channel_samp_rate, 1) > 0.01:
                print(
                    f"Warning: channel rate {fs_ch} != --channel-samp-rate "
                    f"{channel_samp_rate}; using file rate.",
                    file=sys.stderr,
                )
            channel_samp_rate = fs_ch
        return demod_from_100k_iq_in_memory(
            iq_ch,
            channel_samp_rate,
            out_path,
            use_pcm16=use_pcm16,
            agc_max_gain=agc_max_gain,
            envelope_mode=envelope_mode,
            envelope_iir_b=envelope_iir_b,
            envelope_divisor=envelope_divisor,
            hpf_8k_hz=hpf_8k_hz,
            fine_freq_correct=fine_freq_correct,
            fine_freq_max_hz=fine_freq_max_hz,
            fine_freq_method=fine_freq_method,
            enable_complex_dc_blocker=enable_complex_dc_blocker,
        )

    iq, fs_file = _read_stereo_iq_wav(input_filename)
    if fs_file != samp_rate:
        if abs(fs_file - samp_rate) / max(samp_rate, 1) > 0.01:
            print(
                f"Warning: WAV rate {fs_file} != --samp-rate {samp_rate}; using file rate.",
                file=sys.stderr,
            )
        samp_rate = fs_file

    ch = (
        default_channel_lpf_hz()
        if channel_lpf_hz is None
        else float(channel_lpf_hz)
    )
    x = _channelize_and_resample(
        iq,
        samp_rate,
        float(offset_freq_hz),
        CHANNEL_RATE,
        channel_lpf_hz=ch,
        channelizer=channelizer or default_channelizer(),
    )
    if do_cc_dc:
        x = _dc_blocker_cc(x, 32)
    em, ag, b, d, hpf8, ff, fmax, fmeth = _resolve_envelope_knobs(
        envelope_mode, agc_max_gain, envelope_iir_b, envelope_divisor, hpf_8k_hz,
        fine_freq_correct, fine_freq_max_hz, fine_freq_method,
    )
    a8k = _baseband_24k_to_audio_8k(
        x,
        envelope_mode=em,
        agc_max_gain=ag,
        envelope_iir_b=b,
        envelope_divisor=d,
        fine_freq_correct=ff,
        fine_freq_max_hz=fmax,
        fine_freq_method=fmeth,
    )
    return _write_mono_audio_wav(
        out_path, a8k, use_pcm16=use_pcm16, hpf_8k_hz=hpf8
    )


def demod_from_100k_iq_in_memory(
    iq_100k: np.ndarray,
    channel_samp_rate: int,
    out_audio_path: str,
    *,
    use_pcm16: bool = False,
    agc_max_gain: float | None = None,
    envelope_mode: str | None = None,
    envelope_iir_b: float | None = None,
    envelope_divisor: float | None = None,
    hpf_8k_hz: float | None = None,
    fine_freq_correct: bool | None = None,
    fine_freq_max_hz: float | None = None,
    fine_freq_method: str | None = None,
    enable_complex_dc_blocker: bool | None = None,
) -> str:
    """
    AM demod from 100 kS/s float complex (same data as a loaded *_channel.wav),
    no intermediate reads. Writes *_audio path when given a full path.
    """
    do_cc_dc = (
        default_enable_complex_dc_blocker()
        if enable_complex_dc_blocker is None
        else bool(enable_complex_dc_blocker)
    )
    x = _resample_cplx(iq_100k, channel_samp_rate, CHANNEL_RATE)
    if do_cc_dc:
        x = _dc_blocker_cc(x, 32)
    em, ag, b, d, hpf8, ff, fmax, fmeth = _resolve_envelope_knobs(
        envelope_mode, agc_max_gain, envelope_iir_b, envelope_divisor, hpf_8k_hz,
        fine_freq_correct, fine_freq_max_hz, fine_freq_method,
    )
    a8k = _baseband_24k_to_audio_8k(
        x,
        envelope_mode=em,
        agc_max_gain=ag,
        envelope_iir_b=b,
        envelope_divisor=d,
        fine_freq_correct=ff,
        fine_freq_max_hz=fmax,
        fine_freq_method=fmeth,
    )
    return _write_mono_audio_wav(
        out_audio_path, a8k, use_pcm16=use_pcm16, hpf_8k_hz=hpf8
    )


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="AM demod from stereo IQ WAV — fast (SciPy) by default, GNU Radio with --gr."
    )
    p.add_argument(
        "-f",
        "--input-filename",
        "--input-file",
        dest="input_filename",
        type=str,
        default=DEFAULT_INPUT_FILE,
    )
    p.add_argument(
        "--offset-freq-khz",
        dest="offset_freq_khz",
        type=int,
        default=int(default_tune_offset_hz()),
        help=(
            "Mixer offset in Hz (legacy flag name). Default: tune_offset_hz from config.json "
            "[default: %(default)s]."
        ),
    )
    p.add_argument(
        "--samp-rate", dest="samp_rate", type=int, default=DEFAULT_SAMP_IN
    )
    p.add_argument(
        "--channel-wav",
        dest="channel_wav",
        type=str,
        default=None,
        help=(
            "Pre-channelized stereo IQ (e.g. from get_ch_bw_from_wav.py at 100 kS/s). "
            "Skips 2.4 MHz mix/LPF. Use the same --input-file to name _audio output."
        ),
    )
    p.add_argument(
        "--channel-samp-rate",
        dest="channel_samp_rate",
        type=int,
        default=100_000,
        help="Sample rate of --channel-wav [default: %(default)s]",
    )
    p.add_argument(
        "--agc-max-gain",
        dest="agc_max_gain",
        type=float,
        default=None,
        help=(
            "When --envelope-mode aggressive: cap complex AGC (pre-|x|). "
            "Default from config demod.agc_max_gain."
        ),
    )
    p.add_argument(
        "--envelope-mode",
        dest="envelope_mode",
        choices=["slow", "aggressive"],
        default=None,
        help=(
            "slow: IIR of |x| then (env-lpf)/divisor (default). "
            "aggressive: legacy 0.25/median on I/Q before |x|."
        ),
    )
    p.add_argument(
        "--fine-freq-method",
        dest="fine_freq_method",
        choices=["auto", "fft_peak", "phase_median"],
        default=None,
        help=(
            "Residual offset estimate before de-rotate: auto (default from config) "
            "tries spectral peak, then phase. Overrides demod.fine_freq_method in config.json."
        ),
    )
    p.add_argument(
        "--no-complex-dc-block",
        dest="no_complex_dc_block",
        action="store_true",
        help=(
            "Skip I/Q moving-average DC removal at 24 kHz before |x|. "
            "Config: demod.enable_complex_dc_blocker (default false)."
        ),
    )
    p.add_argument(
        "--gr",
        action="store_true",
        help="Use legacy GNU Radio flowgraph (slow for short files; ignores --channel-wav).",
    )
    p.add_argument(
        "--pcm16",
        action="store_true",
        help="16-bit int audio (smaller). Default: 32-bit float WAV for headroom / clip inspection.",
    )
    p.add_argument(
        "--channel-lpf-hz",
        dest="channel_lpf_hz",
        type=float,
        default=None,
        help="Channel LPF cutoff (Hz); default from config.json (same as get_ch_bw_from_wav).",
    )
    p.add_argument(
        "--channelizer",
        choices=CHANNELIZERS,
        default=None,
        help="Channel filter chain (see get_ch_bw_from_wav). Default: channelizer in config.json, else fir.",
    )
    return p


def _run_gnuradio_legacy(options) -> int:
    from gnuradio import analog
    from gnuradio import blocks
    from gnuradio import filter as grfilter
    from gnuradio import gr
    from gnuradio.filter import firdes
    from gnuradio.fft import window
    import signal as sig

    class demod_am_from_wav(gr.top_block):
        def __init__(
            self,
            input_filename="recordings/1738526679.wav",
            offset_freq_khz=int(default_tune_offset_hz()),
            samp_rate=2_400_000,
        ):
            gr.top_block.__init__(self, "Not titled yet", catch_exceptions=True)

            self.input_filename = input_filename
            self.offset_freq_khz = offset_freq_khz
            self.samp_rate = samp_rate

            self.variable_low_pass_filter_taps_0 = firdes.low_pass(
                samp_rate / 10_000,
                samp_rate,
                5_000,
                1_000,
                window.WIN_HAMMING,
                6.76,
            )
            self.rational_resampler_xxx_0 = grfilter.rational_resampler_ccc(
                interpolation=1,
                decimation=100,
                taps=[],
                fractional_bw=0,
            )
            self.freq_xlating_fir_filter_xxx_0 = grfilter.freq_xlating_fir_filter_ccc(
                1,
                self.variable_low_pass_filter_taps_0,
                offset_freq_khz,
                samp_rate,
            )
            self.dc_blocker_xx_0_0 = grfilter.dc_blocker_cc(32, True)
            self.dc_blocker_xx_0 = grfilter.dc_blocker_ff(32, True)
            self.blocks_wavfile_source_0 = blocks.wavfile_source(
                str(input_filename), False
            )
            out_audio = str(input_filename).replace(".wav", "_audio.wav")
            self.blocks_wavfile_sink_0_0 = blocks.wavfile_sink(
                out_audio,
                1,
                8_000,
                blocks.FORMAT_WAV,
                blocks.FORMAT_PCM_16,
                False,
            )
            self.blocks_float_to_complex_0 = blocks.float_to_complex(1)
            self.analog_am_demod_cf_0 = analog.am_demod_cf(
                channel_rate=(samp_rate / 100),
                audio_decim=3,
                audio_pass=8_000,
                audio_stop=10_000,
            )
            self.analog_agc2_xx_0 = analog.agc2_cc(1e-3, 1e-5, 1.0, 1, 10_000)

            self.connect(
                (self.analog_agc2_xx_0, 0), (self.analog_am_demod_cf_0, 0)
            )
            self.connect(
                (self.analog_am_demod_cf_0, 0), (self.dc_blocker_xx_0, 0)
            )
            self.connect(
                (self.blocks_float_to_complex_0, 0),
                (self.freq_xlating_fir_filter_xxx_0, 0),
            )
            self.connect(
                (self.blocks_wavfile_source_0, 0),
                (self.blocks_float_to_complex_0, 0),
            )
            self.connect(
                (self.blocks_wavfile_source_0, 1),
                (self.blocks_float_to_complex_0, 1),
            )
            self.connect(
                (self.dc_blocker_xx_0, 0), (self.blocks_wavfile_sink_0_0, 0)
            )
            self.connect(
                (self.dc_blocker_xx_0_0, 0), (self.analog_agc2_xx_0, 0)
            )
            self.connect(
                (self.freq_xlating_fir_filter_xxx_0, 0),
                (self.rational_resampler_xxx_0, 0),
            )
            self.connect(
                (self.rational_resampler_xxx_0, 0),
                (self.dc_blocker_xx_0_0, 0),
            )

    tb = demod_am_from_wav(
        input_filename=options.input_filename,
        offset_freq_khz=options.offset_freq_khz,
        samp_rate=options.samp_rate,
    )

    def h(*_a):
        tb.stop()
        tb.wait()
        sys.exit(0)

    sig.signal(sig.SIGINT, h)
    sig.signal(sig.SIGTERM, h)
    tb.start()
    tb.wait()
    return 0


def main() -> int:
    p = build_arg_parser()
    options = p.parse_args()

    try:
        import scipy  # noqa: F401
    except ImportError:
        if not options.gr:
            print(
                "Fast path requires SciPy. Install: pip install scipy\n"
                "Or run with --gr to use GNU Radio (slower).",
                file=sys.stderr,
            )
            return 1

    if options.gr:
        if options.channel_wav:
            print(
                "Error: --gr does not use --channel-wav; omit one of them.",
                file=sys.stderr,
            )
            return 1
        return _run_gnuradio_legacy(options)

    try:
        out = run_fast(
            options.input_filename,
            options.offset_freq_khz,
            options.samp_rate,
            channel_wav=options.channel_wav,
            channel_samp_rate=options.channel_samp_rate,
            use_pcm16=options.pcm16,
            channel_lpf_hz=options.channel_lpf_hz,
            channelizer=options.channelizer,
            agc_max_gain=options.agc_max_gain,
            envelope_mode=options.envelope_mode,
            fine_freq_method=options.fine_freq_method,
            enable_complex_dc_blocker=(
                False if options.no_complex_dc_block else None
            ),
        )
        print(out)
        return 0
    except SystemExit as e:
        code = e.code
        if code is None:
            return 0
        if isinstance(code, int):
            return code
        return 1
    except Exception as e:  # pragma: no cover
        print(f"Error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
