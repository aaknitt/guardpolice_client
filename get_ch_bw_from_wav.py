#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-License-Identifier: GPL-3.0
#
# Channelize stereo IQ WAV -> LPF + decimate to output rate (default 100 kS/s)
# complex as interleaved I/Q. Fast path: NumPy/SciPy (no GNU Radio runtime).

from __future__ import annotations

import argparse
import functools
import json
import os
import sys
from fractions import Fraction
from typing import Any

import numpy as np

DEFAULT_INPUT_FILE = "recordings/1738526679.wav"
DEFAULT_SAMP_IN = 2_400_000
DEFAULT_OUT_RATE = 100_000
# If tune_offset_hz is absent from config.json, use this (Hz): LO = freq*1e6 - offset; post demod mix +offset.
DEFAULT_TUNE_OFFSET_HZ = 400_000.0
DEFAULT_CHANNEL_LPF_HZ = 5000.0


def _config_path() -> str:
    from gp_config import config_path

    return config_path()


def default_tune_offset_hz() -> float:
    """Mixer offset in Hz (same as rtl_wavetrap LO offset from config freq)."""
    try:
        with open(_config_path()) as f:
            v = float(json.load(f).get("tune_offset_hz", DEFAULT_TUNE_OFFSET_HZ))
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        v = DEFAULT_TUNE_OFFSET_HZ
    return max(1_000.0, min(v, 1_200_000.0))


def default_channel_lpf_hz() -> float:
    """One-sided baseband LPF cutoff (Hz) from config.json, or DEFAULT_CHANNEL_LPF_HZ."""
    try:
        with open(_config_path()) as f:
            v = float(json.load(f).get("channel_lpf_hz", DEFAULT_CHANNEL_LPF_HZ))
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        v = DEFAULT_CHANNEL_LPF_HZ
    return max(200.0, min(v, 500_000.0))


def default_channel_out_rate_hz() -> int:
    """Channel IQ artifact rate (Hz). Lower (e.g. 25000–50000) saves CPU/disk; keep ≥~2.5× LPF."""
    try:
        with open(_config_path()) as f:
            v = int(json.load(f).get("channel_out_rate_hz", DEFAULT_OUT_RATE))
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        v = DEFAULT_OUT_RATE
    return max(8_000, min(v, 2_000_000))


#: ``fir``: linear-phase Kaiser FIR at the full input rate, then resample (reference chain).
#: ``polyphase``: zero-delay multistage decimation, same passband, several times less CPU.
CHANNELIZERS = ("fir", "polyphase")
DEFAULT_CHANNELIZER = "fir"


def channelizer_name(value: Any) -> str:
    v = str(value or DEFAULT_CHANNELIZER).strip().lower()
    if v not in CHANNELIZERS:
        raise ValueError(f"channelizer {value!r}: expected one of {', '.join(CHANNELIZERS)}")
    return v


def default_channelizer() -> str:
    """``channelizer`` from config.json, or DEFAULT_CHANNELIZER."""
    try:
        with open(_config_path()) as f:
            v = json.load(f).get("channelizer")
    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return DEFAULT_CHANNELIZER
    return channelizer_name(v)


def _clamp_channel_lpf_hz(hz: float, fs_in: int) -> float:
    """Keep LPF below ~0.45 * Nyquist for Butterworth stability."""
    lim = 0.45 * 0.5 * float(fs_in)
    h = float(hz)
    if h > lim:
        print(
            f"Warning: channel_lpf_hz {h:.0f} Hz > 0.45*Nyquist ({lim:.0f} Hz); clamping.",
            file=sys.stderr,
        )
        h = lim
    return max(200.0, h)


def _read_stereo_iq_wav(path: str) -> tuple[np.ndarray, int]:
    try:
        import soundfile as sf
    except ImportError as e:
        raise SystemExit("Install soundfile: pip install soundfile") from e

    data, sr = sf.read(path, dtype="float32", always_2d=True)
    if data.shape[1] < 2:
        raise SystemExit("Expected stereo IQ (2 channels).")
    iq = data[:, 0] + 1j * data[:, 1]
    return iq, int(sr)


# Lower beta = a bit less anti-alias stopping power, ~faster resampling on low-power CPUs
_KAISER_BETA = 8.0
# Kaiser FIR for linear-phase path: cap length for Pi-class CPUs (transition widens if needed).
_MAX_CHANNEL_FIR_TAPS = 3001
_FIR_STOP_ATT_DB = 60.0


def _lpf_transition_hz(cut_hz: float) -> float:
    """Transition width (Hz), same rule as legacy GNU Radio get_ch path."""
    return max(400.0, min(4000.0, cut_hz * 0.22 + 200.0))


def _design_linear_phase_channel_taps(
    fs_in: int,
    channel_lpf_hz: float,
    *,
    stop_db: float = _FIR_STOP_ATT_DB,
    max_taps: int = _MAX_CHANNEL_FIR_TAPS,
) -> np.ndarray:
    """Odd-length symmetric lowpass FIR; passband group delay = (len-1)/2 samples at fs_in."""
    from scipy import signal

    cut = _clamp_channel_lpf_hz(channel_lpf_hz, fs_in)
    trans0 = _lpf_transition_hz(cut)
    nyq = 0.5 * float(fs_in)
    width_norm = trans0 / nyq
    widened = False
    while True:
        n, beta = signal.kaiserord(stop_db, width_norm)
        n |= 1
        if n <= max_taps:
            b = signal.firwin(
                n,
                cut,
                window=("kaiser", beta),
                fs=float(fs_in),
                pass_zero="lowpass",
            )
            if widened:
                print(
                    f"Note: linear-phase FIR transition widened (width_norm={width_norm:.5f}); "
                    f"taps={n}, nominal trans {trans0:.0f} Hz.",
                    file=sys.stderr,
                )
            return b.astype(np.float32, copy=False)
        widened = True
        width_norm *= 1.15
        if width_norm > 0.48:
            n = max_taps | 1
            trans_eff = width_norm * nyq
            print(
                f"Warning: linear-phase FIR taps clamped to {n}; stopband relaxed "
                f"(transition ~{trans_eff:.0f} Hz).",
                file=sys.stderr,
            )
            return signal.firwin(
                n,
                cut,
                width=trans_eff,
                window="kaiser",
                fs=float(fs_in),
                pass_zero="lowpass",
            ).astype(np.float32, copy=False)


def _fir_lfilter_complex(b: np.ndarray, x: np.ndarray) -> np.ndarray:
    """Causal FIR: same as lfilter(b, 1, x) on I and Q; uses overlap-add for speed."""
    from scipy import signal

    # float32 oaconvolve: same linear-phase intent, much less peak RAM than float64.
    b32 = np.ascontiguousarray(b, dtype=np.float32)
    xr = np.ascontiguousarray(x.real, dtype=np.float32)
    xi = np.ascontiguousarray(x.imag, dtype=np.float32)
    br = signal.oaconvolve(xr, b32, mode="full")[: x.size]
    bi = signal.oaconvolve(xi, b32, mode="full")[: x.size]
    return (br + 1j * bi).astype(np.complex64, copy=False)


def _resample_poly_cplx(x: np.ndarray, fs_in: int, fs_out: int) -> np.ndarray:
    from scipy import signal

    if int(fs_in) == int(fs_out):
        return x
    F = Fraction(int(fs_out), int(fs_in)).limit_denominator(100_000)
    return signal.resample_poly(x, F.numerator, F.denominator, window=("kaiser", _KAISER_BETA))


_MIX_BLOCK = 1 << 16


def _mix_to_baseband(iq: np.ndarray, fs_in: int, mix_hz: float, sample_origin: int = 0) -> np.ndarray:
    """
    ``iq * exp(-2πj·mix·n/fs)`` for absolute sample index ``n = sample_origin + k``.
    Phase is reduced modulo one cycle in float64 per block: a float32 ``omega·n`` loses
    phase precision with ``n`` (tens of degrees rms by ~5 s at 3 MS/s).
    """
    cyc = float(mix_hz) / float(fs_in)
    base = np.exp(-2j * np.pi * ((cyc * np.arange(_MIX_BLOCK, dtype=np.float64)) % 1.0)).astype(np.complex64)
    out = np.empty(iq.size, dtype=np.complex64)
    for s0 in range(0, iq.size, _MIX_BLOCK):
        e = min(_MIX_BLOCK, iq.size - s0)
        rot = np.complex64(np.exp(-2j * np.pi * ((cyc * float(int(sample_origin) + s0)) % 1.0)))
        np.multiply(iq[s0 : s0 + e], base[:e] * rot, out=out[s0 : s0 + e])
    return out


#: Stopband of the short anti-alias stages around the channel FIR (polyphase path).
_POLY_STAGE_ATT_DB = 90.0


def _kaiser_lowpass(fs: float, pass_hz: float, stop_hz: float, att_db: float) -> np.ndarray:
    from scipy import signal

    n, beta = signal.kaiserord(att_db, (stop_hz - pass_hz) / (0.5 * fs))
    n |= 1
    return signal.firwin(n, 0.5 * (pass_hz + stop_hz), window=("kaiser", beta), fs=fs).astype(np.float32)


@functools.lru_cache(maxsize=16)
def _polyphase_plan(fs_in: int, out_rate: int, cut: float) -> dict[str, Any]:
    """
    Short FIR + integer decimation to ``mid`` (largest divisor of ``fs_in`` keeping
    ≥4× ``out_rate``), the channel FIR at ``mid``, then a short rational resample to
    ``out_rate`` (skipped when ``mid`` is an integer multiple). Every stage is symmetric and
    applied centred, so the chain adds no delay.
    """
    edge = cut + _lpf_transition_hz(cut)
    d1 = max(d for d in range(1, max(1, fs_in // (4 * out_rate)) + 1) if fs_in % d == 0)
    mid = fs_in // d1
    b1 = _kaiser_lowpass(fs_in, edge, mid - edge, _POLY_STAGE_ATT_DB) if d1 > 1 else None
    b2 = _design_linear_phase_channel_taps(mid, cut, max_taps=1 << 20).astype(np.float32)
    fr = Fraction(int(out_rate), mid)
    up, dn = fr.numerator, fr.denominator
    b3 = _kaiser_lowpass(mid * up, edge, out_rate - edge, _POLY_STAGE_ATT_DB) if up > 1 else None
    chain = f"poly/d{d1}k{0 if b1 is None else len(b1)}+fir{len(b2)}@{mid}"
    if b3 is not None:
        chain += f"+r{up}/{dn}k{len(b3)}"
    return {"d1": d1, "mid": mid, "b1": b1, "b2": b2, "up": up, "dn": dn, "b3": b3, "chain": chain}


def _fir_centered_complex(b: np.ndarray, x: np.ndarray) -> np.ndarray:
    """Symmetric FIR applied without delay (output sample k aligned with input sample k)."""
    from scipy import signal

    d = (len(b) - 1) // 2
    br = signal.oaconvolve(np.ascontiguousarray(x.real), b, mode="full")[d : d + x.size]
    bi = signal.oaconvolve(np.ascontiguousarray(x.imag), b, mode="full")[d : d + x.size]
    return (br + 1j * bi).astype(np.complex64, copy=False)


def _channelize_polyphase(x: np.ndarray, fs_in: int, out_rate: int, cut: float) -> np.ndarray:
    from scipy import signal

    plan = _polyphase_plan(int(fs_in), int(out_rate), float(cut))
    if plan["b1"] is not None:
        x = signal.resample_poly(x, 1, plan["d1"], window=plan["b1"]).astype(np.complex64, copy=False)
    y = _fir_centered_complex(plan["b2"], x)
    if plan["b3"] is None:
        return np.ascontiguousarray(y[:: plan["dn"]])
    return signal.resample_poly(y, plan["up"], plan["dn"], window=plan["b3"]).astype(np.complex64, copy=False)


def _channelize_and_resample(
    iq: np.ndarray,
    fs_in: int,
    mix_hz: float,
    out_rate: int,
    *,
    channel_lpf_hz: float = DEFAULT_CHANNEL_LPF_HZ,
    channelizer: str = DEFAULT_CHANNELIZER,
    sample_origin: int = 0,
) -> np.ndarray:
    """
    Mix to baseband, LPF, decimate to ``out_rate``.

    ``channelizer``: one of :data:`CHANNELIZERS`; ``polyphase`` is :func:`_polyphase_plan`.

    ``sample_origin``: absolute full-rate sample index of ``iq[0]`` (for correct
    mix phase when ``iq`` is an active-window slice).
    """
    x = _mix_to_baseband(iq, fs_in, mix_hz, sample_origin)
    cut = _clamp_channel_lpf_hz(channel_lpf_hz, fs_in)
    out_rate = int(out_rate)
    fs_in = int(fs_in)
    if channelizer_name(channelizer) == "polyphase":
        return _channelize_polyphase(x, fs_in, out_rate, cut)
    y = _fir_lfilter_complex(_design_linear_phase_channel_taps(fs_in, cut), x)
    y_out = _resample_poly_cplx(y, fs_in, out_rate)

    # Do not attenuate here: weak Pluto captures are already << 1.0 full-scale.
    # Extra *0.5 pushed many recordings under 1 LSB when written as PCM16.
    return y_out


def channelizer_delay(
    fs_in: int,
    out_rate: int,
    *,
    channel_lpf_hz: float = DEFAULT_CHANNEL_LPF_HZ,
    channelizer: str = DEFAULT_CHANNELIZER,
) -> tuple[float, str]:
    """
    Signal delay (seconds) that :func:`_channelize_and_resample` adds to channel IQ
    relative to its sample timestamps, plus a short chain descriptor.

    Must mirror ``_channelize_and_resample``: the FIR chain delays by exactly half its
    length; ``resample_poly`` and the polyphase chain are centred and add nothing.
    """
    cut = _clamp_channel_lpf_hz(channel_lpf_hz, fs_in)
    out_rate = int(out_rate)
    fs_in = int(fs_in)
    if channelizer_name(channelizer) == "polyphase":
        delay = 0.0
        chain = _polyphase_plan(fs_in, out_rate, float(cut))["chain"]
    else:
        n = len(_design_linear_phase_channel_taps(fs_in, cut))
        delay = (n - 1) / 2.0 / float(fs_in)
        chain = f"fir{n}"
    return float(delay), f"channelizer-v1/{chain}/fs{fs_in}/lpf{cut:.0f}/out{out_rate}"


def write_stereo_iq_wav(
    out_path: str,
    y: np.ndarray,
    sample_rate: int,
    *,
    fmt: str = "WAV",
    subtype: str = "FLOAT",
    peak_ref: float | None = None,
) -> str:
    """
    Write complex IQ as stereo WAV (I=L, Q=R).

    Prefer ``PCM_16`` (peak-normalized to ~0.9 FS) for channel files destined
    for server xcorr — lag is scale-invariant and int16 matches ingest tooling.
    ``FLOAT`` keeps absolute amplitude (useful for debug) but is not required
    for TDOA delay estimation.

    ``peak_ref`` (PCM_16 only): normalize by another file's peak instead of this
    one's, so two files keep their relative amplitude (interferometer RX2 vs RX1).
    If that scale would clip, the file is written as FLOAT with the same scale.
    """
    try:
        import soundfile as sf
    except ImportError as e:
        raise SystemExit("Install soundfile: pip install soundfile") from e

    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    peak = float(max(np.max(np.abs(y.real)), np.max(np.abs(y.imag)), 0.0))
    if peak_ref is not None and subtype.upper() in ("PCM_16", "PCM16") and peak_ref > 0.0:
        scale = 0.9 / float(peak_ref)
        if peak * scale >= 1.0:
            out_stereo = np.column_stack(
                ((y.real * scale).astype(np.float32), (y.imag * scale).astype(np.float32))
            )
            sf.write(out_path, out_stereo, sample_rate, subtype="FLOAT", format=fmt)
            return out_path
        peak = float(peak_ref)
    if subtype.upper() in ("PCM_16", "PCM16"):
        # Map peak to ~0.9 FS so quiet RF still occupies int16 codes.
        scale = (0.9 / peak) if peak > 0.0 else 1.0
        s = 32767.0 * scale
        lr = (y.real * s).clip(-32768, 32767).astype(np.int16)
        li = (y.imag * s).clip(-32768, 32767).astype(np.int16)
        out_stereo = np.column_stack((lr, li))
        sf.write(out_path, out_stereo, sample_rate, subtype="PCM_16", format=fmt)
    else:
        out_stereo = np.column_stack(
            (y.real.astype(np.float32, copy=False), y.imag.astype(np.float32, copy=False))
        )
        sf.write(out_path, out_stereo, sample_rate, subtype="FLOAT", format=fmt)
    return out_path


def run_fast(
    input_filename: str,
    offset_freq_hz: int,
    samp_rate: int,
    output_samp_rate: int,
    *,
    channel_lpf_hz: float | None = None,
    channelizer: str | None = None,
) -> str:
    iq, fs_file = _read_stereo_iq_wav(input_filename)
    if fs_file != samp_rate:
        # Allow caller to pass nominal rate; trust file
        if abs(fs_file - samp_rate) / max(samp_rate, 1) > 0.01:
            print(
                f"Warning: WAV rate {fs_file} != --samp-rate {samp_rate}; using file rate.",
                file=sys.stderr,
            )
        samp_rate = fs_file

    ch = (
        float(channel_lpf_hz)
        if channel_lpf_hz is not None
        else default_channel_lpf_hz()
    )
    ch = _clamp_channel_lpf_hz(ch, samp_rate)
    y = _channelize_and_resample(
        iq,
        samp_rate,
        float(offset_freq_hz),
        output_samp_rate,
        channel_lpf_hz=ch,
        channelizer=channelizer or default_channelizer(),
    )
    out_path = input_filename.replace(".wav", "_channel.wav")
    return write_stereo_iq_wav(out_path, y, output_samp_rate)


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Channel-filter IQ wav, decimate, save complex IQ (stereo I/Q) WAV — fast (SciPy) path by default."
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
            "Hz offset to baseband (legacy name). Default follows tune_offset_hz in config.json "
            "[default: %(default)s]."
        ),
    )
    p.add_argument(
        "--samp-rate", dest="samp_rate", type=int, default=DEFAULT_SAMP_IN
    )
    p.add_argument(
        "--output-samp-rate",
        dest="output_samp_rate",
        type=int,
        default=DEFAULT_OUT_RATE,
    )
    p.add_argument(
        "--gr",
        action="store_true",
        help="Use legacy GNU Radio flowgraph (slow for short files).",
    )
    p.add_argument(
        "--channel-lpf-hz",
        dest="channel_lpf_hz",
        type=float,
        default=None,
        help=(
            "One-sided baseband LPF cutoff (Hz) before decimation. "
            "Default: channel_lpf_hz from config.json next to this script."
        ),
    )
    p.add_argument(
        "--channelizer",
        choices=CHANNELIZERS,
        default=None,
        help="Channel filter chain. Default: channelizer in config.json, else fir.",
    )
    return p


def _run_gnuradio_legacy(options) -> int:
    # Lazy import: only when --gr
    from gnuradio import blocks
    from gnuradio import filter as grfilter
    from gnuradio.filter import firdes
    from gnuradio import gr
    from gnuradio.fft import window
    import signal as sig

    class GetCh(gr.top_block):
        def __init__(self, input_fn, off_hz, fs_in, fs_out, lpf_cut_hz: float):
            gr.top_block.__init__(self, "get_ch_bw", catch_exceptions=True)
            cut = _clamp_channel_lpf_hz(float(lpf_cut_hz), int(fs_in))
            trans = max(400.0, min(4000.0, cut * 0.22 + 200.0))
            taps = firdes.low_pass(
                fs_in / 10000, fs_in, cut, trans, window.WIN_HAMMING, 6.76
            )
            self.f = grfilter.freq_xlating_fir_filter_ccc(1, taps, off_hz, fs_in)
            self.dc = grfilter.dc_blocker_cc(32, True)
            self.src = blocks.wavfile_source(str(input_fn), False)
            F = Fraction(fs_out, fs_in).limit_denominator(100_000)
            self.res = grfilter.rational_resampler_ccc(
                F.numerator, F.denominator, [], 0.4
            )
            self.mul = blocks.multiply_const_cc(0.5)
            self.f2c = blocks.complex_to_float(1)
            out_path = input_fn.replace(".wav", "_channel.wav")
            self.snk = blocks.wavfile_sink(
                out_path, 2, fs_out, blocks.FORMAT_WAV, blocks.FORMAT_PCM_16, False
            )
            self.f2c_in = blocks.float_to_complex(1)
            self.connect((self.src, 0), (self.f2c_in, 0))
            self.connect((self.src, 1), (self.f2c_in, 1))
            self.connect((self.f2c_in, 0), (self.f, 0))
            self.connect((self.f, 0), (self.dc, 0))
            self.connect((self.dc, 0), (self.res, 0))
            self.connect((self.res, 0), (self.mul, 0))
            self.connect((self.mul, 0), (self.f2c, 0))
            self.connect((self.f2c, 0), (self.snk, 0))
            self.connect((self.f2c, 1), (self.snk, 1))

    ch = (
        float(options.channel_lpf_hz)
        if options.channel_lpf_hz is not None
        else default_channel_lpf_hz()
    )
    tb = GetCh(
        options.input_filename,
        options.offset_freq_khz,
        options.samp_rate,
        options.output_samp_rate,
        ch,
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
        return _run_gnuradio_legacy(options)

    try:
        out = run_fast(
            options.input_filename,
            options.offset_freq_khz,
            options.samp_rate,
            options.output_samp_rate,
            channel_lpf_hz=options.channel_lpf_hz,
            channelizer=options.channelizer,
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


# Backwards-compatible class name (import used elsewhere)
class get_ch_bw_from_wav:  # noqa: N801
    """Stub: use run_fast or CLI. GR path only via get_ch_bw_from_wav.py --gr in CLI."""

    pass


if __name__ == "__main__":
    raise SystemExit(main())
