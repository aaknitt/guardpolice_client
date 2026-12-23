#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Dual-channel (interferometer) client path: RX1-only behaviour must stay unchanged."""

from __future__ import annotations

import json
import os
import sys
import types

import numpy as np
import soundfile as sf

import pytest

import guardpolice_upload as gu
import process_recording as pr
from get_ch_bw_from_wav import _channelize_and_resample, _mix_to_baseband, channelizer_delay
from gp_config import interferometer_section, pluto_rx_channels, pluto_rx_port, rx_delay_section
from iqwire import IqwBlock, keep_rx2_only, split_rx2
from receivers.pluto import (
    StreamTrap,
    _snapshot_active_capture,
    _stream_start_rejects_rx2,
    _trim_stream_hang_tail,
    resolve_max_record_s,
)


def _block(iq: bytes, channels: int) -> IqwBlock:
    return IqwBlock(
        seq=1,
        flags=0,
        epoch=1,
        channels=channels,
        sample0=0,
        nsamples=len(iq) // (4 * channels),
        ticks_per_sample=1,
        sample_rate_hz=1000,
        center_freq_hz=0,
        epoch_t0_ns=0,
        markers=[],
        iq=iq,
    )


def test_split_rx2_deinterleaves_per_sample():
    # ch0 I, ch0 Q, ch1 I, ch1 Q per sample
    raw = np.array([1, 2, 10, 20, 3, 4, 30, 40], dtype="<i2").tobytes()
    b = split_rx2(_block(raw, 2))
    assert np.frombuffer(b.iq, "<i2").tolist() == [1, 2, 3, 4]
    assert np.frombuffer(b.iq_rx2, "<i2").tolist() == [10, 20, 30, 40]
    assert len(b.iq) // 4 == 2


def test_split_rx2_noop_for_single_channel():
    raw = np.arange(8, dtype="<i2").tobytes()
    b = split_rx2(_block(raw, 1))
    assert b.iq == raw
    assert b.iq_rx2 is None


def test_keep_rx2_only_makes_a_single_channel_rx2_block():
    raw = np.array([1, 2, 10, 20, 3, 4, 30, 40], dtype="<i2").tobytes()
    b = keep_rx2_only(_block(raw, 2))
    assert np.frombuffer(b.iq, "<i2").tolist() == [10, 20, 30, 40]
    assert b.iq_rx2 is None
    assert b.channels == 1
    with pytest.raises(ValueError):
        keep_rx2_only(_block(np.arange(8, dtype="<i2").tobytes(), 1))


def test_stream_start_sends_rx_port_only_for_rx2():
    sent: list[dict] = []

    class FakeSock:
        def send_json(self, obj):
            sent.append(obj)

        def recv_json(self):
            return {"ok": True}

    from receivers import pluto as pss

    orig = pss.ctl_json

    def fake_ctl_json(sock, obj):
        sent.append(obj)
        return {"ok": True}

    pss.ctl_json = fake_ctl_json
    try:
        pss.stream_start(
            FakeSock(),
            connect="tcp://127.0.0.1:5563",
            freq_hz=100_000_000,
            sample_rate_hz=3_000_000,
            gain_db=50,
            block_ms=100,
            blocks=8,
            channels=1,
            rx_port=2,
        )
        pss.stream_start(
            FakeSock(),
            connect="tcp://127.0.0.1:5563",
            freq_hz=100_000_000,
            sample_rate_hz=3_000_000,
            gain_db=50,
            block_ms=100,
            blocks=8,
        )
    finally:
        pss.ctl_json = orig
    assert sent[0]["channels"] == 1
    assert sent[0]["rx_port"] == 2
    assert "rx_port" not in sent[1]


def test_rx_port_config():
    assert pluto_rx_port({}) == 1
    assert pluto_rx_port({"rx_port": 2}) == 2
    assert pluto_rx_port({"rx_port": "2"}) == 2
    for bad in (0, 3, "rx2", None, True):
        with pytest.raises(ValueError):
            pluto_rx_port({"rx_port": bad})


def test_config_helpers():
    assert pluto_rx_channels({}) == 1
    assert pluto_rx_channels({"rx_channels": 2}) == 2
    assert pluto_rx_channels({"rx_channels": "bogus"}) == 1
    assert pluto_rx_channels({"rx_channels": 4}) == 1
    assert interferometer_section({}) is None
    assert interferometer_section({"interferometer": {"spacing_m": 0}}) is None
    blk = interferometer_section(
        {"interferometer": {"spacing_m": "0.9", "baseline_azimuth_deg": 450}}
    )
    assert blk == {"spacing_m": 0.9, "baseline_azimuth_deg": 90.0, "baseline_tilt_deg": 0.0}


def test_resolve_max_record_s():
    assert resolve_max_record_s(None, {}) == 20.0
    assert resolve_max_record_s(None, {"max_record_s": 12}) == 12.0
    assert resolve_max_record_s(8.0, {"max_record_s": 12}) == 8.0
    assert resolve_max_record_s(None, {"max_record_s": 60}) == 30.0
    assert resolve_max_record_s(90.0, {}) == 30.0
    assert resolve_max_record_s(None, {"max_record_s": "x"}) == 20.0
    assert resolve_max_record_s(None, {"max_record_s": 0}) == 20.0


def test_stream_start_rx2_rejection_detection():
    assert _stream_start_rejects_rx2("channels=2 needs the 2R2T mode")
    assert not _stream_start_rejects_rx2("PPS not locked")


def test_trim_and_snapshot_keep_rx2_aligned():
    st = StreamTrap(preroll=None)
    st.active_iq = bytearray(4 * 1000)
    st.active_iq_rx2 = bytearray(b"\x01" * (4 * 1000))
    st.cold_iq_s = 0.2
    trimmed = _trim_stream_hang_tail(st, 1000, enabled=True, max_trim_s=0.35)
    assert trimmed > 0
    assert len(st.active_iq_rx2) == len(st.active_iq)
    snap = _snapshot_active_capture(st, sample_rate=1000, hang_s=1.0, trimmed_s=trimmed)
    assert snap is not None and snap.iq_rx2 is not None
    assert len(snap.iq_rx2) == len(snap.iq)


def test_snapshot_single_channel_has_no_rx2():
    st = StreamTrap(preroll=None)
    st.active_iq = bytearray(4 * 100)
    snap = _snapshot_active_capture(st, sample_rate=1000, hang_s=1.0, trimmed_s=0.0)
    assert snap is not None and snap.iq_rx2 is None


def test_snapshot_drops_misaligned_rx2():
    st = StreamTrap(preroll=None)
    st.active_iq = bytearray(4 * 100)
    st.active_iq_rx2 = bytearray(4 * 50)
    snap = _snapshot_active_capture(st, sample_rate=1000, hang_s=1.0, trimmed_s=0.0)
    assert snap is not None and snap.iq_rx2 is None


def _part_names(body: bytes) -> list[str]:
    names = []
    for chunk in body.split(b'Content-Disposition: form-data; name="')[1:]:
        names.append(chunk.split(b'"', 1)[0].decode())
    return names


def test_multipart_legacy_and_rx2(tmp_path):
    iq = tmp_path / "a_channel.wav"
    mp3 = tmp_path / "a.mp3"
    rx2 = tmp_path / "a_channel_rx2.wav"
    for p in (iq, mp3, rx2):
        p.write_bytes(b"x")
    body, _ = gu._build_multipart({"k": 1}, str(iq), str(mp3))
    assert _part_names(body) == ["metadata", "iq", "audio"]
    body2, _ = gu._build_multipart({"k": 1}, str(iq), str(mp3), str(rx2))
    assert _part_names(body2) == ["metadata", "iq", "audio", "iq_rx2"]


def _fake_post_env(monkeypatch, tmp_path):
    sent: dict = {}

    class _Resp:
        status_code = 200
        text = ""
        reason = "OK"

    def _post(url, files, headers, timeout):
        sent["names"] = [n for n, _ in files]
        sent["metadata"] = json.loads(files[0][1][1])
        return _Resp()

    monkeypatch.setitem(sys.modules, "requests", types.SimpleNamespace(post=_post))
    monkeypatch.setattr(gu.shutil, "which", lambda _n: "/usr/bin/ffmpeg")
    monkeypatch.setattr(gu, "_wav_to_mp3_ffmpeg", lambda src, dst: open(dst, "wb").close())
    iq = tmp_path / "s_channel.wav"
    audio = tmp_path / "s_audio.wav"
    rx2 = tmp_path / "s_channel_rx2.wav"
    for p in (iq, audio, rx2):
        p.write_bytes(b"x")
    cfg = {"upload": {"enabled": True, "base_url": "http://example.invalid"}}
    return sent, cfg, str(iq), str(audio), str(rx2)


def _post(cfg, iq, audio, **kw):
    gu.post_capture(
        cfg=cfg,
        channel_iq_wav=iq,
        demod_audio_wav=audio,
        iq_start_unix=1_700_000_000.0,
        center_freq_hz=126_875_000,
        lat=43.0,
        lon=-88.0,
        alt_m=250.0,
        **kw,
    )


def test_post_capture_legacy_metadata_unchanged(monkeypatch, tmp_path):
    sent, cfg, iq, audio, rx2 = _fake_post_env(monkeypatch, tmp_path)
    _post(cfg, iq, audio)
    assert sent["names"] == ["metadata", "iq", "audio"]
    assert "capture_format_version" not in sent["metadata"]
    assert "interferometer" not in sent["metadata"]["nodes"][0]
    # rx2 without a calibrated interferometer: no direction, and rx2 stays local by default
    _post(cfg, iq, audio, channel_iq_rx2_wav=rx2)
    assert sent["names"] == ["metadata", "iq", "audio"]
    assert "direction" not in sent["metadata"]


def _measured_delay_s(fs_in: int, out_rate: int, predicted_s: float, **kw) -> float:
    """
    Delay of the real channelizer from the cross-spectrum phase slope, referenced to a pure
    integer-sample shift of about the same size (cancels the method's own resampling bias).
    """
    from scipy import signal

    rng = np.random.default_rng(5)
    n = fs_in // 2
    x = rng.standard_normal(n) + 1j * rng.standard_normal(n)
    sos = signal.butter(8, 4000, fs=fs_in, output="sos")
    x = (signal.sosfiltfilt(sos, x.real) + 1j * signal.sosfiltfilt(sos, x.imag)).astype(np.complex64)
    ref = signal.resample_poly(x, out_rate, fs_in)

    def slope_delay(y: np.ndarray) -> float:
        m = min(len(y), len(ref))
        a, b = ref[2000 : m - 2000], y[2000 : m - 2000]
        spec = np.fft.fft(b) * np.conj(np.fft.fft(a))
        f = np.fft.fftfreq(len(a), 1.0 / out_rate)
        band = (np.abs(f) > 200) & (np.abs(f) < 3000)
        order = np.argsort(f[band])
        ph = np.unwrap(np.angle(spec[band][order]))
        return float(-np.polyfit(f[band][order], ph, 1)[0] / (2 * np.pi))

    k = int(round(predicted_s * fs_in))
    shifted = signal.resample_poly(np.concatenate([np.zeros(k, np.complex64), x[: n - k]]), out_rate, fs_in)
    y = _channelize_and_resample(x, fs_in, 0.0, out_rate, channel_lpf_hz=10000, **kw)
    return slope_delay(y) - slope_delay(shifted) + k / float(fs_in)


@pytest.mark.parametrize(
    "fs_in,kw,tol_us",
    [
        (3_072_000, {"channelizer": "fir"}, 0.05),
        (2_048_000, {"channelizer": "fir"}, 0.05),
        (3_072_000, {"channelizer": "polyphase"}, 0.05),
        (3_000_000, {"channelizer": "polyphase"}, 0.05),
        (2_048_000, {"channelizer": "polyphase"}, 0.05),
    ],
)
def test_channelizer_delay_matches_measured(fs_in, kw, tol_us):
    predicted, chain = channelizer_delay(fs_in, 100_000, channel_lpf_hz=10000, **kw)
    measured = _measured_delay_s(fs_in, 100_000, predicted, **kw)
    assert abs(predicted - measured) * 1e6 < tol_us, (chain, predicted, measured)
    assert chain.startswith("channelizer-v1/")


def test_mixer_phase_stays_exact_late_in_a_long_capture():
    fs, mix, origin = 3_000_000, 400_000.0, 45_000_000
    n = np.arange(200_000)
    tone = np.exp(2j * np.pi * mix * (origin + n) / fs).astype(np.complex64)
    y = _mix_to_baseband(tone, fs, mix, origin)
    assert float(np.max(np.abs(np.angle(y)))) < np.radians(0.01)


@pytest.mark.parametrize("fs_in", [3_072_000, 3_000_000])
def test_polyphase_matches_fir_path_minus_its_delay(fs_in):
    predicted, _ = channelizer_delay(fs_in, 100_000, channel_lpf_hz=10000, channelizer="fir")
    assert channelizer_delay(fs_in, 100_000, channel_lpf_hz=10000, channelizer="polyphase")[0] == 0.0
    n = np.arange(fs_in // 4)
    for f_hz in (0.0, 3000.0, 8000.0):
        x = np.exp(2j * np.pi * f_hz * n / fs_in).astype(np.complex64)
        y0 = _channelize_and_resample(x, fs_in, 0.0, 100_000, channel_lpf_hz=10000, channelizer="fir")
        y1 = _channelize_and_resample(x, fs_in, 0.0, 100_000, channel_lpf_hz=10000, channelizer="polyphase")
        k = slice(5000, -5000)
        assert len(y0) == len(y1)
        ratio = np.mean(y0[k] * np.conj(y1[k])) * np.exp(2j * np.pi * f_hz * predicted)
        assert abs(abs(ratio) - 1.0) < 0.012 and abs(np.angle(ratio)) < np.radians(0.05)
    x = np.exp(2j * np.pi * 505_000.0 * n / fs_in).astype(np.complex64)  # folds onto 5 kHz at stage 1
    y1 = _channelize_and_resample(x, fs_in, 0.0, 100_000, channel_lpf_hz=10000, channelizer="polyphase")
    assert 20 * np.log10(np.mean(np.abs(y1[5000:-5000]))) < -85


def test_rx_delay_section():
    assert rx_delay_section({}) == {"installation_delay_s": 0.0, "hardware_delay_s": 0.0}
    out = rx_delay_section(
        {
            "rx_delay": {
                "feedline_length_m": 15,
                "feedline_velocity_factor": 0.85,
                "extra_installation_delay_s": 120e-9,
                "hardware_delay_s": -2e-7,
                "hardware_profile": "libresdr-tezuka",
                "other_delays_s": {"pps_cable": 3e-8},
            }
        }
    )
    assert out["installation_delay_s"] == pytest.approx(15 / (0.85 * 299_792_458.0) + 120e-9)
    assert out["hardware_delay_s"] == -2e-7
    assert out["hardware_profile"] == "libresdr-tezuka"
    assert out["other_delays_s"] == {"pps_cable": 3e-8}
    with pytest.raises(ValueError):
        rx_delay_section({"rx_delay": {"hardware_delay_s": 5.0}})
    with pytest.raises(ValueError):
        rx_delay_section({"rx_delay": {"feedline_length_m": 10, "feedline_velocity_factor": 2}})


def test_post_capture_reports_rx_delay(monkeypatch, tmp_path):
    sent, cfg, iq, audio, _rx2 = _fake_post_env(monkeypatch, tmp_path)
    cfg["rx_delay"] = {"feedline_length_m": 10}
    _post(cfg, iq, audio, software_delay_s=432e-6, software_chain="channelizer-v1/fir2655")
    rd = sent["metadata"]["nodes"][0]["rx_delay"]
    assert rd["software_delay_s"] == 432e-6
    assert rd["software_chain"] == "channelizer-v1/fir2655"
    assert rd["installation_delay_s"] == pytest.approx(10 / (0.66 * 299_792_458.0))
    assert rd["hardware_delay_s"] == 0.0


def test_post_capture_with_rx2(monkeypatch, tmp_path):
    sent, cfg, iq, audio, rx2 = _fake_post_env(monkeypatch, tmp_path)
    ifm = {"spacing_m": 0.9, "baseline_azimuth_deg": 90.0, "baseline_tilt_deg": 0.0, "phase_offset_rad": 0.0}
    fake = {"version": 1, "hypotheses": [{"type": "cone"}]}
    monkeypatch.setattr(gu, "_direction_report", lambda *a: fake)
    _post(cfg, iq, audio, channel_iq_rx2_wav=rx2, interferometer=ifm)
    assert sent["names"] == ["metadata", "iq", "audio"]
    assert sent["metadata"]["direction"] == fake
    assert "interferometer" not in sent["metadata"]["nodes"][0]
    assert "capture_format_version" not in sent["metadata"]
    cfg["upload"]["send_rx2"] = True
    _post(cfg, iq, audio, channel_iq_rx2_wav=rx2, interferometer=ifm)
    assert sent["names"] == ["metadata", "iq", "audio", "iq_rx2"]
    assert sent["metadata"]["capture_format_version"] == 2


def test_post_capture_direction_failure_does_not_block_upload(monkeypatch, tmp_path):
    sent, cfg, iq, audio, rx2 = _fake_post_env(monkeypatch, tmp_path)  # rx2 is not a WAV
    ifm = {"spacing_m": 0.9, "baseline_azimuth_deg": 90.0, "phase_offset_rad": 0.0}
    _post(cfg, iq, audio, channel_iq_rx2_wav=rx2, interferometer=ifm)
    assert sent["names"] == ["metadata", "iq", "audio"]
    assert "direction" not in sent["metadata"]


def test_interferometer_from_rx_sidecar(tmp_path):
    wav = tmp_path / "1_2.wav"
    side = tmp_path / "1_2_rx.json"
    side.write_text(json.dumps({"iq_channels": 1, "interferometer": {"spacing_m": 1}}))
    assert gu._interferometer_from_rx_sidecar(str(wav)) is None
    side.write_text(json.dumps({"iq_channels": 2, "interferometer": {"spacing_m": 1}}))
    assert gu._interferometer_from_rx_sidecar(str(wav)) == {"spacing_m": 1}


def test_load_rx2_window(tmp_path):
    fs = 48000
    rx1 = tmp_path / "1_2.wav"
    rx2 = tmp_path / "1_2_rx2.wav"
    data = (np.random.default_rng(0).standard_normal((1000, 2)) * 0.1).astype("float32")
    sf.write(str(rx1), data, fs, subtype="PCM_16")
    sf.write(str(rx2), data, fs, subtype="PCM_16")
    side = {"iq_channels": 2, "iq_rx2_wav": os.path.basename(rx2)}
    assert pr._load_rx2_window(str(rx1), {}, 0, 1000, fs, 1000) is None
    got = pr._load_rx2_window(str(rx1), side, 100, 600, fs, 500)
    assert got is not None and got.size == 500 and got.dtype == np.complex64
    assert pr._load_rx2_window(str(rx1), side, 100, 600, fs + 1, 500) is None
    assert pr._load_rx2_window(str(rx1), side, 100, 600, fs, 499) is None
