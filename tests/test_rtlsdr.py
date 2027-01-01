#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""RTL-SDR receiver: a made-up dongle stream with GPS clicks and a call in it, whose timing is known."""

from __future__ import annotations

import argparse
import collections
import functools
import glob
import json
import os
import subprocess
import sys
import types

import numpy as np
import pytest
import soundfile as sf
from scipy import signal

import compare_receivers
import gp_config
import rtlsdr_check
from receivers import rtlsdr

FS = 2_400_000
LO_HZ, CHANNEL_HZ = 121.8e6, 121.5e6
MIX_HZ = CHANNEL_HZ - LO_HZ
PPM = 0.6  # the made-up dongle runs this much fast
START_UNIX = 1_700_000_000.63  # so the first click, at 0.37 s, is on a whole second
CALL = (9.5, 12.0)  # when the call is on the air, in seconds from the first sample


def voice(t: np.ndarray) -> np.ndarray:
    """Something like speech, at any time in seconds."""
    rng = np.random.default_rng(5)
    f, phase = rng.uniform(300, 3000, 40), rng.uniform(0, 2 * np.pi, 40)
    return sum(np.sin(2 * np.pi * a * t + b) for a, b in zip(f, phase)) / 40


def click(x: np.ndarray, pos: float, size: complex) -> None:
    """Add one band-limited click to ``x`` at a fractional position."""
    i = int(round(pos))
    if 64 < i < len(x) - 64:
        n = np.arange(i - 32, i + 33)
        x[n] += size * np.sinc(0.8 * (n - pos)) * np.hanning(65)


@functools.lru_cache(maxsize=4)
def stream(
    seconds: int = 17,
    pulse_s: float = 0.1,
    pulses: bool = True,
    call: bool = True,
    other_hz: int = 0,
    silent: tuple[int, ...] = (),
) -> bytes:
    """Raw 8-bit samples, as ``rtl_sdr`` would write them."""
    rng = np.random.default_rng(1)
    rate = FS * (1 + PPM * 1e-6)
    x = rng.normal(0, 3, 2 * seconds * FS).astype(np.float32).view(np.complex64)
    if call:
        a, b = (int(t * rate) for t in CALL)
        t = np.arange(a, b) / rate
        slow = np.arange(CALL[0] - 0.01, CALL[1] + 0.01, 1e-5)
        am = 1 + 1.5 * np.interp(t, slow, voice(slow))
        x[a:b] += (15 * am * np.exp(2j * np.pi * MIX_HZ * t)).astype(np.complex64)
    if pulses:
        for k in set(range(seconds)) - set(silent):
            click(x, (0.37 + k) * rate, 90)
            click(x, (0.37 + k + pulse_s) * rate, -90)
    for k in range(seconds * other_hz):
        click(x, (0.021 + k / other_hz) * rate, 60)
    pairs = x.view(np.float32)
    return np.clip(np.round(pairs + rtlsdr.ZERO_LEVEL), 0, 255).astype(np.uint8).tobytes()


def play(tmp_path, raw: bytes, start: float | None = START_UNIX, **opts) -> tuple[dict, str]:
    """Run the receiver on a recording. Returns the sidecar and the WAV path of its only capture."""
    path = tmp_path / "raw.bin"
    path.write_bytes(raw)
    cfg = {"receiver": "rtlsdr", "freqs_mhz": [CHANNEL_HZ / 1e6], "rx_lo_mhz": LO_HZ / 1e6, "rtlsdr": opts,
           "recordings_dir": str(tmp_path / "rec"), "snr_threshold_db": 15, "upload": {"enabled": False}}  # fmt: skip
    p = argparse.ArgumentParser()
    rtlsdr.add_arguments(p)
    args = ["--no-process", "--monitor-port", "0", "--replay-file", str(path)]
    args += ["--replay-start", str(start)] if start else []
    assert rtlsdr.run(p.parse_args(args), {"cfg": cfg, "config_path": str(tmp_path / "config.json")}) == 0
    side = glob.glob(str(tmp_path / "rec" / "captures" / "*_rx.json"))
    assert len(side) == 1
    with open(side[0], encoding="utf-8") as f:
        return json.load(f), side[0].replace("_rx.json", ".wav")


@pytest.mark.parametrize(
    "opts, shift",
    [
        ({"pps_edge": "leading", "reference_offset_s": 0.0}, 0.0),
        ({"pps_edge": "trailing", "reference_offset_s": 6.8e-6}, 6.8e-6 - 0.1),
    ],
)
def test_a_call_lands_on_gps_time(tmp_path, opts, shift):
    side, wav = play(tmp_path, stream(), **opts)
    assert side["mlat_timing_ok"] is True
    start_s = (
        int(side["pluto"]["gpsanchor:gps_ns0"]) - 1_700_000_000 * 10**9
    ) / 1e9 - 0.63  # into the stream
    pcm, fs = sf.read(wav)
    assert fs == FS
    assert abs(pcm).max() < 70 * rtlsdr.INT16_SCALE * 0.5 / 32768  # the clicks, 90 tall, are gone
    t = np.arange(len(pcm)) / fs
    heard = signal.decimate((pcm[:, 0] + 1j * pcm[:, 1]) * np.exp(-2j * np.pi * MIX_HZ * t), 24, ftype="fir")
    t = start_s - shift + np.arange(len(heard)) * 24 / fs
    on = (t > CALL[0] + 0.05) & (t < CALL[1] - 0.05)
    sent = (1 + 1.5 * voice(t)).astype(complex)
    late, match = compare_receivers.audio_delay(sent[on], heard[on], FS // 24)
    assert match > 0.95
    assert abs(late) < 50e-9


def test_lost_samples_are_not_trusted(tmp_path):
    raw = stream()
    cut = 2 * int(10.9 * FS)
    side, _ = play(tmp_path, raw[:cut] + raw[cut + 2 * 40 :])
    assert side["mlat_timing_ok"] is False
    assert side["pluto"]["gpsanchor:gps_ns0"] is None


def test_an_untimed_call_is_filed_under_its_start(tmp_path):
    side, wav = play(tmp_path, stream(pulses=False))
    assert side["mlat_timing_ok"] is False
    opened = int(os.path.basename(wav).split("_")[0])
    assert abs(opened - (START_UNIX + CALL[0])) < 1.2


def test_clock_finds_the_clicks():
    ring = rtlsdr.Ring(FS, 20)
    clock = rtlsdr.ClickClock(ring, FS, (MIX_HZ,), 12)
    raw = stream()
    for i in range(0, len(raw), FS // 5):
        ring.write(raw[i : i + FS // 5])
        clock.update()
    assert clock.locked
    assert clock.ppm == pytest.approx(PPM, abs=0.05)
    rate = FS * (1 + PPM * 1e-6)
    for edge, first in (("rise", 0.37), ("fall", 0.47)):
        late = [t - (round(t / rate - first) + first) * rate for _, t, ok in clock.clicks[edge] if ok]
        assert len(late) >= 15
        assert np.abs(late).max() < 0.15  # samples; one is 417 ns


@pytest.mark.parametrize("pulses", [True, False])
def test_another_steady_pulse_is_not_taken_for_the_gps(pulses):
    """Clicks 10 times a second also have a partner 0.1 s later."""
    clock, locked_at = rtlsdr_check.run_clock(
        np.frombuffer(stream(14, pulses=pulses, call=False, other_hz=10), np.uint8), FS, (MIX_HZ,), 12
    )
    assert locked_at is None
    assert "more than one steady pulse" in clock.why


@pytest.mark.parametrize(
    "synced, wrong_s, trusted",
    [(True, 0.2, True), (True, -0.2, True), (True, 1.0, False), (True, -2.0, False), (False, 9e6, True)],
)
@pytest.mark.parametrize("edge", ["leading", "trailing"])
def test_only_a_synced_computer_clock_can_veto_the_gps(monkeypatch, edge, synced, wrong_s, trusted):
    monkeypatch.setattr(rtlsdr, "computer_clock_synced", lambda: synced)
    clock = _clock_with(range(20))
    clock.clicks["rise"] = clock.clicks["fall"]
    clock.period = float(FS)
    clock.ring.end = 20 * FS
    clock.ring.raw = lambda a, b: np.zeros(2, np.uint8)
    seconds = rtlsdr.Seconds()
    seconds.set(clock, 5000)
    gps = types.SimpleNamespace(fix_ok=lambda: True, fix={"status": "A"}, position=lambda: (1, 2, 3))
    opts = {**rtlsdr.DEFAULTS, "pps_edge": edge}
    writer = rtlsdr.CallWriter(opts, None, {"cfg": {}, "config_path": ""}, None, FS)
    jobs = []
    writer._run = jobs.append
    opened = 5009 + (0.1 if edge == "trailing" else 0) + wrong_s
    call = rtlsdr.Call(start=9 * FS, end=11 * FS, opened_unix=opened, first_hot=[], last_hot=[])
    writer.write(call, clock.ring, clock, seconds, gps, 15.0)
    writer.finish()
    assert jobs[0].timeline.ok is trusted


def _clock_with(good: list[int], seconds: int = 20) -> rtlsdr.ClickClock:
    clock = rtlsdr.ClickClock(rtlsdr.Ring(FS, 1), FS, (MIX_HZ,), 12)
    clock.locked = True
    for k in range(seconds):
        clock.clicks["fall"].append((k, 1000.0 + k * FS, k in good))
    return clock


def test_timeline_bridges_a_few_missing_clicks():
    """With clicks 1, 2, 3 and 5 gone there are only three within 6 s of the first."""
    clock = _clock_with([0, 4, 6, *range(7, 20)])
    tl = clock.timeline("fall", 9 * FS, 11 * FS)
    assert tl.ok
    assert np.allclose(tl.sample, 1000 + tl.count * FS, atol=1e-3)


@pytest.mark.parametrize(
    "good, why",
    [(range(0, 20, 2), "usable"), ([*range(8), *range(13, 20)], "gap"), (range(9), "usable"), ([], "usable")],
)
def test_timeline_refuses_patchy_clicks(good, why):
    tl = _clock_with(list(good)).timeline("fall", 9 * FS, 11 * FS)
    assert not tl.ok
    assert why in tl.why


def test_timeline_refuses_a_small_jump():
    """Two samples lost is too little to lose the clicks, but it is 800 ns."""
    clock = _clock_with(range(20))
    clock.clicks["fall"] = collections.deque((k, t - 2 * (k >= 10), ok) for k, t, ok in clock.clicks["fall"])
    tl = clock.timeline("fall", 9 * FS, 11 * FS)
    assert not tl.ok
    assert "jumped 2.0 samples" in tl.why


def test_erase_clicks_leaves_the_carrier():
    n = np.arange(4000)
    clean = 20 * np.exp(2j * np.pi * MIX_HZ / FS * n + 1j)
    x = clean.copy()
    click(x, 2000.3, 90)
    before = abs(x - clean).max()
    rtlsdr.erase_clicks(x, [2000.3, 3999.0], (MIX_HZ,), FS)
    assert before > 80
    assert abs(x - clean)[1994:2011].max() < 0.1


def test_read_at_resamples_between_samples():
    n = np.arange(20_000)
    f = 0.11
    x = np.exp(2j * np.pi * f * n).astype(np.complex64)
    y = rtlsdr.read_at(x, 5000.25, 1 + 2e-6, 8000)
    want = np.exp(2j * np.pi * f * (5000.25 + np.arange(8000) * (1 + 2e-6)))
    assert abs(y - want).max() < 5e-3


def test_ring_wraps_and_knows_what_it_holds():
    ring = rtlsdr.Ring(10, 1)
    data = np.arange(50, dtype=np.uint8)
    for i in range(0, 50, 10):
        ring.write(data[i : i + 10].tobytes())
    assert ring.end == 25
    assert ring.raw(17, 23).tolist() == data[34:46].tolist()
    with pytest.raises(IndexError):
        ring.raw(14, 16)


def test_seconds_come_from_rmc_and_need_three_votes():
    clock = types.SimpleNamespace(locked=True, lock_id=1, count=100, expected={"rise": 0.0}, period=float(FS))
    s = rtlsdr.Seconds()
    for i, rmc in enumerate((1000, 1001, 1002)):
        assert s.get(clock) is None
        s.note(clock, rmc, (i + 0.4) * FS)  # the sentence arrives 0.4 s into its second
    assert s.get(clock) == 900
    s.note(clock, 1002, 5 * FS)  # the same sentence again changes nothing
    assert s.get(clock) == 900
    clock.lock_id = 2  # a new lock has to be named again
    assert s.get(clock) is None


class FakeGps:
    """A GPS that sends an RMC 0.3 s into every second of a fake clock."""

    def __init__(self, monkeypatch):
        import gps_nmea

        self.now = 1000.0
        self.opens = self.closes = 0
        self.present = True
        self.status = "A"
        monkeypatch.setattr(rtlsdr.time, "monotonic", lambda: self.now)
        monkeypatch.setattr(gps_nmea, "open_gps_serial", self.open)
        monkeypatch.setattr(gps_nmea, "peek_gnrmc_fix", self.fix)
        monkeypatch.setattr(gps_nmea, "nmea_stats", lambda _s: types.SimpleNamespace(rmc_mono=self.heard()))

    def open(self, _port, timeout):
        if not self.present:
            raise OSError("no such device")
        self.opens += 1
        self.opened = self.now
        self.flushed = False
        return self

    def close(self):
        self.closes += 1

    def reset_input_buffer(self):
        self.flushed = True

    def heard(self):
        last = np.floor(self.now - 0.3) + 0.3
        return last if last > self.opened else None

    def fix(self, _ser):
        assert self.flushed  # what came in before the port was open may be seconds old
        at = self.heard()
        return {} if at is None else {"status": self.status, "unix_s": int(at) + 5000, "alt_m": 200.0}


def _gps(monkeypatch):
    fake = FakeGps(monkeypatch)
    clock = types.SimpleNamespace(
        locked=True, lock_id=1, count=0, expected={"rise": 0.0}, period=float(FS), fs=FS
    )
    ring = types.SimpleNamespace(end=0)
    seconds = rtlsdr.Seconds()
    gps = rtlsdr.GpsPort("/dev/gps", clock, seconds, ring)
    gps.lag.append(1000.0)

    def run(length, busy=False, confirm=None):
        open_s = 0.0
        for _ in range(int(length * 10)):
            fake.now += 0.1
            ring.end += FS // 10
            gps.poll(busy, confirm)
            open_s += 0.1 * (fake.opens > fake.closes)
        return open_s

    return fake, gps, run


def test_gps_port_names_the_second_then_stays_closed(monkeypatch):
    fake, gps, run = _gps(monkeypatch)
    run(15)
    assert gps.seconds.get(gps.clock) == 6000
    assert gps.fix_ok()
    assert run(300) < 20  # a short look about once a minute


def test_gps_port_confirms_the_fix_after_a_call(monkeypatch):
    fake, gps, run = _gps(monkeypatch)
    run(20)
    opens, end = fake.opens, gps.ring.end
    run(3, confirm=end)
    assert fake.opens == opens + 1
    assert gps.seen_end >= end
    fake.now += rtlsdr.GPS_STALE_S + 5  # nobody looked for a while
    assert not gps.fix_ok()
    run(3)
    assert gps.fix_ok()
    fake.status = "V"
    run(3, confirm=gps.ring.end)
    assert not gps.fix_ok()


def test_a_missing_gps_is_not_trusted(monkeypatch):
    fake, gps, run = _gps(monkeypatch)
    run(20)
    fake.present = False
    run(110)
    assert not gps.fix_ok()
    fake.present = True
    run(20)
    assert gps.fix_ok()


@pytest.mark.parametrize("receiver, gain", [("rtlsdr", None), ("pluto", 40), (None, 40)])
def test_a_dongle_call_is_not_given_the_pluto_gain(tmp_path, receiver, gain):
    fs = 1_536_000
    iq = 0.02 * np.exp(2j * np.pi * 300e3 * np.arange(fs // 2) / fs)
    wav = tmp_path / "1700000000_1700000000.wav"
    sf.write(wav, np.column_stack((iq.real, iq.imag)), fs, subtype="PCM_16")
    side = {"rx_lo_hz": 121.2e6, "channel_freq_hz": 121.5e6, "pps_pulse_present": False,
            "trim_trailing_pps_second": False, "iq_start_unix_exact": 1700000000.25}  # fmt: skip
    (tmp_path / "1700000000_1700000000_rx.json").write_text(json.dumps(side))
    cfg = {"receiver": receiver, "freqs_mhz": [121.5], "recordings_dir": str(tmp_path / "rec"),
           "channelizer": "polyphase", "pluto": {"gain_db": 40}, "upload": {"enabled": False}}  # fmt: skip
    path = tmp_path / "config.json"
    path.write_text(json.dumps(cfg))
    cmd = [sys.executable, os.path.join(gp_config.CLIENT_DIR, "lib", "process_recording.py")]
    env = {**os.environ, "GUARDPOLICE_LOG_REL_DIR": str(tmp_path / "log")}
    r = subprocess.run([*cmd, "-f", str(wav), "--config", str(path)], env=env, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    meta = json.loads((tmp_path / "rec" / "121500000" / "1700000000.json").read_text())
    assert meta.get("rx_gain_db") == gain


@pytest.mark.parametrize("lost_s", [0.5, 0.8, 1.5])
def test_the_second_is_right_after_lost_samples(monkeypatch, lost_s):
    fake, gps, _ = _gps(monkeypatch)
    gps.lag.clear()
    missing = 0.0

    def run(length):
        for _ in range(int(length * 10)):
            fake.now += 0.1
            gps.ring.end += FS // 10
            gps.lag.append(fake.now - gps.ring.end / FS)
            gps.poll(False, None)

    def lock(lock_id):
        """A click at the latest whole second of the GPS, which is at 1000 s plus what was lost."""
        edge = np.floor(fake.now)
        gps.clock.locked, gps.clock.lock_id, gps.clock.count = True, lock_id, 0
        gps.clock.expected = {"rise": (edge - 1000 - missing) * FS}
        return 5000 + int(edge)

    first = lock(1)
    run(15)
    assert gps.seconds.get(gps.clock) == first
    fake.now += lost_s
    missing = lost_s
    gps.clock.locked = False
    run(8)
    again = lock(2)
    run(10)
    assert gps.seconds.get(gps.clock) == again


# --- the check and compare tools


def _check(raw: bytes) -> rtlsdr_check.Report:
    return rtlsdr_check.check(np.frombuffer(raw, np.uint8), FS, LO_HZ, (CHANNEL_HZ,), 10_000)


def test_check_passes_a_good_receiver():
    r = _check(stream())
    assert r.problems == []
    assert "Nothing looks wrong" in r.text()
    assert any(what == "Pulse length" and value.startswith("100.00") for what, value, _ in r.lines)


def test_check_finds_a_pulse_of_the_wrong_length():
    r = _check(stream(14, pulse_s=0.05, call=False))
    repeats = [value for what, value, _ in r.lines if what == "Repeats"]
    assert repeats and ("50.00 ms" in repeats[0] or "950.00 ms" in repeats[0])


def test_check_finds_a_dropout():
    r = _check(stream(28, call=False, silent=tuple(range(10, 16))))
    assert any("drops out" in p for p in r.problems)


def test_check_finds_usb_noise_and_overload():
    x = np.frombuffer(stream(14, pulses=False, call=False), np.uint8).astype(float) - rtlsdr.ZERO_LEVEL
    burst = np.tile(np.r_[np.full(2 * 64, 4.0), np.ones(2 * 192)], len(x) // 512)
    raw = np.clip(np.round(x[: len(burst)] * burst + rtlsdr.ZERO_LEVEL), 0, 255).astype(np.uint8)
    assert rtlsdr_check.usb_swing_db(rtlsdr.to_iq(raw[: 4 * FS])) > 8
    problems = " ".join(_check(raw.tobytes()).problems)
    assert "USB" in problems and "No usable GPS pulse" in problems
    loud = np.clip(np.round(x * 20 + rtlsdr.ZERO_LEVEL), 0, 255).astype(np.uint8)
    assert rtlsdr_check.overload_fraction(loud) > rtlsdr_check.OVERLOAD_MAX


def _save_capture(folder, start_ns: int, late_s: float) -> None:
    """A processed call the way the client saves it, whose sound is ``late_s`` behind its timestamp."""
    fs, n = 100_000, 300_000
    (folder / "captures").mkdir(parents=True)
    (folder / "121500000").mkdir()
    t = (start_ns - 1_700_000_000 * 10**9) / 1e9 + np.arange(n) / fs - late_s
    iq = 0.3 * (1 + 1.5 * voice(t)) * np.exp(2j * np.pi * 80 * t)
    stem = str(start_ns // 10**9)
    sf.write(
        folder / "121500000" / f"{stem}_channel.wav",
        np.column_stack((iq.real, iq.imag)),
        fs,
        subtype="PCM_16",
    )
    side = f"{stem}_{stem}_rx.json"
    (folder / "captures" / side).write_text(json.dumps({"pluto": {"gpsanchor:gps_ns0": start_ns}}))
    timing = {"iq_start_unix_exact_from_sidecar": start_ns / 1e9, "wav_samplerate_hz": FS}
    meta = {
        "file_start_time": start_ns / 1e9,
        "iq_timing": timing,
        "rx_sidecar": f"/x/{side}",
        "snr_mean_db": 20,
    }
    (folder / "121500000" / f"{stem}.json").write_text(json.dumps(meta))


def test_compare_finds_the_offset_between_two_receivers(tmp_path, capsys):
    _save_capture(tmp_path / "a", 1_700_000_100 * 10**9 + 200_000_000, 0.0)
    _save_capture(tmp_path / "b", 1_700_000_100 * 10**9 + 334_567_000, 1.5e-6)
    a, b = (compare_receivers.load_folder(str(tmp_path / d / "121500000")) for d in "ab")
    offset_ns, match, shared = compare_receivers.compare(a[0], b[0])
    assert match > 0.99
    assert shared == pytest.approx(3 - 0.134567, abs=1e-3)
    assert offset_ns == pytest.approx(1500, abs=10)
    assert compare_receivers.main([str(tmp_path / d / "121500000") for d in "ab"]) == 0
    assert "1500 ns late" in capsys.readouterr().out.replace("1499", "1500").replace("1501", "1500")
