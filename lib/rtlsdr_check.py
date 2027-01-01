#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Check the GPS pulse and the noise on an RTL-SDR receiver.

Records for half a minute, or reads a raw ``rtl_sdr`` file, and reports overload, noise on the
listening channels, USB noise, and whether the GPS pulse is found and usable. Stop the client
first, because only one program can use the dongle::

  python3 lib/rtlsdr_check.py
  python3 lib/rtlsdr_check.py --seconds 60 --save before.bin
  python3 lib/rtlsdr_check.py --file before.bin

Run it again after every change to the wiring, and compare the noise and pulse lines. What the
numbers mean is in ``docs/RTLSDR_RECEIVER.md``. The exit code is 0 if nothing looks wrong.
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from gp_config import CLIENT_DIR, add_config_argument, apply_config_arg, load_config

if CLIENT_DIR not in sys.path:
    sys.path.insert(0, CLIENT_DIR)  # for receivers/

from gp_channel_plan import build_channel_plan, resolve_freqs_mhz
from receivers.rtlsdr import DEFAULTS, EDGES, PULSE_S, ClickClock, Ring, to_iq

USB_PACKET = 256  # samples in one 512-byte USB packet
ADC_FULL_SCALE = 127.5

OVERLOAD_MAX = 1e-3  # share of samples at the 8-bit limit
USB_SWING_MAX_DB = 2.0
PULSE_MIN_DB = 18.0
SCATTER_MAX_NS = 100.0


@dataclass
class Report:
    """Lines of (what, value, problem or "")."""

    lines: list[tuple[str, str, str]] = field(default_factory=list)

    def add(self, what: str, value: str, problem: str = "") -> None:
        self.lines.append((what, value, problem))

    @property
    def problems(self) -> list[str]:
        return [p for _, _, p in self.lines if p]

    def text(self) -> str:
        out = [f"{what:<15}{value}{'   <-- look at this' if p else ''}" for what, value, p in self.lines]
        out += [""] + [f"* {p}" for p in self.problems] if self.problems else ["", "Nothing looks wrong."]
        return "\n".join(out)


def overload_fraction(raw: np.ndarray) -> float:
    """Share of samples stuck at the top or bottom of the 8-bit range."""
    return float(np.mean((raw == 0) | (raw == 255)))


def channel_noise_dbfs(x: np.ndarray, fs: int, mix_hz: float, half_width_hz: float) -> float:
    """Typical power in one channel, in dB below the dongle's full scale.

    The median over 50 ms blocks, so a call that fills less than half the recording doesn't count.
    """
    n = fs // 20
    blocks = x[: len(x) // n * n].reshape(-1, n)
    f = np.fft.fftfreq(n, 1 / fs)
    near = abs(f - mix_hz) < half_width_hz
    power = [(abs(np.fft.fft(b)[near]) ** 2).sum() / n**2 for b in blocks]
    return float(10 * np.log10(np.median(power) / ADC_FULL_SCALE**2 + 1e-30))


def usb_swing_db(x: np.ndarray) -> float:
    """How much the noise rises and falls in step with the dongle's USB packets.

    Averages thousands of packets on top of each other. Radio signals come out flat. Noise
    from the dongle's own USB traffic doesn't.
    """
    packets = x[: len(x) // USB_PACKET * USB_PACKET].reshape(-1, USB_PACKET)
    power = (abs(packets) ** 2).mean(0).reshape(-1, 8).mean(1)
    return float(10 * np.log10(power.max() / power.min()))


def run_clock(
    raw: np.ndarray, fs: int, mixes_hz: tuple[float, ...], min_snr_db: float
) -> tuple[ClickClock, Any]:
    """Feed a recording to the receiver's own clock. Returns it, and the second it locked or None."""
    ring = Ring(fs, 20)
    clock = ClickClock(ring, fs, mixes_hz, min_snr_db)
    locked_at = None
    block = fs // 10
    for i in range(0, len(raw) // 2 - block + 1, block):
        ring.write(raw[2 * i : 2 * (i + block)].tobytes())
        clock.update()
        if clock.locked and locked_at is None:
            locked_at = ring.end / fs
    return clock, locked_at


def repeating_pulses_ms(raw: np.ndarray, fs: int, mixes_hz: tuple[float, ...]) -> list[float]:
    """Places in the second, in ms after the first one, where a pulse keeps coming back.

    For when the clock doesn't lock: a pulse of the wrong length shows up here.
    """
    seconds = min(10, len(raw) // (2 * fs) - 1)
    ring = Ring(fs, seconds + 1)
    ring.write(raw[: 2 * (seconds + 1) * fs].tobytes())
    clock = ClickClock(ring, fs, mixes_hz, 10.0)
    found = np.array(
        sorted({t for s in range(seconds) for t in clock.scan(s * fs, (s + 1) * fs + 4096)[:20]})
    )
    if len(found) < 5:
        return []
    hits, first, period = clock.best_period(found)
    if hits < max(5, 0.6 * seconds):
        return []
    place = (found - first) % period
    seen = {0.0}
    for p in place:
        near = np.minimum(abs(place - p), period - abs(place - p)) < 5
        if near.sum() >= 0.6 * seconds and all(min(abs(p - q), period - abs(p - q)) > 50 for q in seen):
            seen.add(float(p))
    return sorted(p / period * 1e3 for p in seen)


def check(raw: np.ndarray, fs: int, lo_hz: float, freqs_hz: tuple[float, ...], half_width_hz: float,
          min_snr_db: float = 12.0) -> Report:  # fmt: skip
    """Run every check on interleaved 8-bit samples."""
    r = Report()
    raw = raw[fs:]  # the first half second can hold the tuner settling
    mixes = tuple(f - lo_hz for f in freqs_hz)

    clipped = overload_fraction(raw)
    r.add("Overload", f"{100 * clipped:.3f}% of samples at the limit",
          "The dongle is overloaded. Lower the gain or add a filter." if clipped > OVERLOAD_MAX else "")  # fmt: skip

    x = to_iq(raw[: 2 * 10 * fs]).astype(np.complex64)
    for f, m in zip(freqs_hz, mixes):
        r.add("Noise", f"{channel_noise_dbfs(x, fs, m, half_width_hz):.1f} dBFS on {f / 1e6:.3f} MHz")
    swing = usb_swing_db(x)
    r.add("USB noise", f"{swing:.1f} dB swing across a USB packet",
          "The dongle hears its own USB traffic. Plug it straight into the computer, without an extension "
          "cable or hub, and keep the antenna line away from the computer." if swing > USB_SWING_MAX_DB else "")  # fmt: skip

    clock, locked_at = run_clock(raw, fs, mixes, min_snr_db)
    if locked_at is None:
        r.add("GPS pulse", f"not found: {clock.why}", "No usable GPS pulse. Check that the GPS board has a fix "
              "and that its PPS pin really pulses (most boards blink an LED).")  # fmt: skip
        places = repeating_pulses_ms(raw, fs, mixes)
        if places:
            r.add("Repeats", "something comes back every second at " + ", ".join(f"{p:.2f} ms" for p in places),
                  f"The receiver looks for two edges {PULSE_S * 1e3:.0f} ms apart. If the gap above is something else, "
                  "set the pulse length on the GPS board.")  # fmt: skip
        return r
    if not clock.locked:
        r.add(
            "GPS pulse",
            f"found after {locked_at:.0f} s, then lost: {clock.why}",
            "The GPS pulse came and went.",
        )
        return r

    if clock.lock_id > 1:
        r.add("Dropouts", f"the pulse was lost and found again {clock.lock_id - 1} times",
              "The GPS pulse drops out. Give the GPS a clearer view of the sky, and look for noise that comes "
              "and goes.")  # fmt: skip
    marks = {e: list(clock.clicks[e]) for e in EDGES}
    seen = sum(len(v) for v in marks.values())
    good = sum(ok for v in marks.values() for _, _, ok in v)
    weak = clock.snr < PULSE_MIN_DB or good < 0.9 * seen
    r.add("GPS pulse", f"{clock.snr:.0f} dB, {good} of {seen} edges usable, locked after {locked_at:.0f} s",
          "The GPS pulse is weak. Look for noise first, then try a smaller resistor." if weak else "")  # fmt: skip
    r.add("Dongle clock", f"{clock.ppm:+.2f} ppm")
    at = {e: {k: t for k, t, ok in marks[e] if ok} for e in EDGES}
    both = sorted(set(at["rise"]) & set(at["fall"]))
    if both:
        length = np.median([at["fall"][k] - at["rise"][k] for k in both]) / clock.period
        r.add("Pulse length", f"{length * 1e3:.3f} ms")
    scatter = []
    for e in EDGES:
        k, t = (np.array(v, float) for v in zip(*at[e].items()))
        off = t - np.polyval(np.polyfit(k, t, min(2, len(k) - 2)), k)
        scatter.append(float(np.sqrt(np.mean(off**2))) / fs * 1e9)
    r.add("Edge scatter", " and ".join(f"{s:.0f}" for s in scatter) + " ns rms, leading and trailing",
          "The pulse edges move around too much to time from." if max(scatter) > SCATTER_MAX_NS else "")  # fmt: skip
    return r


def record(path: str, seconds: float, lo_hz: float, fs: int, gain_db: float, device: int) -> None:
    n = int(seconds * fs)
    cmd = ["rtl_sdr", "-d", str(device), "-f", str(int(round(lo_hz))), "-s", str(fs), "-g", str(gain_db),
           "-n", str(n), path]  # fmt: skip
    print(f"Recording {seconds:g} s at {lo_hz / 1e6:.3f} MHz, gain {gain_db:g} dB ...", flush=True)
    try:
        done = subprocess.run(cmd, capture_output=True, text=True, timeout=seconds + 30)
    except FileNotFoundError:
        sys.exit("rtl_sdr is not installed (sudo apt install rtl-sdr)")
    except subprocess.TimeoutExpired:
        sys.exit("rtl_sdr hung. Unplug the dongle, plug it back in and try again.")
    if not os.path.exists(path) or os.path.getsize(path) < 2 * n:
        print(done.stderr, file=sys.stderr)
        sys.exit("No recording. Is the client still running, or another program using the dongle?")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Check the GPS pulse and the noise on an RTL-SDR receiver")
    add_config_argument(p)
    p.add_argument("--file", help="Check this raw rtl_sdr recording instead of making one")
    p.add_argument("--seconds", type=float, default=30.0, help="How long to record (at least 12)")
    p.add_argument("--save", help="Keep the recording here")
    p.add_argument("--freqs-mhz", help="Comma-separated MHz list (overrides the config)")
    p.add_argument("--lo-mhz", type=float, help="What the dongle is tuned to (overrides the config)")
    p.add_argument("--gain", type=float, help="Tuner gain in dB (overrides the config)")
    args = p.parse_args(argv)
    cfg: dict[str, Any] = load_config(apply_config_arg(args))
    opts = {**DEFAULTS, **(cfg.get("rtlsdr") or {})}
    if args.lo_mhz is not None:
        cfg["rx_lo_mhz"] = args.lo_mhz
    fs = int(opts["sample_rate_hz"])
    freqs = [float(v) for v in args.freqs_mhz.split(",")] if args.freqs_mhz else resolve_freqs_mhz(cfg)
    plan = build_channel_plan(cfg, freqs_mhz=freqs, sample_rate_hz=fs)
    gain = args.gain if args.gain is not None else float(opts["gain_db"])

    temp = None
    path = args.file or args.save
    if path is None:
        fd, temp = tempfile.mkstemp(suffix=".bin", prefix="rtlsdr_check_")
        os.close(fd)
        path = temp
    try:
        if not args.file:
            record(path, max(12.0, args.seconds), plan.rx_lo_hz, fs, gain, int(opts["device_index"]))
        raw = np.fromfile(path, np.uint8)
    finally:
        if temp:
            os.unlink(temp)
    if len(raw) < 2 * 11 * fs:
        sys.exit("The recording is too short: 12 seconds is the least that works.")
    report = check(
        raw, fs, plan.rx_lo_hz, plan.freqs_hz, plan.channel_lpf_hz, float(opts["click_min_snr_db"])
    )
    print(report.text())
    return 1 if report.problems else 0


if __name__ == "__main__":
    raise SystemExit(main())
