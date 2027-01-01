# SPDX-License-Identifier: GPL-3.0
"""RTL-SDR dongle receiver, timed by a GPS pulse that is mixed into the antenna line.

A dongle has no clock or PPS input, so the GPS board's PPS pin feeds the coax center
through a resistor. Each edge of the pulse then shows up in the I/Q as a wideband click.
This module:

1. finds the two clicks in every second (``ClickClock``),
2. learns from the GPS board's RMC sentences which UTC second they belong to (``Seconds``),
3. cuts out each call, erases the clicks and resamples it onto exact GPS time.

``process_recording.py`` then gets an ordinary capture with a known start time, the same as
from the Pluto. Select it with ``"receiver": "rtlsdr"``. Settings go in an ``rtlsdr`` block
in the config; all of them are optional and default to ``DEFAULTS``. Wiring, setup and the
checks to do before uploading are in ``docs/RTLSDR_RECEIVER.md``.
"""

from __future__ import annotations

import argparse
import collections
import ctypes
import json
import logging
import os
import queue
import re
import signal
import socket
import struct
import subprocess
import threading
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from scipy import fft as sfft

from gp_channel_plan import (
    build_channel_plan,
    empty_channel_activity,
    merge_channel_snr_peaks,
    process_opts_from_cfg,
    resolve_freqs_mhz,
    update_channel_activity,
)
from gp_config import gps_serial_port
from gp_snr import estimate_snr_db_multi
from receivers import EXIT_RESTART

_log = logging.getLogger("guardpolice.receivers.rtlsdr")

DEFAULTS: dict[str, Any] = {
    "device_index": 0,
    "sample_rate_hz": 2_400_000,
    "gain_db": 29.7,
    # Which edge of the pulse marks the second. The front PPS jack on a HamGeek/LibreSDR is
    # inverted, so those stations time from the trailing edge, 0.1 s after the true second.
    # Every station has to use the same edge.
    "pps_edge": "trailing",
    # Added to every timestamp to line the dongle up with a HamGeek. Measured on one pair of
    # receivers; check it against a known station before trusting it on other hardware.
    "reference_offset_s": 6.8e-6,
    "click_min_snr_db": 12.0,
    "keep_awake": True,
    "iq_silence_s": 5.0,
    # Testing: play a raw rtl_sdr recording instead of the dongle. The start is the UTC time
    # of its first sample and has to be right to within 0.3 s.
    "replay_file": None,
    "replay_start_unix": None,
}

PULSE_S = 0.1  # length of the GPS pulse; a board with another length will not lock
ZERO_LEVEL = 127.4  # an 8-bit dongle sample with no signal
# 8-bit samples to int16. Puts the dongle's full scale at 2048 counts, the same as the Pluto's
# 12-bit one, so the levels and clipping in the capture files come out right.
INT16_SCALE = 16.0

WINDOW = 4096  # samples filtered around each click
HALF_TEMPLATE = 32  # half the length of a click template, in samples
OVERSAMPLE = 16  # template resolution, per sample
ERASE_BEFORE, ERASE_AFTER = 6, 10  # samples blanked around each click, about 7 us in all

CLOCKS_AGREE_S = 0.6  # a call is not trusted if a synced computer clock is further off than this
CLICKS_AFTER_S = 3.3  # how long to keep listening to the clicks before a call is written
GPS_EVERY_S = 60  # how often the GPS port is read when nothing is on the air
GPS_STALE_S = 100  # a fix older than this is not trusted

EDGES = ("rise", "fall")


def to_iq(raw: np.ndarray) -> np.ndarray:
    """Interleaved 8-bit dongle samples to complex."""
    f = raw.astype(np.float32) - ZERO_LEVEL
    return f[0::2] + 1j * f[1::2]


def to_ci16(raw: bytes) -> bytes:
    """Interleaved 8-bit dongle samples to the interleaved int16 the rest of the client uses."""
    f = np.frombuffer(raw, np.uint8).astype(np.float32) - ZERO_LEVEL
    return np.round(f * INT16_SCALE).astype("<i2").tobytes()


class Ring:
    """The newest raw samples, addressed by sample number since the stream started."""

    def __init__(self, fs: int, seconds: float):
        self.n = int(fs * seconds)
        self.buf = np.zeros(2 * self.n, np.uint8)
        self.end = 0

    def write(self, data: bytes) -> None:
        a = np.frombuffer(data, np.uint8)
        i = 2 * (self.end % self.n)
        k = min(len(a), len(self.buf) - i)
        self.buf[i : i + k] = a[:k]
        self.buf[: len(a) - k] = a[k:]
        self.end += len(a) // 2

    def raw(self, a: int, b: int) -> np.ndarray:
        """Samples ``a`` up to ``b``, still 8-bit. ``IndexError`` if they are not in the ring."""
        if a < 0 or b > self.end or a < self.end - self.n:
            raise IndexError(f"samples {a}-{b} not held")
        i, size = 2 * (a % self.n), 2 * (b - a)
        if i + size <= len(self.buf):
            return self.buf[i : i + size].copy()
        return np.concatenate([self.buf[i:], self.buf[: i + size - len(self.buf)]])

    def iq(self, a: int, b: int) -> np.ndarray:
        return to_iq(self.raw(a, b))


@dataclass
class Timeline:
    """Where the clicks around a call fell, and whether they are good enough to time it."""

    ok: bool
    why: str
    count: np.ndarray = field(default_factory=lambda: np.zeros(0))  # seconds since lock
    sample: np.ndarray = field(default_factory=lambda: np.zeros(0))  # smoothed click position
    scatter_ns: float | None = None
    used: int | None = None
    seen: int | None = None

    def sample_at(self, count: float) -> float:
        return float(np.interp(count, self.count, self.sample))

    def count_at(self, sample: float) -> float:
        return float(np.interp(sample, self.sample, self.count))


class ClickClock:
    """Finds the two clicks a second and keeps track of where they fall in the stream.

    Before lock it collects every strong short pulse and looks for pairs 0.1 s apart that
    repeat once a second. After lock it predicts each click from the last 15 and measures it
    against a template averaged from the clicks it locked on.
    """

    def __init__(self, ring: Ring, fs: int, mixes_hz: tuple[float, ...], min_snr_db: float):
        self.ring = ring
        self.fs = fs
        self.min_snr = float(min_snr_db)
        self.pulse = int(round(PULSE_S * fs))
        self.offset = {"rise": 0, "fall": self.pulse}
        # The listening channels and the dongle's own DC spike never count as click energy.
        f = np.fft.fftfreq(WINDOW, 1 / fs)
        self.ignore = abs(f) < 2e3
        for m in mixes_hz:
            self.ignore |= abs(f - m) < 15e3
        ramp = np.minimum(np.arange(WINDOW), np.arange(WINDOW)[::-1]) / (WINDOW / 4)
        self.taper = np.minimum(1, ramp).astype(np.float32)
        self.lock_id = 0
        self.reset("starting")

    def reset(self, why: str) -> None:
        """Forget the clock and search again from the newest sample."""
        self.locked = False
        self.why = why
        self.candidates: list[int] = []
        self.scanned = self.ring.end
        self.count = 0  # seconds since lock
        self.lock_id += 1
        self.missed = 0
        self.snr = 0.0
        # (count, sample position, usable) for the last 90 clicks of each edge
        self.clicks: dict[str, collections.deque] = {e: collections.deque(maxlen=90) for e in EDGES}

    @property
    def ppm(self) -> float:
        """Error of the dongle's own clock."""
        return (self.period / self.fs - 1) * 1e6 if self.locked else 0.0

    # --- finding the clicks from nothing

    def scan(self, a: int, b: int) -> list[int]:
        """Positions of the strongest short pulses between two samples.

        Keeps the best 60. Electrical noise can add hundreds of weaker ones.
        """
        half = WINDOW // 2
        n = (b - a) // half - 1
        x = self.ring.iq(a, a + (n + 1) * half)
        spec = sfft.fft(np.lib.stride_tricks.sliding_window_view(x, WINDOW)[::half] * self.taper, axis=1)
        power = (abs(spec) ** 2).mean(0)
        spec[:, self.ignore | (power > 6 * np.percentile(power, 30))] = 0  # drop steady signals
        y = abs(sfft.ifft(spec, axis=1)[:, half // 2 : half // 2 + half]).ravel()
        noise = np.sqrt(np.median(y**2) / np.log(2))
        top = np.argpartition(y, -4000)[-4000:]
        out: list[int] = []
        for i in top[np.argsort(-y[top])]:
            if y[i] < noise * 10 ** (self.min_snr / 20) or len(out) >= 60:
                break
            t = a + half // 2 + int(i)
            if all(abs(t - o) >= 24 for o in out):
                out.append(t)
        return out

    def best_period(self, pairs: np.ndarray) -> tuple[int, int, float]:
        """The once-a-second pattern that fits the most pairs: (how many, first one, period)."""
        best = (0, 0, 0.0)
        for i in range(len(pairs)):
            for j in range(i + 1, len(pairs)):
                m = round((pairs[j] - pairs[i]) / self.fs)
                if m < 5 or abs((pairs[j] - pairs[i]) / m / self.fs - 1) > 60e-6:
                    continue
                period = (pairs[j] - pairs[i]) / m
                k = np.round((pairs - pairs[i]) / period)
                hits = len(set(k[abs(pairs - pairs[i] - k * period) < 3]))
                if hits > best[0]:
                    best = (hits, pairs[i], period)
        return best

    def _make_template(self, at: list[int]) -> tuple[np.ndarray, float] | None:
        """Average the clicks near these samples. Returns the template and where its peak is."""
        segs = [self._segment(j + d) for j in at if (d := self._peak(j)) is not None]
        if len(segs) < 5:
            return None
        ref = segs[0]
        for _ in range(3):
            aligned = []
            for s in segs:
                d, _, c = self._shift(s, ref)
                aligned.append(np.roll(s, -int(round(d * OVERSAMPLE))) * np.exp(-1j * np.angle(c)))
            ref = np.mean(aligned, 0)
        a = abs(ref)
        i = int(a.argmax())
        p, q, r = a[i - 1], a[i], a[i + 1]
        return ref, (i + 0.5 * (p - r) / (p - 2 * q + r)) / OVERSAMPLE - HALF_TEMPLATE

    def _search(self) -> None:
        fs = self.fs
        if self.ring.end - self.scanned < fs + WINDOW:
            return  # nothing new since the last look
        while self.ring.end - self.scanned >= fs + WINDOW:
            self.candidates += self.scan(self.scanned, self.scanned + fs + WINDOW)
            self.scanned += fs
        self.candidates = [c for c in self.candidates if c > self.scanned - 14 * fs]
        found = np.array(sorted(self.candidates))
        if len(found) < 10:
            self.why = f"no clicks seen ({len(found)} candidates)"
            return
        # A rising edge has a partner 0.1 s later.
        pairs = np.array([c for c in found if np.any(abs(found - c - self.pulse) < 14)])
        self.why = f"{len(found)} candidate clicks, {len(pairs)} in pairs"
        hits, first, period = self.best_period(pairs)
        if hits < 7:
            return
        # Something else that pulses steadily, 10 times a second for instance, can pass for the GPS.
        place = (pairs - first) % period
        others = pairs[np.minimum(place, period - place) > 1e-3 * fs]
        if self.best_period(others)[0] >= 5:
            self.why = "more than one steady pulse, so no telling which is the GPS"
            return
        k = np.round((pairs - first) / period)
        oldest = max(WINDOW, self.ring.end - self.ring.n + 2 * WINDOW)
        good = pairs[(abs(pairs - first - k * period) < 3) & (pairs > oldest)]
        self.template = {}
        for e in EDGES:
            made = self._make_template([int(g) + self.offset[e] for g in good])
            if made is None:
                return
            self.template[e] = made
        last = float(good[-1])
        self.period = period
        self.expected = {e: last + self.offset[e] for e in EDGES}
        self.count = 0
        self.locked = True
        self.missed = 0
        self.candidates = []
        _log.info("GPS clicks found: %d pairs, clock error %+.2f ppm", len(good), self.ppm)
        # The clicks that led to the lock can time a call too.
        for back in range(1, int(round((last - good[0]) / period)) + 1):
            for e in EDGES:
                self._measure(e, -back, last + self.offset[e] - back * period)
        for e in EDGES:
            self.clicks[e] = collections.deque(sorted(self.clicks[e]), maxlen=90)

    # --- measuring one click

    def _quiet(self, j: int) -> np.ndarray:
        """The window around sample ``j`` with every narrow signal filtered out."""
        spec = sfft.fft(self.ring.iq(j - WINDOW // 2, j + WINDOW // 2) * self.taper)
        power = abs(spec) ** 2
        loud = power > 40 * np.percentile(power, 40)
        loud = np.convolve(np.r_[loud[-4:], loud, loud[:4]], np.ones(9), "valid") > 0
        spec[loud | self.ignore] = 0
        return sfft.ifft(spec)

    def _peak(self, j: int) -> int | None:
        """How many samples the strongest point near ``j`` is away from it."""
        try:
            a = abs(self._quiet(j)[WINDOW // 2 - 6 : WINDOW // 2 + 7])
        except IndexError:
            return None
        return int(a.argmax()) - 6

    def _segment(self, j: int) -> np.ndarray:
        """The click around sample ``j``, oversampled."""
        n = HALF_TEMPLATE
        spec = sfft.fft(self._quiet(j)[WINDOW // 2 - n : WINDOW // 2 + n])
        padded = np.zeros(2 * n * OVERSAMPLE, complex)
        padded[:n] = spec[:n]
        padded[-n:] = spec[-n:]
        return sfft.ifft(padded) * OVERSAMPLE

    @staticmethod
    def _shift(s: np.ndarray, ref: np.ndarray) -> tuple[float, float, complex]:
        """Delay of ``s`` from ``ref`` in samples, how well they match (0 to 1), and the peak."""
        cc = sfft.ifft(sfft.fft(s) * sfft.fft(ref).conj())
        n = len(cc)
        m = abs(cc)
        m[6 * OVERSAMPLE : -6 * OVERSAMPLE] = 0
        i = int(m.argmax())
        a, b, c = m[i - 1], m[i], m[(i + 1) % n]
        between = 0.5 * (a - c) / (a - 2 * b + c) if a - 2 * b + c else 0.0
        delay = ((i if i < n / 2 else i - n) + between) / OVERSAMPLE
        match = b / np.sqrt((abs(s) ** 2).sum() * (abs(ref) ** 2).sum())
        return delay, match, cc[i]

    def _measure(self, edge: str, count: int, expected: float) -> bool:
        """Measure one click and store it. True if it is a good one."""
        j = int(round(expected))
        d = self._peak(j)
        if d is None:
            return False
        ref, zero = self.template[edge]
        delay, match, _ = self._shift(self._segment(j + d), ref)
        t = j + d + delay + zero
        ok = bool(match > 0.8 and abs(t - expected) < 5)
        if ok and edge == "rise":
            self._note_strength(j)
        self.clicks[edge].append((count, t, ok))
        return ok

    def _note_strength(self, j: int) -> None:
        y = abs(self._quiet(j))
        mid = WINDOW // 2
        noise = np.sqrt(np.median(y[WINDOW // 4 : 3 * WINDOW // 4] ** 2) / np.log(2))
        snr = 20 * np.log10(y[mid - 6 : mid + 7].max() / noise)
        self.snr += (snr - self.snr) * (0.1 if self.snr else 1)

    def update(self) -> None:
        """Use the samples that arrived since the last call."""
        if not self.locked:
            self._search()
            if not self.locked:
                return
        while self.expected["fall"] + self.period + WINDOW < self.ring.end:
            self.count += 1
            good = 0
            for e in EDGES:
                recent = np.array([(k, t) for k, t, ok in list(self.clicks[e])[-15:] if ok])
                if len(recent) >= 4:
                    line = np.polyfit(recent[:, 0] - self.count, recent[:, 1], 1)
                    self.period, expected = float(line[0]), float(line[1])
                else:
                    expected = self.expected[e] + self.period
                good += self._measure(e, self.count, expected)
                self.expected[e] = expected
            self.missed = 0 if good else self.missed + 1
            if self.missed >= 4:
                _log.warning(
                    "GPS clicks lost for %d s; searching again (GPS fix lost, or samples dropped)",
                    self.missed,
                )
                self.reset("clicks lost")
                return

    def timeline(self, edge: str, a: int, b: int) -> Timeline:
        """Smoothed click positions around samples ``a`` to ``b``, if they can be trusted there."""
        if not self.locked:
            return Timeline(False, self.why)
        near = [v for v in self.clicks[edge] if a - 9 * self.fs < v[1] < b + 9 * self.fs]
        if len(near) < 6:
            return Timeline(False, "too few clicks")
        count, at, ok = (np.array(v) for v in zip(*near))
        count = count.astype(float)
        ok = ok.astype(bool)
        k, t = count[ok], at[ok]
        if len(k) < 6 or ok.mean() < 0.7:
            return Timeline(False, f"only {ok.sum()} of {len(ok)} clicks usable")
        if not (t < a).any() or not (t > b).any():
            return Timeline(False, "no click on one side of the call")
        step = np.diff(t) / np.diff(k)
        jump = abs(step - np.median(step)).max()
        if jump > 0.7:
            return Timeline(False, f"click spacing jumped {jump:.1f} samples (lost samples)")
        if np.diff(k).max() > 4:
            return Timeline(False, "gap in the clicks")

        # Replace each click by a straight-line fit to its neighbors, leaving out the odd ones.
        seconds = np.arange(int(count[0]), int(count[-1]) + 1.0)
        smooth = np.zeros(len(seconds))
        left_over = []
        for i, now in enumerate(seconds):
            away = abs(k - now)
            use = away <= max(6, np.sort(away)[3])  # 4 clicks at least, even next to a gap
            for _ in range(3):
                if use.sum() < 4:
                    break
                line = np.polyfit(k[use] - now, t[use], 1)
                off = t - np.polyval(line, k - now)
                spread = max(1.48 * np.median(abs(off[use])), 0.02)
                use = use & (abs(off) < 4 * spread)
            smooth[i] = line[1]
            left_over += list(off[use & (k == now)])
        return Timeline(
            ok=True,
            why="ok",
            count=seconds,
            sample=smooth,
            scatter_ns=float(np.std(left_over) / self.fs * 1e9) if left_over else None,
            used=int(ok.sum()),
            seen=len(ok),
        )


def erase_clicks(x: np.ndarray, at: list[float], mixes_hz: tuple[float, ...], fs: int) -> None:
    """Replace each click, in place, with what the listening channels were doing around it.

    A click lasts a few microseconds. Each channel's carrier is averaged over 48 samples on
    either side and drawn straight across the gap.
    """
    side = 48
    before, after = ERASE_BEFORE, ERASE_AFTER
    n = np.arange(-before - side, after + side + 1)
    gap = (n >= -before) & (n <= after)
    for t in at:
        i = int(round(t))
        if i - before - side < 0 or i + after + side >= len(x):
            continue
        s = x[i - before - side : i + after + side + 1]
        fill = np.zeros(gap.sum(), complex)
        for m in mixes_hz:
            tone = np.exp(2j * np.pi * m / fs * n)
            z = s * tone.conj()
            left, right = z[:side].mean(), z[-side:].mean()
            across = (n[gap] + before + side / 2) / (before + after + side)
            fill += (left + (right - left) * across) * tone[gap]
        x[i - before : i + after + 1] = fill


def read_at(x: np.ndarray, pos0: float, step: float, n: int) -> np.ndarray:
    """``n`` samples of ``x`` read at positions ``pos0 + i * step``, band-limited.

    ``step`` has to be within a few ppm of 1. Each block is delayed by a phase ramp in the
    frequency domain, and blocks are kept short enough that the delay hardly changes in one.
    """
    hop = int(np.clip(0.01 / max(abs(step - 1), 1e-9), 1024, 3072))
    guard = (WINDOW - hop) // 2
    f = np.fft.fftfreq(WINDOW)
    out = np.zeros(n, np.complex64)
    edge = np.zeros(WINDOW, np.complex64)
    x = np.concatenate([edge, x, edge])
    for s in range(0, n, 256 * hop):
        starts = np.arange(s, min(n, s + 256 * hop), hop)
        pos = pos0 + (starts + hop / 2) * step - hop / 2 + WINDOW
        whole = np.floor(pos).astype(int)
        idx = whole[:, None] - guard + np.arange(WINDOW)
        ramp = np.exp(2j * np.pi * f * (pos - whole)[:, None]).astype(np.complex64)
        y = sfft.ifft(sfft.fft(x[np.clip(idx, 0, len(x) - 1)], axis=1) * ramp, axis=1)
        y = y[:, guard : guard + hop].ravel()
        out[s : s + len(y)] = y[: n - s]
    return out


def to_gps_time(x: np.ndarray, x_start: int, tl: Timeline, count0: float, n: int, fs: int) -> np.ndarray:
    """``n`` samples at exactly ``fs`` a second, starting ``count0`` seconds after lock.

    ``x`` holds the dongle's samples from stream position ``x_start``. The dongle's clock drifts,
    so each second gets its own straight line.
    """
    pad = 2 * WINDOW
    parts = []
    for i in range(0, n, fs):
        m = min(fs, n - i)
        p0 = tl.sample_at(count0 + i / fs)
        p1 = tl.sample_at(count0 + (i + m) / fs)
        lo = max(0, int(p0) - x_start - pad)
        parts.append(read_at(x[lo : int(p1) - x_start + pad], p0 - x_start - lo, (p1 - p0) / m, m))
    return np.concatenate(parts)


class Seconds:
    """Names each click's UTC second from the GPS board's RMC sentences.

    The computer's clock never sets the time. If it is synced to the network it can veto a second
    that is clearly wrong, in ``CallWriter.write``.
    """

    def __init__(self) -> None:
        self.utc0: int | None = None  # UTC second of count 0
        self.lock_id = -1
        self.votes: collections.deque = collections.deque(maxlen=5)
        self.last: int | None = None

    def note(self, clock: ClickClock, rmc_unix: int, rmc_sample: float) -> None:
        """An RMC sentence for second ``rmc_unix`` arrived at this sample."""
        if not clock.locked or rmc_unix == self.last:
            return
        if clock.lock_id != self.lock_id:
            self.utc0 = None
            self.votes.clear()
            self.lock_id = clock.lock_id
        self.last = rmc_unix
        count = clock.count + (rmc_sample - clock.expected["rise"]) / clock.period
        # The sentence for a second arrives up to 0.9 s after that second starts.
        self.votes.append(int(np.floor(rmc_unix - count + 0.9)))
        utc0, n = collections.Counter(self.votes).most_common(1)[0]
        if n >= 3 and utc0 != self.utc0:
            if self.utc0 is not None:
                _log.warning("UTC second corrected by %+d s", utc0 - self.utc0)
            self.utc0 = utc0

    def set(self, clock: ClickClock, utc0: int) -> None:
        self.lock_id, self.utc0 = clock.lock_id, utc0

    def get(self, clock: ClickClock) -> int | None:
        return self.utc0 if clock.lock_id == self.lock_id else None


class GpsPort:
    """Short looks at the USB GPS, for the UTC second and the fix.

    The port is kept closed as much as possible. While it is open its USB traffic leaks into
    the antenna line through the pulse wiring (3 dB more noise on 121.5 MHz and 7 dB near
    132 MHz with our parts). The clicks do the timing, so a look now and then is enough.
    """

    def __init__(self, port: str | None, clock: ClickClock, seconds: Seconds, ring: Ring):
        self.port = port
        self.clock = clock
        self.seconds = seconds
        self.ring = ring
        self.fix: dict[str, Any] = {"status": "?", "reason": "no serial port"}
        self.seen_end = -1  # where the stream was at the last RMC sentence
        # When each block arrived, minus when it would have on a perfect clock. Only 5 s are kept:
        # after lost samples the older ones are wrong, and a new lock takes longer than that.
        self.lag: collections.deque = collections.deque(maxlen=50)
        self._ser: Any = None
        self._seen = 0.0  # monotonic time of the last RMC sentence
        self._opened = 0.0
        self._retry = 0.0
        self._flushed = False
        self._trouble: bool | None = None

    def fix_ok(self) -> bool:
        return self.fix.get("status") == "A" and time.monotonic() - self._seen <= GPS_STALE_S

    def position(self) -> tuple[float | None, float | None, float | None]:
        if self.fix.get("status") != "A":
            return None, None, None
        return self.fix.get("lat"), self.fix.get("lon"), self.fix.get("alt_m")

    def _due(self, busy: bool, confirm: int | None) -> bool:
        age = time.monotonic() - self._seen
        if not self.clock.locked:
            return age > 15  # a second can't be named until the clicks are found
        if self.seconds.get(self.clock) is None:
            return age > 1  # three short looks, with quiet gaps to keep hearing the clicks
        if not busy and confirm is not None and self.seen_end < confirm:
            return True
        every = GPS_EVERY_S if self.fix.get("status") == "A" else 5
        return age > every and (not busy or age > GPS_STALE_S - 15)

    def poll(self, busy: bool, confirm: int | None) -> None:
        """Open, read or close the port as needed. Call once per block.

        ``busy`` is true while a call is being recorded. ``confirm`` is the end of a call that
        only waits for the fix to be confirmed.
        """
        if not self.port:
            return
        now = time.monotonic()
        if self._ser is None:
            if now >= self._retry and self._due(busy, confirm):
                self._open(now)
            return
        from gps_nmea import nmea_stats, peek_gnrmc_fix

        try:
            if not self._flushed:
                # A sentence held since before the port was open would name the wrong second.
                self._ser.reset_input_buffer()
                self._flushed = True
                return
            new = peek_gnrmc_fix(self._ser)
            at = nmea_stats(self._ser).rmc_mono
        except Exception:
            new, at = {}, None
        if at is not None and at > self._seen:
            self.fix = new
            self._seen = at
            self.seen_end = self.ring.end
            if new.get("unix_s") is not None:
                self.seconds.note(self.clock, int(new["unix_s"]), (at - min(self.lag)) * self.clock.fs)
        elif now - max(self._opened, at or 0) > 6:
            _log.warning("GPS silent for 6 s, opening the port again")
            self.fix = {"status": "?", "reason": "gps_silent"}
            self._trouble = None
            self._retry = now + 5
            self.close()
            return
        # Altitude comes in a later sentence than the fix, so give it a moment.
        complete = self.fix.get("status") != "A" or "alt_m" in new or (at is not None and now - at > 0.4)
        if at is not None and not self._due(busy, confirm) and complete:
            self.fix = {**new} if new else self.fix
            self.close()

    def _open(self, now: float) -> None:
        from gps_nmea import open_gps_serial

        try:
            self._ser = open_gps_serial(self.port, timeout=0.05)
        except Exception as e:
            if self._trouble is not True:
                _log.warning(
                    "GPS serial port unavailable (%s): calls have no trusted time until it's back", e
                )
            self.fix = {"status": "?", "reason": "no serial port"}
            self._trouble = True
            self._retry = now + 10
            return
        if self._trouble is not False:
            _log.info("GPS port %s open", self.port)
        self._trouble = False
        self._opened = now
        self._flushed = False

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None


class Dongle:
    """Runs ``rtl_sdr`` and queues its samples, or plays a recording as fast as it can be used."""

    def __init__(self, opts: dict[str, Any], lo_hz: float, fs: int, block: int):
        self.block = block
        self.queue: queue.Queue = queue.Queue(maxsize=100)
        self.error = ""
        self._stopping = False
        self._proc: subprocess.Popen | None = None
        self._spinners: list[subprocess.Popen] = []
        self._latency_fd: int | None = None
        self._file = open(opts["replay_file"], "rb") if opts["replay_file"] else None
        if self._file:
            return
        if opts["keep_awake"]:
            self._keep_awake()
        cmd = ["rtl_sdr", "-d", str(opts["device_index"]), "-f", str(int(round(lo_hz))),
               "-s", str(fs), "-g", str(opts["gain_db"]), "-"]  # fmt: skip
        _log.info("starting %s", " ".join(cmd))
        self._proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True
        )
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._read_errors, daemon=True).start()

    def _keep_awake(self) -> None:
        """Keep the processor out of deep sleep, which makes it drop USB samples.

        2 us still allows the lightest sleep. 0 would keep every core spinning, which put 3 dB
        of noise on 132 MHz on one computer. Without permission for the device file (see the
        docs), three idle-priority loops keep the processor busy instead.
        """
        try:
            self._latency_fd = os.open("/dev/cpu_dma_latency", os.O_WRONLY)
            os.write(self._latency_fd, struct.pack("i", 2))
            _log.info("processor sleep states held off")
        except OSError as e:
            _log.warning(
                "cannot hold off processor sleep (%s); running 3 idle-priority loops instead", e.strerror
            )
            spin = "while kill -0 %d 2>/dev/null; do i=0; while [ $i -lt 100000 ]; do i=$((i+1)); done; done"
            cmd = ["nice", "-n", "19", "sh", "-c", spin % os.getpid()]
            self._spinners = [subprocess.Popen(cmd) for _ in range(3)]

    def _read(self) -> None:
        while not self._stopping:
            data = self._proc.stdout.read(2 * self.block)
            if len(data) < 2 * self.block:
                break
            try:
                self.queue.put((data, time.monotonic()), timeout=5)
            except queue.Full:
                self.error = "processing fell behind"
                break
        self.queue.put((None, time.monotonic()))

    def _read_errors(self) -> None:
        for line in self._proc.stderr:
            text = line.decode("utf-8", "replace").strip()
            if re.search(r"lost|fail|error|busy|No supported", text, re.I):
                self.error = text
                _log.warning("rtl_sdr: %s", text)

    def get(self, timeout: float) -> tuple[bytes | None, float]:
        """The next block and when it arrived, or ``None`` at the end. ``queue.Empty`` on timeout."""
        if self._file:
            data = self._file.read(2 * self.block)
            return (data if len(data) == 2 * self.block else None), time.monotonic()
        return self.queue.get(timeout=timeout)

    def close(self) -> None:
        self._stopping = True
        if self._file:
            self._file.close()
        if self._proc is not None:
            self._proc.send_signal(signal.SIGINT)
            try:
                self._proc.wait(5)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        for p in self._spinners:
            p.kill()
        if self._latency_fd is not None:
            os.close(self._latency_fd)


@dataclass
class Call:
    """One recording in progress, in stream sample numbers."""

    start: int
    opened_unix: float  # by the computer's clock
    first_hot: list
    last_hot: list
    end: int = 0
    blocks: int = 0
    quiet_s: float = 0.0
    trimmed_s: float = 0.0
    peaks: Any = None


@dataclass
class _Job:
    """Everything needed to write a call, copied so the stream can carry on."""

    call: Call
    raw: np.ndarray
    raw_start: int
    clicks: list[float]
    timeline: Timeline
    utc0: int | None
    threshold_db: float
    fix: dict[str, Any]
    position: tuple[float | None, float | None, float | None]
    meta: dict[str, Any]


class CallWriter:
    """Puts finished calls on GPS time and hands them to the shared capture writer."""

    def __init__(
        self, opts: dict[str, Any], args: argparse.Namespace, ctx: dict[str, Any], plan: Any, fs: int
    ):
        self.opts = opts
        self.args = args
        self.cfg = ctx["cfg"]
        self.cfg_path = ctx["config_path"]
        self.plan = plan
        self.fs = fs
        self.edge = "rise" if opts["pps_edge"] == "leading" else "fall"
        self.trim_s = (
            float(self.cfg.get("hang_tail_trim_s", 0.35)) if self.cfg.get("trim_hang_tail", True) else 0.0
        )
        self._threads: list[threading.Thread] = []

    def write(
        self,
        call: Call,
        ring: Ring,
        clock: ClickClock,
        seconds: Seconds,
        gps: GpsPort,
        threshold_db: float,
    ) -> None:
        """Copy what is needed now. The slow part runs in its own thread."""
        tl = clock.timeline(self.edge, call.start, call.end)
        utc0 = seconds.get(clock)
        if tl.ok and utc0 is None:
            tl.ok, tl.why = False, "UTC second not known yet"
        if tl.ok and not self.opts["replay_file"] and not gps.fix_ok():
            tl.ok, tl.why = False, "GPS fix lost"
        if tl.ok and not self.opts["replay_file"] and computer_clock_synced():
            # A GPS that just woke up can be a second or two off until it hears the leap second count.
            # Network time is good enough to notice. Without it, the GPS is taken at its word.
            true_start = utc0 + tl.count_at(call.start) + (PULSE_S if self.edge == "fall" else 0)
            if abs(true_start - call.opened_unix) > CLOCKS_AGREE_S:
                tl.ok, tl.why = False, "GPS and computer clocks disagree"
        pad = 2 * WINDOW
        raw_start = max(call.start - pad, ring.end - ring.n, 0)
        job = _Job(
            call=call,
            raw=ring.raw(raw_start, min(call.end + pad, ring.end)),
            raw_start=raw_start,
            clicks=[t - raw_start for e in EDGES for _, t, _ in clock.clicks[e]] if clock.locked else [],
            timeline=tl,
            utc0=utc0,
            threshold_db=threshold_db,
            fix=dict(gps.fix),
            position=gps.position(),
            meta={
                "receiver": "rtlsdr",
                "clock_ppm": round(clock.ppm, 4),
                "click_snr_db": round(clock.snr, 1),
                "click_scatter_ns": tl.scatter_ns,
                "clicks_used": tl.used,
                "clicks_seen": tl.seen,
                "timing": tl.why,
                "pps_edge": self.opts["pps_edge"],
                "reference_offset_s": self.opts["reference_offset_s"],
                "relocks": clock.lock_id - 1,
            },
        )
        thread = threading.Thread(target=self._run, args=(job,), name="gp-rtlsdr-write")
        self._threads = [t for t in self._threads if t.is_alive()] + [thread]
        thread.start()
        if self.opts["replay_file"]:
            thread.join()

    def finish(self) -> None:
        for t in self._threads:
            t.join(60)

    def _run(self, job: _Job) -> None:
        try:
            self._write(job)
        except Exception:
            _log.exception("writing a call failed")

    def _on_gps_time(self, x: np.ndarray, job: _Job) -> tuple[np.ndarray, int]:
        """The call at exactly the nominal sample rate, and the UTC nanosecond of its first sample."""
        tl = job.timeline
        count = tl.count_at(job.call.start)
        whole = int(np.floor(count))
        offset_ns = int(round(self.opts["reference_offset_s"] * 1e9))
        # Uploads carry whole microseconds, so start on one.
        start_ns = -(-(int(round((count - whole) * 1e9)) + offset_ns) // 1000) * 1000
        count0 = whole + (start_ns - offset_ns) * 1e-9
        y = to_gps_time(x, job.raw_start, tl, count0, job.call.end - job.call.start, self.fs)
        return y, (job.utc0 + whole) * 1_000_000_000 + start_ns

    def _write(self, job: _Job) -> None:
        from receivers import pluto  # shared capture writer (WAV, sidecar, process_recording)

        call, tl, fs = job.call, job.timeline, self.fs
        x = to_iq(job.raw).astype(np.complex64)
        erase_clicks(x, job.clicks, self.plan.mixes_hz(), fs)
        if tl.ok:
            y, start_ns = self._on_gps_time(x, job)
            open_unix_s, source = start_ns // 1_000_000_000, "rtlsdr_pps_click"
        else:
            y, start_ns = x[call.start - job.raw_start : call.end - job.raw_start], None
            open_unix_s, source = int(call.opened_unix), "untrusted_" + re.sub(r"\W+", "_", tl.why)
        out = np.empty(2 * len(y), "<i2")
        out[0::2] = np.clip(np.round(y.real * INT16_SCALE), -32767, 32767)
        out[1::2] = np.clip(np.round(y.imag * INT16_SCALE), -32767, 32767)
        meta = {**job.meta, "overload_fraction": float(np.mean((job.raw == 0) | (job.raw == 255)))}
        _log.info("call %.2f s: %s", (call.end - call.start) / fs, json.dumps(meta))
        lat, lon, alt_m = job.position
        snap = pluto._CaptureSnapshot(
            iq=out.tobytes(),
            iq_rx2=None,
            sample_rate=fs,
            active_blocks=call.blocks,
            iq_start_ns=start_ns,
            open_unix_s=open_unix_s,
            mlat_timing_ok=tl.ok,
            iq_time_source=source,
            channel_snr_peak_db=call.peaks,
            channel_first_hot_sample=call.first_hot,
            channel_last_hot_sample=call.last_hot,
            host_gps_status=str(job.fix.get("status")),
            host_gps_reason=str(job.fix.get("reason")),
            host_gps_lat=lat,
            host_gps_lon=lon,
            host_gps_alt_m=alt_m,
            last_meta=meta,
            hang_s=float(self.args.hang),
            trimmed_s=call.trimmed_s,
        )
        pluto._write_capture_from_snapshot(
            snap,
            cfg=self.cfg,
            cfg_path=self.cfg_path,
            args=self.args,
            rx_lo_hz=self.plan.rx_lo_hz,
            channel_hz=self.plan.primary_hz,
            snr_thresh=job.threshold_db,
            channel_freqs_hz=self.plan.freqs_hz,
            hang_tail_trim_s=self.trim_s,
            channel_active_lead_s=float(self.cfg.get("channel_active_lead_s", 0)),
            channel_active_trail_s=float(self.cfg.get("channel_active_trail_s") or 0),
        )


def computer_clock_synced() -> bool:
    """Whether Linux says its clock is being kept right over the network.

    A computer without internet, or with a flat clock battery, may have any time at all.
    """
    try:
        state = ctypes.CDLL(None).adjtimex(ctypes.create_string_buffer(512))  # all zeros only asks
    except (AttributeError, OSError):
        return False  # not Linux
    return 0 <= state < 5  # 5 is TIME_ERROR, not synchronized


def still_alive() -> None:
    """Tell systemd that samples are arriving. With ``WatchdogSec`` set it restarts us if this stops."""
    address = os.environ.get("NOTIFY_SOCKET")
    if not address:
        return
    if address[0] == "@":
        address = "\0" + address[1:]
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
            s.sendto(b"WATCHDOG=1", address)
    except OSError:
        pass


def add_arguments(p: argparse.ArgumentParser) -> None:
    p.add_argument("--freqs-mhz", default=None, help="Comma-separated MHz list (overrides the config)")
    p.add_argument("--gain", type=float, default=None, help="Tuner gain in dB (overrides the config)")
    p.add_argument("--snr-threshold", type=float, default=None)
    p.add_argument("--hang", type=float, default=1.0, help="Close after this many seconds without signal")
    p.add_argument("--max-record-s", type=float, default=None)
    p.add_argument("--max-seconds", type=float, default=0.0, help="Stop after this long (0 = keep running)")
    p.add_argument("--no-process", action="store_true")
    p.add_argument("--monitor-port", type=int, default=None)
    p.add_argument("--replay-file", default=None, help="Testing: play a raw rtl_sdr recording")
    p.add_argument(
        "--replay-start", type=float, default=None, help="Testing: UTC time of its first sample, within 0.3 s"
    )


def run(args: argparse.Namespace, ctx: dict[str, Any]) -> int:
    from receivers import pluto

    cfg, cfg_path = ctx["cfg"], ctx["config_path"]
    opts = {**DEFAULTS, **(cfg.get("rtlsdr") or {})}
    if args.replay_file:
        opts["replay_file"], opts["replay_start_unix"] = args.replay_file, args.replay_start
    if args.gain is not None:
        opts["gain_db"] = args.gain
    if opts["pps_edge"] not in ("leading", "trailing"):
        _log.error("rtlsdr.pps_edge must be leading or trailing")
        return 2
    replay, replay_start = opts["replay_file"], opts["replay_start_unix"]

    tap = None
    if args.monitor_port is None or args.monitor_port > 0:
        from rx_monitor import start_passive

        tap = start_passive(cfg, cfg_path, port=args.monitor_port)
    ctx["tap"] = tap

    def phase(*a: Any) -> None:
        if tap is not None:
            tap.board.phase(*a)

    fs = int(opts["sample_rate_hz"])
    block = fs // 10
    args.max_record_s = pluto.resolve_max_record_s(args.max_record_s, cfg)
    args.rx_port = 1
    freqs = [float(v) for v in args.freqs_mhz.split(",")] if args.freqs_mhz else resolve_freqs_mhz(cfg)
    plan = build_channel_plan(cfg, freqs_mhz=freqs, sample_rate_hz=fs)
    mixes = plan.mixes_hz()
    popts = process_opts_from_cfg(cfg)
    threshold = float(
        args.snr_threshold if args.snr_threshold is not None else cfg.get("snr_threshold_db", 12)
    )
    _log.info(
        "LO %.6f MHz, channels %s MHz, %g MS/s, gain %g dB, %s edge",
        plan.rx_lo_hz / 1e6,
        ",".join(f"{f / 1e6:.3f}" for f in plan.freqs_hz),
        fs / 1e6,
        opts["gain_db"],
        opts["pps_edge"],
    )
    phase("config", "ok", os.path.basename(cfg_path))
    phase("clock_sync", "skipped", "not needed for a dongle")
    phase("radio", "running", "RTL-SDR")

    ring = Ring(fs, args.max_record_s + args.hang + CLICKS_AFTER_S + 12)
    clock = ClickClock(ring, fs, mixes, opts["click_min_snr_db"])
    seconds = Seconds()
    gps = GpsPort(None if replay else gps_serial_port(cfg), clock, seconds, ring)
    writer = CallWriter(opts, args, ctx, plan, fs)
    after = CLICKS_AFTER_S * fs

    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    source = Dongle(opts, plan.rx_lo_hz, fs, block)
    call: Call | None = None
    waiting: list[Call] = []  # closed, but still listening to the clicks that follow
    blocks = recordings = 0
    was_locked = False
    rc = 0

    def write(c: Call) -> None:
        writer.write(c, ring, clock, seconds, gps, threshold)

    def close(c: Call) -> None:
        nonlocal recordings
        trim = int(min(c.quiet_s, writer.trim_s) * fs)
        c.end = ring.end - trim
        c.trimmed_s = trim / fs
        waiting.append(c)
        recordings += 1

    try:
        while not stop.is_set():
            if args.max_seconds and ring.end >= args.max_seconds * fs:
                break
            if tap is not None and tap.restart.is_set():
                rc = EXIT_RESTART
                break
            try:
                data, arrived = source.get(float(opts["iq_silence_s"]))
            except queue.Empty:
                _log.error("no samples for %.0f s: dongle lost", opts["iq_silence_s"])
                rc = 3
                break
            if data is None:
                if not replay:
                    _log.error("the dongle stopped: %s", source.error or "no message")
                    phase("radio", "failed", source.error)
                    rc = 3
                break

            ring.write(data)
            blocks += 1
            gps.lag.append(arrived - ring.end / fs)
            if blocks == 1:
                phase("radio", "ok", "RTL-SDR")
                phase("stream", "ok", f"{fs / 1e6:g} MS/s")
                phase("receiving", "ok", "samples arriving")
                phase("xo_lock", "running", "looking for the GPS clicks")
            clock.update()
            if clock.locked != was_locked:
                was_locked = clock.locked
                if was_locked:
                    phase("xo_lock", "ok", f"clock error {clock.ppm:+.2f} ppm")
                else:
                    phase("xo_lock", "running", clock.why)

            if replay:
                gps.fix = {"status": "A", "reason": "replay"}
                if replay_start is not None and clock.locked and seconds.get(clock) is None:
                    seconds.set(clock, int(round(replay_start + clock.expected["rise"] / fs - clock.count)))
            else:
                done = waiting and ring.end >= waiting[0].end + after
                gps.poll(busy=call is not None, confirm=waiting[0].end if done else None)

            tail = data[-2 * popts.snr_fft_size :] if popts.snr_tail_only else data
            snr, _, _, _, snrs = estimate_snr_db_multi(
                to_ci16(tail),
                fs,
                mixes,
                channel_hz=plan.channel_lpf_hz,
                fft_size=popts.snr_fft_size,
                tail_only=popts.snr_tail_only,
            )
            hot = snr >= threshold

            if tap is not None:
                new = tap.take_config()
                if new is not None:
                    if "snr_threshold_db" in new[1] and args.snr_threshold is None:
                        threshold = float(new[0].get("snr_threshold_db", threshold))
                        tap.board.note_config("Applied live: snr_threshold_db")
                    rest = [p for p in new[1] if p != "snr_threshold_db"]
                    if rest:
                        tap.board.note_config("Needs a restart: " + ", ".join(rest), restart_paths=rest)
                if tap.store.watched():
                    trap = {
                        "mode": "Active" if call else "Idle",
                        "freqs_hz": list(plan.freqs_hz),
                        "snr_db": [float(s) for s in snrs],
                        "threshold_db": threshold,
                        "rx_port": 1,
                    }
                    stats = {"gain0": opts["gain_db"], "gain1": None}
                    tap.offer(to_ci16(data), None, plan.rx_lo_hz, fs, {"stats": stats, "trap": trap})

            if call is None and hot:
                first, last = empty_channel_activity(len(mixes))
                if replay_start:
                    opened = replay_start + (ring.end - block) / fs
                else:
                    opened = time.time() - (time.monotonic() - arrived) - block / fs
                call = Call(start=ring.end - block, opened_unix=opened, first_hot=first, last_hot=last)
            if call is not None:
                call.blocks += 1
                call.peaks = merge_channel_snr_peaks(call.peaks, snrs)
                update_channel_activity(
                    call.first_hot,
                    call.last_hot,
                    offset=ring.end - block - call.start,
                    n_samples=block,
                    snrs_db=snrs,
                    threshold_db=threshold,
                )
                call.quiet_s = 0.0 if hot else call.quiet_s + block / fs
                if call.quiet_s >= args.hang or ring.end - call.start >= args.max_record_s * fs:
                    close(call)
                    call = None

            while waiting and ring.end >= waiting[0].end + after:
                # Wait for the fix to be confirmed since the call ended, but not for more than 6 s.
                unconfirmed = gps.port and gps.seen_end < waiting[0].end
                if unconfirmed and ring.end < waiting[0].end + after + 6 * fs:
                    break
                write(waiting.pop(0))

            if blocks % 10 == 1:
                still_alive()
                if clock.locked:
                    clicks = f"locked {clock.ppm:+.3f} ppm {clock.snr:.0f} dB"
                else:
                    clicks = f"searching: {clock.why}"
                known = "known" if seconds.get(clock) is not None else "unknown"
                line = (
                    f"clicks {clicks}, UTC second {known}, gps={gps.fix.get('status')}, "
                    f"relocks={clock.lock_id - 1}, queue={source.queue.qsize()}"
                )
                mode = "Active" if call else "Idle"
                _log.info(
                    "t=%.0f s snr=%s dB mode=%s %s",
                    ring.end / fs,
                    ",".join(f"{s:.1f}" for s in snrs),
                    mode,
                    line,
                )
                if tap is not None:
                    tap.board.set_live(
                        mode=mode,
                        xo_state="LOCKED" if clock.locked else "SEARCHING",
                        pps=line,
                        gps=str(gps.fix.get("status")),
                        snr_db={f"{f / 1e6:.3f}": round(float(s), 1) for f, s in zip(plan.freqs_hz, snrs)},
                        blocks=blocks,
                        lo_mhz=plan.rx_lo_hz / 1e6,
                        gain_db=opts["gain_db"],
                        threshold_db=threshold,
                        recordings=recordings,
                    )
    finally:
        source.close()
        if call is not None:
            close(call)
        for c in waiting:
            write(c)
        writer.finish()
        gps.close()
        while any(t.name == "gp-process-recording" for t in threading.enumerate()):
            time.sleep(0.2)
    return rc
