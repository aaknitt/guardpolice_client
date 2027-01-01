#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Compare the timing of two receivers that recorded the same transmissions.

Give it the folder each client saved one frequency in. The first is the one you trust::

  python3 lib/compare_receivers.py reference/121500000 new/121500000

Both receivers should be at the same place, or close enough that the extra travel time doesn't
matter (1 m is about 3 ns). Calls that overlap are lined up by their audio, and the difference
left between the two timestamps is the timing error. Uploads carry the same timestamps, so this
is what the server would see. A steady difference can be taken out with ``rtlsdr.reference_offset_s``
on a dongle or ``rx_delay`` on any receiver.

Copy the ``captures`` folder along with the frequency folder if you can. Its ``_rx.json`` files hold
the start time to the nanosecond, where the other files only resolve about 240 ns.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
from dataclasses import dataclass

import numpy as np
import soundfile as sf

MIN_OVERLAP_S = 0.3
GOOD_MATCH = 0.85


@dataclass
class Capture:
    path: str
    second: int  # start time, whole seconds and the rest, so nothing is lost to rounding
    rest_s: float
    trusted: bool
    exact: bool  # start time known to the nanosecond
    fs: int
    iq: np.ndarray
    snr_db: float

    def start(self, base: int) -> float:
        return (self.second - base) + self.rest_s

    def end(self, base: int) -> float:
        return self.start(base) + len(self.iq) / self.fs


def load_capture(path: str) -> Capture:
    with open(path, encoding="utf-8") as f:
        meta = json.load(f)
    pcm, fs = sf.read(path[: -len(".json")] + "_channel.wav")
    timing = meta.get("iq_timing") or {}
    start = timing.get("iq_start_unix_exact_from_sidecar")
    trusted, exact = start is not None, False
    unix = float(meta["file_start_time"] if start is None else start)
    second, rest = int(unix), unix - int(unix)
    side = os.path.basename(meta.get("rx_sidecar") or "")
    folder = os.path.dirname(os.path.abspath(path))
    for place in (folder, os.path.join(folder, os.pardir, "captures")):
        if trusted and side and os.path.isfile(os.path.join(place, side)):
            with open(os.path.join(place, side), encoding="utf-8") as f:
                ns = (json.load(f).get("pluto") or {}).get("gpsanchor:gps_ns0")
            if ns:
                second, rest = int(ns) // 10**9, int(ns) % 10**9 / 1e9
                rest += (meta.get("channel_active_start_sample") or 0) / timing["wav_samplerate_hz"]
                exact = True
                break
    rest -= float(meta.get("software_delay_s") or 0)
    snr = float(meta.get("snr_mean_db") or 0)
    return Capture(path, second, rest, trusted, exact, int(fs), pcm[:, 0] + 1j * pcm[:, 1], snr)


def load_folder(folder: str) -> list[Capture]:
    paths = [p for p in sorted(glob.glob(os.path.join(folder, "*.json"))) if not p.endswith("_rx.json")]
    return [load_capture(p) for p in paths if os.path.isfile(p[: -len(".json")] + "_channel.wav")]


def envelope(iq: np.ndarray, fs: int) -> np.ndarray:
    spec = np.fft.fft(iq)
    spec[abs(np.fft.fftfreq(len(iq), 1 / fs)) > 5e3] = 0
    a = abs(np.fft.ifft(spec))
    return a - a.mean()


def audio_delay(a: np.ndarray, b: np.ndarray, fs: int) -> tuple[float, float]:
    """How much later ``b`` is than ``a`` in seconds, and how well they match (0 to 1)."""
    taper = np.hanning(len(a)) ** 0.25
    n = 2 * len(a)
    f = np.fft.rfftfreq(n, 1 / fs)
    voice = (f > 200) & (f < 4500)
    fa = np.fft.rfft(envelope(a, fs) * taper, n) * voice
    fb = np.fft.rfft(envelope(b, fs) * taper, n) * voice
    cross = fb * fa.conj()
    r = np.fft.irfft(cross)
    near = int(0.02 * fs)
    window = np.r_[r[:near], r[-near:]]
    i = int(window.argmax())
    d = (i if i < near else i - 2 * near) / fs
    peak = 0.0
    for step in (1e-6, 1e-7):  # refine between samples
        t = d + np.arange(-10, 11) * step
        v = np.array([(cross * np.exp(2j * np.pi * f * s)).sum().real for s in t])
        j = int(np.clip(v.argmax(), 1, len(v) - 2))
        d = t[j] + 0.5 * (v[j - 1] - v[j + 1]) / (v[j - 1] - 2 * v[j] + v[j + 1]) * step
        peak = float(v.max())
    return float(d), peak / float(np.sqrt((abs(fa) ** 2).sum() * (abs(fb) ** 2).sum()))


def compare(ref: Capture, new: Capture) -> tuple[float, float, float] | None:
    """(offset in ns, match, seconds shared), or ``None`` if they hardly overlap.

    The offset is positive when ``new`` puts the same sound at a later time than ``ref``.
    """
    if ref.fs != new.fs:
        raise ValueError(f"channel_out_rate_hz differs: {ref.fs} and {new.fs}")
    base, fs = ref.second, ref.fs
    t0, t1 = max(ref.start(base), new.start(base)), min(ref.end(base), new.end(base))
    if t1 - t0 < MIN_OVERLAP_S:
        return None
    i, j = (int(np.ceil((t0 - c.start(base)) * fs)) for c in (ref, new))
    n = int((t1 - t0) * fs) - 2
    d, match = audio_delay(ref.iq[i : i + n], new.iq[j : j + n], fs)
    offset = (new.start(base) + j / fs + d) - (ref.start(base) + i / fs)
    return offset * 1e9, match, t1 - t0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Compare the timing of two receivers that heard the same calls")
    p.add_argument("reference", help="Folder from the receiver you trust, e.g. recordings/121500000")
    p.add_argument("new", help="The same folder from the other receiver")
    p.add_argument(
        "--min-match", type=float, default=GOOD_MATCH, help="Leave out calls that match worse than this"
    )
    args = p.parse_args(argv)
    ref, new = load_folder(args.reference), load_folder(args.new)
    for name, caps in (("reference", ref), ("new", new)):
        print(f"{name:>9}: {len(caps)} calls, {sum(c.trusted for c in caps)} with trusted time, "
              f"{sum(c.exact for c in caps)} of those to the nanosecond")  # fmt: skip
    offsets = []
    for n in new:
        for r in ref:
            if not (n.trusted and r.trusted) or (got := compare(r, n)) is None:
                continue
            offset, match, shared = got
            used = match >= args.min_match
            print(f"{n.second}: {shared:4.1f} s shared, SNR {r.snr_db:.0f} and {n.snr_db:.0f} dB, match {match:.2f}, "
                  f"new receiver {offset:+.0f} ns{'' if used else '  (left out)'}")  # fmt: skip
            if used:
                offsets.append(offset)
    if not offsets:
        print("No calls to compare. Both receivers have to hear the same transmissions, with trusted time.")
        return 1
    mid = float(np.median(offsets))
    print(
        f"\n{len(offsets)} calls: the new receiver is {abs(mid):.0f} ns {'late' if mid > 0 else 'early'} (median)"
    )
    if len(offsets) > 2:
        off = abs(np.array(offsets) - mid)
        print(f"Typical call {np.median(off):.0f} ns from that, worst {off.max():.0f} ns")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
