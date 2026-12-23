#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Parse pluto_ctld iqwire ZMQ stream blocks (services/iqwire.h)."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Any, Sequence

IQW_MAGIC = 0x31575149  # 'IQW1'
IQW_VERSION = 1

IQW_F_EPOCH_START = 1 << 0
IQW_F_OVERFLOW = 1 << 1
IQW_F_XO_LOCKED = 1 << 2
IQW_F_LAST = 1 << 3

IQW_M_PPS = 1
IQW_M_TX_START = 2
IQW_M_GAIN = 3
IQW_M_TX_HASH = 4


@dataclass(frozen=True)
class PpsAnchor:
    """One PPS edge placed in an iqwire epoch (host-named integer second)."""

    epoch: int
    sample_index: int
    host_unix_s: int
    radio_unix_s: int
    tick: int = 0


def sample_index_from_tick(tick: int, ticks_per_sample: int) -> int:
    tps = max(1, int(ticks_per_sample))
    return int(tick) // tps


def gps_ns_from_pps_anchors(
    anchors: Sequence[PpsAnchor],
    *,
    epoch: int,
    sample_index: int,
    sample_rate_hz: float,
) -> tuple[int, PpsAnchor] | None:
    """
    GPS time of ``sample_index`` from the latest PPS anchor at/before it.

    Uses host integer second of that PPS edge + sample offset / fs. This is the
    iqwire contract for mid-epoch time (markers re-anchor; free-run between).
    """
    if sample_rate_hz <= 0:
        return None
    s = int(sample_index)
    best: PpsAnchor | None = None
    for a in anchors:
        if int(a.epoch) != int(epoch):
            continue
        if int(a.sample_index) > s:
            continue
        if best is None or int(a.sample_index) >= int(best.sample_index):
            best = a
    if best is None:
        return None
    off_ns = int(round((s - int(best.sample_index)) / float(sample_rate_hz) * 1e9))
    return int(best.host_unix_s) * 1_000_000_000 + off_ns, best

# iqw_hdr is 64 bytes little-endian
_HDR_STRUCT = struct.Struct("<IHHIIIIHH I H H d d Q")
# fields: magic, version, hdr_bytes, seq, flags, epoch, channels, format,
#         sample0(lo/hi as Q via I I? ) — careful: sample0 is uint64
# Recreate explicitly:
_HDR = struct.Struct(
    "<"
    "I"  # magic
    "H"  # version
    "H"  # hdr_bytes
    "I"  # seq
    "I"  # flags
    "I"  # epoch
    "H"  # channels
    "H"  # format
    "Q"  # sample0
    "I"  # nsamples
    "H"  # n_markers
    "H"  # ticks_per_sample
    "d"  # sample_rate_hz
    "d"  # center_freq_hz
    "Q"  # epoch_t0_ns
)
assert _HDR.size == 64, _HDR.size

_MARKER = struct.Struct("<QqII")  # tick, value, kind, rsvd
assert _MARKER.size == 24, _MARKER.size


@dataclass
class IqwMarker:
    tick: int
    value: int
    kind: int


@dataclass
class IqwBlock:
    seq: int
    flags: int
    epoch: int
    channels: int
    sample0: int
    nsamples: int
    ticks_per_sample: int
    sample_rate_hz: float
    center_freq_hz: float
    epoch_t0_ns: int
    markers: list[IqwMarker]
    iq: bytes  # raw ci16 interleaved
    # Second coherent RX channel after :func:`split_rx2` (``iq`` then holds RX1 only).
    iq_rx2: bytes | None = None

    @property
    def epoch_start(self) -> bool:
        return bool(self.flags & IQW_F_EPOCH_START)

    @property
    def overflow(self) -> bool:
        return bool(self.flags & IQW_F_OVERFLOW)

    @property
    def xo_locked(self) -> bool:
        """Radio XO discipline LOCKED at this epoch start (flag on epoch-start blocks)."""
        return bool(self.flags & IQW_F_XO_LOCKED)

    @property
    def last(self) -> bool:
        return bool(self.flags & IQW_F_LAST)

    @property
    def pps_marker_count(self) -> int:
        return sum(1 for m in self.markers if int(m.kind) == IQW_M_PPS)

    def pps_anchors_radio_sec(self) -> list[tuple[int, int, int]]:
        """Return (sample_index, radio_unix_s, tick) for each PPS marker on this block."""
        out: list[tuple[int, int, int]] = []
        for m in self.markers:
            if int(m.kind) != IQW_M_PPS:
                continue
            samp = sample_index_from_tick(int(m.tick), int(self.ticks_per_sample))
            out.append((samp, int(m.value), int(m.tick)))
        return out

    def gps_ns_of_sample(self, sample_index_in_epoch: int) -> float:
        """Absolute GPS time (ns) of a sample index within this epoch."""
        # Linear from epoch_t0 (radio OS second + latch). Callers that track host-
        # named PPS anchors should prefer gps_ns_from_pps_anchors().
        return float(self.epoch_t0_ns) + (
            float(sample_index_in_epoch) / float(self.sample_rate_hz) * 1e9
        )


def parse_iqw_message(hdr_frame: bytes, iq_frame: bytes) -> IqwBlock:
    if len(hdr_frame) < 64:
        raise ValueError(f"iqwire hdr too short: {len(hdr_frame)}")
    (
        magic,
        version,
        hdr_bytes,
        seq,
        flags,
        epoch,
        channels,
        fmt,
        sample0,
        nsamples,
        n_markers,
        ticks_per_sample,
        sample_rate_hz,
        center_freq_hz,
        epoch_t0_ns,
    ) = _HDR.unpack_from(hdr_frame, 0)
    if magic != IQW_MAGIC:
        raise ValueError(f"bad iqwire magic 0x{magic:08x}")
    if version != IQW_VERSION:
        raise ValueError(f"unsupported iqwire version {version}")
    if fmt != 1:
        raise ValueError(f"unsupported format {fmt}")
    markers: list[IqwMarker] = []
    off = 64
    for _ in range(int(n_markers)):
        if off + 24 > len(hdr_frame):
            break
        tick, value, kind, _rsvd = _MARKER.unpack_from(hdr_frame, off)
        markers.append(IqwMarker(tick=int(tick), value=int(value), kind=int(kind)))
        off += 24
    expect = int(nsamples) * int(channels) * 4
    if len(iq_frame) < expect:
        raise ValueError(f"iq short: got {len(iq_frame)} want {expect}")
    return IqwBlock(
        seq=int(seq),
        flags=int(flags),
        epoch=int(epoch),
        channels=int(channels),
        sample0=int(sample0),
        nsamples=int(nsamples),
        ticks_per_sample=int(ticks_per_sample),
        sample_rate_hz=float(sample_rate_hz),
        center_freq_hz=float(center_freq_hz),
        epoch_t0_ns=int(epoch_t0_ns),
        markers=markers,
        iq=iq_frame[:expect],
    )


def split_rx2(b: IqwBlock) -> IqwBlock:
    """
    Deinterleave a 2-channel block in place: ``iq`` becomes RX1 ci16 (same layout as a
    1-channel block, so all 4-bytes-per-sample callers are unchanged) and ``iq_rx2`` RX2.
    No-op for 1-channel blocks or blocks already split.
    """
    if int(b.channels) != 2 or b.iq_rx2 is not None:
        return b
    import numpy as np

    arr = np.frombuffer(b.iq, dtype="<i2").reshape(-1, 4)
    b.iq = arr[:, 0:2].tobytes()
    b.iq_rx2 = arr[:, 2:4].tobytes()
    return b


def keep_rx2_only(b: IqwBlock) -> IqwBlock:
    """Make a 2-channel block look like a 1-channel RX2 block: ``iq`` becomes RX2, RX1 is dropped."""
    split_rx2(b)
    if b.iq_rx2 is None:
        raise ValueError("block has no RX2 samples (radio is not streaming channels=2)")
    b.iq, b.iq_rx2 = b.iq_rx2, None
    b.channels = 1
    return b


def block_summary(b: IqwBlock) -> dict[str, Any]:
    return {
        "seq": b.seq,
        "epoch": b.epoch,
        "sample0": b.sample0,
        "nsamples": b.nsamples,
        "rate": b.sample_rate_hz,
        "lo": b.center_freq_hz,
        "epoch_t0_ns": b.epoch_t0_ns,
        "flags": b.flags,
        "n_markers": len(b.markers),
        "epoch_start": b.epoch_start,
        "last": b.last,
    }
