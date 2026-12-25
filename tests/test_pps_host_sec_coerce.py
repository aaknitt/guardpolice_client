#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""PPS second naming: when RMC may move the radio's PPS count."""

from __future__ import annotations

from iqwire import PpsAnchor
from receivers.pluto import (
    RmcSkewStreak,
    StreamTrap,
    _apply_confirmed_rebind,
    coerce_pps_host_second,
    pps_edge_is_live,
)


def _run(edges, *, count_offset=0, live=True):
    """
    Feed ``(true second, RMC-derived second or None)`` edges through the namer.

    ``count_offset`` is how wrong the radio count starts. Returns the error of
    each named second.
    """
    streak = RmcSkewStreak()
    offset = count_offset
    errors = []
    for true_s, rmc in edges:
        host_s, _how, rebind = coerce_pps_host_second(
            rmc_host_s=rmc, radio_propagated_s=true_s + offset, streak=streak, live=live
        )
        if rebind:
            offset = host_s - true_s
        errors.append(host_s - true_s)
    return errors


def test_agreeing_rmc() -> None:
    assert _run([(s, s) for s in range(1000, 1010)]) == [0] * 10


def test_one_old_rmc_cannot_move_the_count() -> None:
    """2026-12-24 21:50:04: one edge offered a two-second-old RMC."""
    edges = [(1002, 1002), (1003, 1003), (1004, 1002), (1005, 1005), (1006, 1006)]
    assert _run(edges) == [0] * 5


def test_stale_rmc_keeps_the_count() -> None:
    assert _run([(1003, 1003), (1004, None), (1005, None), (1006, 1006)]) == [0] * 4


def test_count_behind_is_corrected() -> None:
    """Two seconds behind used to be refused forever."""
    assert _run([(s, s) for s in range(1000, 1006)], count_offset=-2) == [-2, -2, 0, 0, 0, 0]


def test_count_ahead_is_corrected() -> None:
    """Dec 18 lab-pluto-02: the radio count jumped 11 s ahead."""
    assert _run([(s, s) for s in range(1000, 1006)], count_offset=11) == [11, 11, 0, 0, 0, 0]


def test_catchup_never_renames_old_edges() -> None:
    """Dec 5 lab-pluto-02: RMC says now while the edges are seconds old."""
    assert _run([(s, s + 3) for s in range(1000, 1010)], live=False) == [0] * 10


def test_changing_offset_is_not_confirmed() -> None:
    assert _run([(1000, 1003), (1001, 1003), (1002, 1003), (1003, 1003)]) == [0] * 4


def test_missing_inputs() -> None:
    s = RmcSkewStreak()
    assert coerce_pps_host_second(
        rmc_host_s=50, radio_propagated_s=None, streak=s, live=False
    ) == (50, "rmc_bind_host0", True)
    assert coerce_pps_host_second(
        rmc_host_s=None, radio_propagated_s=None, streak=s, live=True
    ) == (None, "no_host_sec", False)


def test_edge_is_live() -> None:
    assert pps_edge_is_live(recv_wait_s=0.08, since_last_marker_s=1.0)
    assert not pps_edge_is_live(recv_wait_s=0.001, since_last_marker_s=1.0)
    assert not pps_edge_is_live(recv_wait_s=0.08, since_last_marker_s=0.2)
    assert not pps_edge_is_live(recv_wait_s=0.08, since_last_marker_s=None)


def test_confirmed_rebind_renames_recent_edges_and_distrusts_open_capture() -> None:
    state = StreamTrap()
    for i, s in enumerate((997, 998, 999)):
        state.pps_anchors.append(
            PpsAnchor(epoch=0, sample_index=i, host_unix_s=s, radio_unix_s=s)
        )
    state.mode = "Active"
    state.mlat_timing_ok = True
    _apply_confirmed_rebind(state, epoch=0, skew=2)
    assert [a.host_unix_s for a in state.pps_anchors] == [997, 1000, 1001]
    assert state.mlat_timing_ok is False
