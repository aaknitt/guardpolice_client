#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""PPS host-second coercion: directional skew vs radio-propagated time."""

from __future__ import annotations

from receivers.pluto import coerce_pps_host_second


def test_rmc_agrees_rebinds() -> None:
    host_s, how, rebind = coerce_pps_host_second(
        rmc_host_s=1000, radio_propagated_s=1000
    )
    assert host_s == 1000
    assert how == "rmc_agrees_radio"
    assert rebind is True


def test_rmc_adjacent_second_still_agrees() -> None:
    host_s, how, rebind = coerce_pps_host_second(
        rmc_host_s=1001, radio_propagated_s=1000
    )
    assert host_s == 1001
    assert how == "rmc_agrees_radio"
    assert rebind is True


def test_rmc_reject_three_second_skew() -> None:
    """The Dec 5 lab-pluto-02 failure mode: RMC=now, radio edge is 3 s earlier."""
    host_s, how, rebind = coerce_pps_host_second(
        rmc_host_s=1796493860, radio_propagated_s=1796493857
    )
    assert host_s == 1796493857
    assert how.startswith("rmc_reject_skew")
    assert rebind is False


def test_rmc_heal_when_radio_ahead() -> None:
    """Dec 18 lab-pluto-02: radio PPS marker jumped ahead; trust status-A RMC."""
    host_s, how, rebind = coerce_pps_host_second(
        rmc_host_s=1797618371, radio_propagated_s=1797618382
    )
    assert host_s == 1797618371
    assert how.startswith("rmc_heal_radio_ahead")
    assert rebind is True


def test_rmc_only_binds_host0() -> None:
    host_s, how, rebind = coerce_pps_host_second(
        rmc_host_s=50, radio_propagated_s=None
    )
    assert host_s == 50
    assert how == "rmc_bind_host0"
    assert rebind is True


def test_radio_only_no_rebind() -> None:
    host_s, how, rebind = coerce_pps_host_second(
        rmc_host_s=None, radio_propagated_s=77
    )
    assert host_s == 77
    assert how == "radio_propagate"
    assert rebind is False


def test_neither() -> None:
    host_s, how, rebind = coerce_pps_host_second(
        rmc_host_s=None, radio_propagated_s=None
    )
    assert host_s is None
    assert how == "no_host_sec"
    assert rebind is False


if __name__ == "__main__":
    test_rmc_agrees_rebinds()
    test_rmc_adjacent_second_still_agrees()
    test_rmc_reject_three_second_skew()
    test_rmc_heal_when_radio_ahead()
    test_rmc_only_binds_host0()
    test_radio_only_no_rebind()
    test_neither()
    print("ok")
