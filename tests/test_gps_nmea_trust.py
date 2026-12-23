#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Trust-gating + PPS/NMEA association tests for host GNRMC peeks."""

from __future__ import annotations

import time
from datetime import datetime, timezone

from gps_nmea import (
    nmea_dm_to_deg,
    parse_gngga_alt_m,
    parse_gnrmc_latlon,
    peek_gnrmc_fix,
    peek_gnrmc_for_pps,
    peek_gnrmc_unix,
    resolve_rmc_to_pps_second,
)


class _FakeSer:
    def __init__(self, chunks: list[bytes]):
        self._chunks = list(chunks)
        self.in_waiting = 0
        self._gp_nmea_buf = b""

    def read(self, n: int) -> bytes:
        if not self._chunks:
            self.in_waiting = 0
            return b""
        c = self._chunks.pop(0)
        self.in_waiting = sum(len(x) for x in self._chunks)
        return c[:n]


def _rmc(
    *,
    status: str,
    unix_s: int,
    lat: str = "0000.0000",
    ns: str = "N",
    lon: str = "00000.0000",
    ew: str = "E",
) -> bytes:
    dt = datetime.fromtimestamp(unix_s, tz=timezone.utc)
    t = dt.strftime("%H%M%S.00")
    d = dt.strftime("%d%m%y")
    return (
        f"$GNRMC,{t},{status},{lat},{ns},{lon},{ew},0.0,0.0,{d},,,A*00\r\n".encode()
    )


def test_latest_void_rejects_prior_a():
    now = int(time.time())
    ser = _FakeSer([_rmc(status="A", unix_s=now - 1200) + _rmc(status="V", unix_s=now)])
    ser.in_waiting = 4096
    fix = peek_gnrmc_fix(ser)
    assert fix["status"] == "V"
    assert fix["unix_s"] is None
    assert fix["reason"] == "void"
    assert peek_gnrmc_unix(ser) is None


def test_a_trusted_even_if_far_from_wall():
    """Large PC skew must not veto a current status-A second on plain peek."""
    now = int(time.time())
    gps_s = now - 19 * 60
    ser = _FakeSer([_rmc(status="A", unix_s=gps_s)])
    ser.in_waiting = 4096
    fix = peek_gnrmc_fix(ser)
    assert fix["status"] == "A"
    assert fix["unix_s"] == gps_s
    assert fix["reason"] == "ok"


def test_resolve_rmc_lag_plus1():
    wall = 1_795_020_656.2
    host_s, how = resolve_rmc_to_pps_second(1_795_020_655, wall=wall)
    assert host_s == 1_795_020_656
    assert how == "rmc_lag_plus1"


def test_resolve_rmc_matches_wall():
    wall = 1_795_020_656.2
    host_s, how = resolve_rmc_to_pps_second(1_795_020_656, wall=wall)
    assert host_s == 1_795_020_656
    assert how == "rmc_matches_wall"


def test_resolve_far_skew_keeps_nmea():
    wall = 1_795_020_656.2
    nmea = 1_795_020_656 - 19 * 60
    host_s, how = resolve_rmc_to_pps_second(nmea, wall=wall)
    assert host_s == nmea
    assert how == "rmc_as_is_skew"


def test_peek_for_pps_promotes_lagging_rmc():
    """Just after PPS: buffer still has N-1; naming must yield N."""
    n = 1_795_020_656
    ser = _FakeSer([_rmc(status="A", unix_s=n - 1)])
    ser.in_waiting = 4096
    fix = peek_gnrmc_for_pps(ser, wait_s=0.0, wall=float(n) + 0.15)
    assert fix["status"] == "A"
    assert fix["nmea_unix_s"] == n - 1
    assert fix["unix_s"] == n
    assert fix["pps_name_reason"] == "rmc_lag_plus1"


def test_rmc_position_degrees():
    """NMEA ddmm.mmmmm → signed decimal degrees."""
    assert abs(nmea_dm_to_deg("4530.00000", "N") - 45.5) < 1e-7
    assert abs(nmea_dm_to_deg("10015.00000", "W") - (-100.25)) < 1e-6
    assert nmea_dm_to_deg("4530.00000", "S") < 0
    assert nmea_dm_to_deg("", "N") is None
    assert nmea_dm_to_deg("4530.00000", "X") is None
    line = (
        "$GNRMC,120000.00,A,4530.00000,N,10015.00000,W,0.0,0.0,041225,,,A*00"
    )
    pos = parse_gnrmc_latlon(line)
    assert pos is not None
    assert abs(pos[0] - 45.5) < 1e-7
    assert abs(pos[1] - (-100.25)) < 1e-6


def _gga(*, tod: str, quality: str = "1", alt: str = "243.4") -> bytes:
    return (
        f"$GNGGA,{tod},4530.00000,N,10015.00000,W,{quality},08,0.9,{alt},M,46.9,M,,*00\r\n"
    ).encode()


def test_gga_altitude_matches_rmc_time():
    line = "$GNGGA,120000.00,4530.00000,N,10015.00000,W,1,08,0.9,243.4,M,46.9,M,,*00"
    assert parse_gngga_alt_m(line, rmc_time="120000.00") == 243.4
    assert parse_gngga_alt_m(line, rmc_time="120001.00") == 243.4
    assert parse_gngga_alt_m(line, rmc_time="120002.00") is None
    assert parse_gngga_alt_m(line.replace(",1,08", ",0,08"), rmc_time="120000.00") is None
    # Midnight wrap is still one second.
    wrap = "$GNGGA,000000.00,4530.00000,N,10015.00000,W,1,08,0.9,243.4,M,46.9,M,,*00"
    assert parse_gngga_alt_m(wrap, rmc_time="235959.00") == 243.4


def test_peek_includes_latlon_only_on_fix():
    now = int(time.time())
    ser = _FakeSer(
        [
            _rmc(
                status="A",
                unix_s=now,
                lat="4530.00000",
                ns="N",
                lon="10015.00000",
                ew="W",
            )
        ]
    )
    ser.in_waiting = 4096
    fix = peek_gnrmc_fix(ser)
    assert fix["status"] == "A"
    assert abs(fix["lat"] - 45.5) < 1e-7
    assert abs(fix["lon"] - (-100.25)) < 1e-6

    void = _FakeSer([_rmc(status="V", unix_s=now, lat="4530.00000", ns="N", lon="10015.00000", ew="W")])
    void.in_waiting = 4096
    vfix = peek_gnrmc_fix(void)
    assert vfix["status"] == "V"
    assert "lat" not in vfix
    assert "lon" not in vfix
    assert "alt_m" not in vfix


def test_peek_altitude_from_gga():
    now = int(time.time())
    dt = datetime.fromtimestamp(now, tz=timezone.utc)
    tod = dt.strftime("%H%M%S.00")
    ser = _FakeSer(
        [
            _rmc(
                status="A",
                unix_s=now,
                lat="4530.00000",
                ns="N",
                lon="10015.00000",
                ew="W",
            )
            + _gga(tod=tod, alt="243.4")
        ]
    )
    ser.in_waiting = 4096
    fix = peek_gnrmc_fix(ser)
    assert fix["status"] == "A"
    assert fix["alt_m"] == 243.4

    stale = _FakeSer(
        [
            _rmc(
                status="A",
                unix_s=now,
                lat="4530.00000",
                ns="N",
                lon="10015.00000",
                ew="W",
            )
            + _gga(tod="000000.00", alt="1.0")
        ]
    )
    # Only accept this if the RMC time is not within 1s of midnight.
    stale.in_waiting = 4096
    sfix = peek_gnrmc_fix(stale)
    if tod[:4] not in ("2359", "0000"):
        assert "alt_m" not in sfix

    bad = _FakeSer(
        [
            _rmc(status="V", unix_s=now)
            + _gga(tod=tod, alt="243.4")
        ]
    )
    bad.in_waiting = 4096
    assert "alt_m" not in peek_gnrmc_fix(bad)


def test_peek_for_pps_waits_for_post_pps_sentence():
    n = int(time.time())
    # First drain sees N-1; later drain sees N (post-PPS RMC).
    ser = _FakeSer([_rmc(status="A", unix_s=n - 1), _rmc(status="A", unix_s=n)])
    ser.in_waiting = len(ser._chunks[0])
    fix = peek_gnrmc_for_pps(ser, wait_s=0.2, wall=float(n) + 0.05)
    assert fix["unix_s"] == n
    assert fix["nmea_unix_s"] == n
    assert fix["pps_name_reason"] == "rmc_matches_wall"


if __name__ == "__main__":
    test_latest_void_rejects_prior_a()
    test_a_trusted_even_if_far_from_wall()
    test_resolve_rmc_lag_plus1()
    test_resolve_rmc_matches_wall()
    test_resolve_far_skew_keeps_nmea()
    test_peek_for_pps_promotes_lagging_rmc()
    test_rmc_position_degrees()
    test_gga_altitude_matches_rmc_time()
    test_peek_includes_latlon_only_on_fix()
    test_peek_altitude_from_gga()
    test_peek_for_pps_waits_for_post_pps_sentence()
    print("ok")
