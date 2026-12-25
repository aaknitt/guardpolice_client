#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0
"""Host USB GPS NMEA helpers (GNRMC) for absolute-second scheduling and position."""

from __future__ import annotations

import logging
import struct
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any

import serial

_log = logging.getLogger("guardpolice.gps_nmea")

# RMC is 1 Hz. At a PPS edge the newest sentence is normally about 1 s old (the
# previous second's); a two-second-old one means a sentence was missed or delayed.
RMC_MAX_AGE_S = 1.5
# Arrival spacing above this is logged as late even when no second was skipped.
_RMC_LATE_S = 1.5
_LOG_MIN_INTERVAL_S = 1.0


@dataclass
class NmeaStats:
    """Serial read history and RMC continuity for one open GPS port."""

    line_buf: bytes = b""
    # (monotonic, bytes waiting, bytes read, RMC times completed by this read)
    reads: deque[tuple[float, int, int, tuple[str, ...]]] = field(
        default_factory=lambda: deque(maxlen=60)
    )
    rmc_mono: float | None = None
    rmc_time: str = ""
    rmc_status: str = "?"
    rmc_gaps: int = 0
    rmc_late: int = 0
    bad_lines: int = 0
    read_errors: int = 0
    log_mono: dict[str, float] = field(default_factory=dict)
    suppressed: dict[str, int] = field(default_factory=dict)


def nmea_stats(ser: Any) -> NmeaStats:
    """The :class:`NmeaStats` attached to ``ser`` (created on first use)."""
    st = getattr(ser, "_gp_nmea_stats", None)
    if st is None:
        st = NmeaStats()
        setattr(ser, "_gp_nmea_stats", st)
    return st


def _warn_limited(st: NmeaStats, kind: str, now: float, msg: str) -> None:
    """Warn at most once per second per ``kind``; the next line counts the rest."""
    last = st.log_mono.get(kind)
    if last is not None and now - last < _LOG_MIN_INTERVAL_S:
        st.suppressed[kind] = st.suppressed.get(kind, 0) + 1
        return
    st.log_mono[kind] = now
    skipped = st.suppressed.pop(kind, 0)
    _log.warning("%s%s", msg, f" ({skipped} similar not logged)" if skipped else "")


def nmea_checksum_ok(line: str) -> bool:
    """True when ``line`` is ``$...*HH`` and HH is the XOR of the body."""
    s = line.strip()
    if not s.startswith("$"):
        return False
    body, star, given = s[1:].partition("*")
    if not star or len(given) != 2:
        return False
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(given, 16)
    except ValueError:
        return False


def _tty_error_counts(ser: Any) -> str:
    """Kernel error counters for the port (TIOCGICOUNT), or ``n/a``."""
    try:
        import fcntl

        raw = fcntl.ioctl(ser.fileno(), 0x545D, bytes(80))
        v = struct.unpack("20i", raw)
        return f"frame={v[6]} overrun={v[7]} parity={v[8]} brk={v[9]} buf_overrun={v[10]}"
    except Exception:
        return "n/a"


def _read_history(st: NmeaStats, now: float, *, span_s: float = 3.0) -> str:
    """Recent reads as ``-age:waiting/read[RMC times]``, plus the longest gap between reads."""
    recent = [r for r in st.reads if now - r[0] <= span_s]
    longest = max((b[0] - a[0] for a, b in zip(recent, recent[1:])), default=0.0)
    items = " ".join(
        f"-{now - t:.2f}s:{waiting}/{got}" + (f"[{','.join(rmc)}]" if rmc else "")
        for t, waiting, got, rmc in recent
    )
    return f"longest_read_gap={longest:.2f}s reads(waiting/read)={items}"


def _note_rmc(ser: Any, st: NmeaStats, line: str, now: float) -> None:
    """Record one checksum-valid RMC; log a skipped second or a late arrival."""
    fields = line.split(",")
    tod_txt = fields[1] if len(fields) > 1 else ""
    status = _rmc_status(line)
    tod, prev_tod = _nmea_tod_s(tod_txt), _nmea_tod_s(st.rmc_time)
    gap_s = None if st.rmc_mono is None else now - st.rmc_mono
    step = None if tod is None or prev_tod is None else (tod - prev_tod) % 86400
    problem = ""
    if step is not None and step != 1:
        st.rmc_gaps += 1
        problem = f"RMC sequence break (step {step} s, expected 1)"
    elif gap_s is not None and gap_s > _RMC_LATE_S:
        st.rmc_late += 1
        problem = "RMC late, no second skipped"
    if problem:
        _warn_limited(
            st,
            "rmc",
            now,
            f"{problem}: {st.rmc_time or 'blank'}/{st.rmc_status} -> {tod_txt or 'blank'}/{status}, "
            f"{gap_s or 0.0:.2f}s between arrivals; totals gaps={st.rmc_gaps} late={st.rmc_late} "
            f"bad_lines={st.bad_lines} read_errors={st.read_errors}; "
            f"tty {_tty_error_counts(ser)}; {_read_history(st, now)}",
        )
    if status != st.rmc_status and st.rmc_mono is not None:
        _log.warning("RMC status %s -> %s at %s", st.rmc_status, status, tod_txt or "blank")
    st.rmc_mono, st.rmc_time, st.rmc_status = now, tod_txt, status


def _track_lines(st: NmeaStats, chunk: bytes, now: float) -> list[str]:
    """Split newly read bytes into lines; return the valid RMCs and log damaged lines."""
    *lines, st.line_buf = (st.line_buf + chunk).split(b"\n")
    st.line_buf = st.line_buf[-1024:]
    out: list[str] = []
    for raw in lines:
        text = raw.decode("ascii", errors="replace").strip()
        if not text:
            continue
        if nmea_checksum_ok(text):
            if text.startswith(("$GNRMC", "$GPRMC")):
                out.append(text)
            continue
        # The first line after opening the port is usually cut off.
        if st.rmc_mono is None and not out:
            continue
        st.bad_lines += 1
        _warn_limited(st, "bad_line", now, f"damaged NMEA line dropped: {raw[:200]!r}")
    return out

def parse_gnrmc_unix(sentence: str) -> int | None:
    """
    Parse ``$GNRMC`` / ``$GPRMC`` to an integer UTC Unix second.

    Returns:
      - int: valid fix (status A)
      - -1: void / invalid navigation status
      - None: unparseable / incomplete sentence
    """
    s = sentence.strip()
    if not (s.startswith("$GNRMC") or s.startswith("$GPRMC")):
        return None
    fields = s.split(",")
    if len(fields) < 10:
        return None
    try:
        status = fields[2].strip().upper()
        if status != "A":
            return -1
        time_str = fields[1]
        date_str = fields[9]
        if not time_str or not date_str:
            return None
        if "." in time_str:
            time_obj = datetime.strptime(time_str, "%H%M%S.%f")
        else:
            time_obj = datetime.strptime(time_str, "%H%M%S")
        date_obj = datetime.strptime(date_str, "%d%m%y")
        combined = datetime(
            year=date_obj.year,
            month=date_obj.month,
            day=date_obj.day,
            hour=time_obj.hour,
            minute=time_obj.minute,
            second=time_obj.second,
            microsecond=time_obj.microsecond,
            tzinfo=timezone.utc,
        )
        return int(combined.timestamp())
    except ValueError:
        return -1


def nmea_dm_to_deg(field: str, hemi: str) -> float | None:
    """NMEA ``ddmm.mmmm`` / ``dddmm.mmmm`` plus N/S/E/W to signed decimal degrees."""
    raw = (field or "").strip()
    h = (hemi or "").strip().upper()
    if not raw or h not in ("N", "S", "E", "W"):
        return None
    try:
        v = float(raw)
    except ValueError:
        return None
    if v < 0:
        return None
    deg = int(v // 100)
    minutes = v - deg * 100.0
    if minutes >= 60.0:
        return None
    out = float(deg) + minutes / 60.0
    if h in ("N", "S"):
        if out > 90.0:
            return None
    elif out > 180.0:
        return None
    if h in ("S", "W"):
        out = -out
    return out


def parse_gnrmc_latlon(sentence: str) -> tuple[float, float] | None:
    """Latitude and longitude from a GNRMC/GPRMC sentence, or None if absent/invalid."""
    fields = sentence.strip().split(",")
    if len(fields) < 7:
        return None
    lat = nmea_dm_to_deg(fields[3], fields[4])
    lon = nmea_dm_to_deg(fields[5], fields[6])
    if lat is None or lon is None:
        return None
    return lat, lon


def _rmc_status(sentence: str) -> str:
    fields = sentence.split(",")
    if len(fields) < 3:
        return "?"
    st = fields[2].strip().upper()
    return st if st in ("A", "V") else "?"


def _latest_complete_sentence(data: str, tags: tuple[str, ...]) -> str | None:
    """Chronologically last complete, checksum-valid sentence whose talker is in ``tags``."""
    best_i = -1
    best_line: str | None = None
    for tag in tags:
        start = 0
        while True:
            i = data.find(tag, start)
            if i < 0:
                break
            end = data.find("\n", i)
            if end < 0:
                break
            line = data[i:end].strip("\r")
            if i >= best_i and nmea_checksum_ok(line):
                best_i = i
                best_line = line
            start = end + 1
    return best_line


def _latest_complete_rmc(data: str) -> str | None:
    """Chronologically last complete GNRMC/GPRMC line in ``data`` (by buffer index)."""
    return _latest_complete_sentence(data, ("$GNRMC", "$GPRMC"))


def _latest_complete_gga(data: str) -> str | None:
    """Chronologically last complete GNGGA/GPGGA line in ``data``."""
    return _latest_complete_sentence(data, ("$GNGGA", "$GPGGA"))


def _nmea_tod_s(field: str) -> int | None:
    """``hhmmss`` / ``hhmmss.ss`` to seconds since midnight, or None."""
    raw = (field or "").strip()
    if len(raw) < 6:
        return None
    try:
        hh = int(raw[0:2])
        mm = int(raw[2:4])
        ss = int(float(raw[4:]))
    except ValueError:
        return None
    if not (0 <= hh <= 23 and 0 <= mm <= 59 and 0 <= ss <= 60):
        return None
    return hh * 3600 + mm * 60 + min(ss, 59)


def _tod_within_s(a: int, b: int, slack_s: int) -> bool:
    d = abs(int(a) - int(b))
    return min(d, 86400 - d) <= int(slack_s)


def parse_gngga_alt_m(sentence: str, *, rmc_time: str | None = None) -> float | None:
    """
    Orthometric altitude (meters) from a GNGGA/GPGGA sentence.

    Quality 0 and a non-meter unit are rejected. When ``rmc_time`` is set, the
    GGA time-of-day must be within one second of that RMC time so a leftover
    sentence cannot supply altitude for a newer fix.
    """
    fields = sentence.strip().split(",")
    if len(fields) < 11:
        return None
    talker = fields[0].split("*", 1)[0]
    if talker not in ("$GNGGA", "$GPGGA"):
        return None
    quality = fields[6].strip()
    if not quality or quality == "0":
        return None
    if rmc_time is not None:
        gga_tod = _nmea_tod_s(fields[1])
        rmc_tod = _nmea_tod_s(rmc_time)
        if gga_tod is None or rmc_tod is None or not _tod_within_s(gga_tod, rmc_tod, 1):
            return None
    try:
        alt = float(fields[9])
    except ValueError:
        return None
    unit = fields[10].strip().upper().split("*", 1)[0]
    if unit and unit != "M":
        return None
    return alt


def extract_last_gnrmc_unix(buf: bytes) -> int | None:
    """Return parse result for the last complete GNRMC/GPRMC in ``buf``."""
    line = _latest_complete_rmc(buf.decode("ascii", errors="ignore"))
    if line is None:
        return None
    return parse_gnrmc_unix(line)


def open_gps_serial(port: str, baud: int = 9600, timeout: float = 0.2) -> serial.Serial:
    return serial.Serial(port, baud, timeout=timeout)


def _drain_nmea_buf(ser: serial.Serial, *, max_read: int = 4096) -> str:
    """Read until the port is empty into a sticky decode buffer; return its text."""
    st = nmea_stats(ser)
    now = time.monotonic()
    first_waiting = 0
    chunk = b""
    for i in range(16):
        try:
            waiting = int(getattr(ser, "in_waiting", 0) or 0)
            if i == 0:
                first_waiting = waiting
            if waiting <= 0:
                break
            got = ser.read(min(waiting, max_read))
        except Exception as e:
            st.read_errors += 1
            _warn_limited(
                st, "read_error", now, f"GPS serial read failed (total {st.read_errors}): {e!r}"
            )
            break
        if not got:
            break
        chunk += got
    rmcs = _track_lines(st, chunk, now) if chunk else []
    st.reads.append(
        (now, first_waiting, len(chunk), tuple(t.split(",")[1] or "blank" for t in rmcs))
    )
    for text in rmcs:
        _note_rmc(ser, st, text, now)
    buf = (getattr(ser, "_gp_nmea_buf", b"") + chunk)[-8192:]
    setattr(ser, "_gp_nmea_buf", buf)
    return buf.decode("ascii", errors="ignore")


def peek_gnrmc_fix(
    ser: serial.Serial,
    *,
    max_read: int = 4096,
) -> dict[str, Any]:
    """
    Latest complete RMC in the sticky buffer (status / raw second).

    Uses **only** the chronologically latest sentence:
      - status V / missing / unparseable → no unix second (does not reuse an older A)
      - status A → ``unix_s`` is the RMC time field as-is (may still lag the PPS edge)

    For naming a PPS edge, prefer :func:`peek_gnrmc_for_pps` which waits for the
    post-PPS sentence and resolves the N vs N-1 ambiguity.

    Returns keys: ``status`` (A/V/?), ``unix_s`` (int|None), ``reason``, ``raw_line``.
    A valid fix also includes ``lat`` and ``lon`` (decimal degrees) from that same
    sentence, and ``alt_m`` when the buffer's latest GGA is a quality>0 fix within
    one second of this RMC. ``age_s`` is the time since that RMC was read. A void or unparseable sentence never carries a position.
    """
    data = _drain_nmea_buf(ser, max_read=max_read)
    line = _latest_complete_rmc(data)
    if not line:
        return {
            "status": "?",
            "unix_s": None,
            "reason": "no_rmc",
            "raw_line": None,
        }
    status = _rmc_status(line)
    parsed = parse_gnrmc_unix(line)
    if status == "V" or parsed == -1:
        return {
            "status": "V",
            "unix_s": None,
            "reason": "void",
            "raw_line": line,
        }
    if parsed is None or status != "A":
        return {
            "status": status if status in ("A", "V") else "?",
            "unix_s": None,
            "reason": "unparseable",
            "raw_line": line,
        }
    out: dict[str, Any] = {
        "status": "A",
        "unix_s": int(parsed),
        "reason": "ok",
        "raw_line": line,
        "nmea_unix_s": int(parsed),
    }
    rmc_mono = nmea_stats(ser).rmc_mono
    if rmc_mono is not None:
        out["age_s"] = max(0.0, time.monotonic() - rmc_mono)
    pos = parse_gnrmc_latlon(line)
    if pos is not None:
        out["lat"], out["lon"] = pos
    rmc_fields = line.split(",")
    gga = _latest_complete_gga(data)
    if gga is not None and len(rmc_fields) > 1:
        alt_m = parse_gngga_alt_m(gga, rmc_time=rmc_fields[1])
        if alt_m is not None:
            out["alt_m"] = float(alt_m)
    return out


def resolve_rmc_to_pps_second(nmea_unix_s: int, *, wall: float) -> tuple[int, str]:
    """
    Map an RMC time field onto the UTC second opened by the preceding PPS.

    Hardware order is consistent: PPS at the top of second N, then NMEA for N
    follows later in that second. Just after the pulse the sticky buffer often
    still holds RMC for N-1.

    Host wall is used **only** to resolve that adjacent-second case
    (``nmea == floor(wall) - 1`` → PPS second is ``floor(wall)``). If NMEA and
    wall disagree by more than one second, NMEA is left unchanged (PC clock is
    not an absolute authority).
    """
    nmea_s = int(nmea_unix_s)
    wall_s = int(wall)
    if nmea_s == wall_s - 1:
        return wall_s, "rmc_lag_plus1"
    if nmea_s == wall_s:
        return nmea_s, "rmc_matches_wall"
    if abs(nmea_s - wall_s) == 1:
        # nmea == wall_s + 1 near a boundary — keep NMEA
        return nmea_s, "rmc_ahead_keep"
    return nmea_s, "rmc_as_is_skew"


def peek_gnrmc_for_pps(
    ser: serial.Serial,
    *,
    wait_s: float = 0.35,
    max_read: int = 4096,
    wall: float | None = None,
) -> dict[str, Any]:
    """
    Name the UTC integer second of a PPS edge from host GNRMC.

    1. Peek current RMC.
    2. If it still shows ``floor(wall)-1`` (typical just after PPS), wait up to
       ``wait_s`` for the post-PPS sentence to arrive.
    3. Apply :func:`resolve_rmc_to_pps_second` so a lingering N-1 becomes N when
       wall confirms we have entered the next second.

    A sentence older than ``RMC_MAX_AGE_S`` cannot name this edge. That case also
    waits for a newer one; if none arrives the result has ``stale=True`` and the
    caller must not use ``unix_s``.

    ``unix_s`` in the result is the PPS edge second (not necessarily the raw
    RMC field); raw RMC is preserved as ``nmea_unix_s``.
    """
    wall0 = float(time.time() if wall is None else wall)
    fix = peek_gnrmc_fix(ser, max_read=max_read)
    if fix.get("unix_s") is None:
        return fix

    s = int(fix["unix_s"])
    wall_s = int(wall0)
    waited_s = 0.0
    stale = float(fix.get("age_s", 0.0)) > RMC_MAX_AGE_S
    # PPS first, then NMEA: wait for RMC to catch up when it still shows prior second.
    if (s == wall_s - 1 or stale) and wait_s > 0:
        t_deadline = time.monotonic() + float(wait_s)
        while time.monotonic() < t_deadline:
            time.sleep(0.015)
            fix2 = peek_gnrmc_fix(ser, max_read=max_read)
            if fix2.get("unix_s") is None:
                if fix2.get("status") == "V":
                    return fix2
                continue
            s2 = int(fix2["unix_s"])
            if s2 >= wall_s or (stale and s2 != s):
                fix = fix2
                s = s2
                stale = False
                waited_s = float(wait_s) - max(0.0, t_deadline - time.monotonic())
                break
        wall0 = float(time.time() if wall is None else wall)

    host_s, how = resolve_rmc_to_pps_second(s, wall=wall0)
    out = dict(fix)
    out["nmea_unix_s"] = int(fix.get("nmea_unix_s") or s)
    out["unix_s"] = int(host_s)
    out["reason"] = "ok"
    out["pps_name_reason"] = how
    out["pps_wait_s"] = float(waited_s)
    out["stale"] = bool(stale)
    return out


def peek_gnrmc_status(ser: serial.Serial, *, max_read: int = 4096) -> str:
    """
    Non-blocking-ish host GPS status from the latest RMC in the serial buffer.

    Returns ``A`` (fix), ``V`` (void), or ``?`` (no usable sentence yet).
    """
    return str(peek_gnrmc_fix(ser, max_read=max_read).get("status") or "?")


def peek_gnrmc_unix(
    ser: serial.Serial,
    *,
    max_read: int = 4096,
) -> int | None:
    """
    Trusted host GNRMC/GPRMC UTC Unix second, or None.

    Latest RMC only; void never yields a second (older A in the buffer is ignored).
    Sample offsets within that second come from the radio's PPS-latched sample
    index — not the SDR RTC or PC wall.
    """
    fix = peek_gnrmc_fix(ser, max_read=max_read)
    unix_s = fix.get("unix_s")
    return int(unix_s) if unix_s is not None else None


def wait_gnrmc_unix(
    ser: serial.Serial,
    *,
    timeout_s: float = 30.0,
    require_fix: bool = True,
) -> dict[str, Any]:
    """
    Read until a trusted GNRMC with status A (or any parseable time if require_fix=False).

    Returns dict with keys: unix_s (int|None), source, raw_line, waited_s.
    """
    t0 = time.time()
    last_void = None
    while time.time() - t0 < timeout_s:
        fix = peek_gnrmc_fix(ser)
        if fix.get("status") == "V":
            last_void = fix.get("raw_line")
        if fix.get("unix_s") is not None:
            return {
                "unix_s": int(fix["unix_s"]),
                "source": "host_gnrmc",
                "raw_line": fix.get("raw_line"),
                "waited_s": time.time() - t0,
                "reason": fix.get("reason"),
            }
        if not require_fix and last_void is not None:
            # Void sentence still carries a clock if fields present — not used when require_fix.
            pass
        time.sleep(0.05)
    return {
        "unix_s": None,
        "source": "timeout",
        "raw_line": last_void,
        "waited_s": time.time() - t0,
    }


def schedule_t0_gps(
    *,
    lead_s: float,
    ser: serial.Serial | None = None,
    nmea_timeout_s: float = 5.0,
    allow_wall_clock: bool = True,
) -> dict[str, Any]:
    """
    Choose an integer PPS-edge second ``lead_s`` ahead for pluto_ctld ``t0_gps``.

    Prefers host GNRMC (status A). Falls back to host wall clock if allowed.
    """
    nmea: dict[str, Any] | None = None
    now_ref: float | None = None
    source = "wall_clock"
    if ser is not None:
        nmea = wait_gnrmc_unix(ser, timeout_s=nmea_timeout_s, require_fix=True)
        if nmea.get("unix_s") is not None:
            # GNRMC second is the integer UTC second that just completed / is current.
            # Use wall monotonic alignment: take max(nmea, wall) as coarse now.
            wall = time.time()
            now_ref = max(float(nmea["unix_s"]), wall)
            source = "host_gnrmc"
        elif not allow_wall_clock:
            return {
                "t0_gps": None,
                "now_ref": None,
                "source": "nmea_unavailable",
                "nmea": nmea,
                "error": "no valid host GNRMC and wall-clock fallback disabled",
            }
    if now_ref is None:
        if not allow_wall_clock:
            return {
                "t0_gps": None,
                "now_ref": None,
                "source": "nmea_unavailable",
                "nmea": nmea,
                "error": "no GPS serial and wall-clock fallback disabled",
            }
        now_ref = time.time()
        source = "wall_clock"
        _log.warning(
            "scheduling t0_gps from host wall clock (no valid GNRMC); "
            "absolute calendar authenticity needs a GPS fix"
        )
    t0 = int(now_ref) + max(1, int(lead_s))
    # Ensure enough lead even if we are late in the current second.
    while t0 - time.time() < float(lead_s) - 0.05:
        t0 += 1
    return {
        "t0_gps": t0,
        "now_ref": now_ref,
        "source": source,
        "nmea": nmea,
        "lead_s": lead_s,
    }
