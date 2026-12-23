#!/usr/bin/env python3
"""
Configure a u-blox GPS TimePulse output from the command line.

Default behavior enables 1PPS (1 Hz, 50% duty) on TP index 0.
"""

import argparse
import sys
import time
from typing import Optional

import serial


UBX_SYNC_1 = 0xB5
UBX_SYNC_2 = 0x62
UBX_CLASS_CFG = 0x06
UBX_ID_CFG_TP5 = 0x31
UBX_CLASS_ACK = 0x05
UBX_ID_ACK_ACK = 0x01
UBX_ID_ACK_NAK = 0x00


def ubx_checksum(payload: bytes) -> tuple[int, int]:
    ck_a = 0
    ck_b = 0
    for b in payload:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return ck_a, ck_b


def build_cfg_tp5(
    frequency_hz: int,
    enabled: bool,
    pulse_ratio_fraction: float,
    tp_idx: int = 0,
) -> bytes:
    if frequency_hz <= 0:
        raise ValueError("frequency_hz must be > 0")
    if not (0.0 < pulse_ratio_fraction <= 1.0):
        raise ValueError("pulse_ratio_fraction must be in (0.0, 1.0]")
    if not (0 <= tp_idx <= 1):
        raise ValueError("tp_idx must be 0 or 1")

    # UBX-CFG-TP5 payload is 32 bytes.
    payload = bytearray(32)
    payload[0] = tp_idx  # tpIdx
    payload[1] = 1  # version

    # antCableDelay/rfGroupDelay left as 0.
    # Frequency when unlocked / locked.
    payload[8:12] = int(frequency_hz).to_bytes(4, "little", signed=False)
    payload[12:16] = int(frequency_hz).to_bytes(4, "little", signed=False)

    # pulseLenRatio and pulseLenRatioLock use 0..2^32-1 scaling of 0..100%.
    ratio_u32 = int((2**32 - 1) * pulse_ratio_fraction)
    payload[16:20] = ratio_u32.to_bytes(4, "little", signed=False)
    payload[20:24] = ratio_u32.to_bytes(4, "little", signed=False)

    # Flags:
    # bit0 active, bit1 lockGpsFreq, bit2 lockedOtherSet, bit3 isFreq, bit4 isLength.
    # 0xEF is commonly used in existing scripts for active, GPS-locked, frequency mode.
    flags = 0x000000EF if enabled else 0x000000EE
    payload[28:32] = flags.to_bytes(4, "little", signed=False)

    msg_body = bytes([UBX_CLASS_CFG, UBX_ID_CFG_TP5, 0x20, 0x00]) + bytes(payload)
    ck_a, ck_b = ubx_checksum(msg_body)
    return bytes([UBX_SYNC_1, UBX_SYNC_2]) + msg_body + bytes([ck_a, ck_b])


def read_ubx_packet(ser: serial.Serial, timeout_s: float) -> Optional[bytes]:
    end = time.time() + timeout_s
    state = 0
    header = bytearray()
    payload = bytearray()
    expected_payload_len = None

    while time.time() < end:
        raw = ser.read(1)
        if not raw:
            continue
        b = raw[0]

        if state == 0:
            if b == UBX_SYNC_1:
                state = 1
            continue
        if state == 1:
            if b == UBX_SYNC_2:
                state = 2
                header.clear()
            else:
                state = 0
            continue
        if state == 2:
            header.append(b)
            if len(header) == 4:
                expected_payload_len = header[2] | (header[3] << 8)
                payload.clear()
                state = 3
            continue
        if state == 3:
            payload.append(b)
            if len(payload) == expected_payload_len:
                state = 4
            continue
        if state == 4:
            ck_a = b
            ck_b_raw = ser.read(1)
            if not ck_b_raw:
                return None
            ck_b = ck_b_raw[0]
            msg = bytes(header) + bytes(payload)
            calc_a, calc_b = ubx_checksum(msg)
            if ck_a == calc_a and ck_b == calc_b:
                return bytes([UBX_SYNC_1, UBX_SYNC_2]) + msg + bytes([ck_a, ck_b])
            state = 0

    return None


def wait_for_ack(ser: serial.Serial, expect_class: int, expect_id: int, timeout_s: float) -> bool:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        pkt = read_ubx_packet(ser, timeout_s=0.25)
        if not pkt:
            continue
        cls = pkt[2]
        mid = pkt[3]
        plen = pkt[4] | (pkt[5] << 8)
        if cls != UBX_CLASS_ACK or plen != 2:
            continue
        acked_class = pkt[6]
        acked_id = pkt[7]
        if acked_class != expect_class or acked_id != expect_id:
            continue
        if mid == UBX_ID_ACK_ACK:
            return True
        if mid == UBX_ID_ACK_NAK:
            return False
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description="Enable/disable u-blox 1PPS TimePulse.")
    parser.add_argument("--port", required=True, help="Serial device, e.g. /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=9600, help="Serial baud (default: 9600)")
    parser.add_argument("--frequency", type=int, default=1, help="TimePulse frequency in Hz (default: 1)")
    parser.add_argument(
        "--duty",
        type=float,
        default=0.5,
        help="Duty cycle as fraction (0..1], default: 0.5",
    )
    parser.add_argument(
        "--disable",
        action="store_true",
        help="Disable TimePulse output instead of enabling it",
    )
    parser.add_argument("--tp-idx", type=int, default=0, help="TimePulse index (0 or 1)")
    parser.add_argument("--ack-timeout", type=float, default=2.0, help="ACK timeout seconds")
    args = parser.parse_args()

    try:
        msg = build_cfg_tp5(
            frequency_hz=args.frequency,
            enabled=not args.disable,
            pulse_ratio_fraction=args.duty,
            tp_idx=args.tp_idx,
        )
        # Raw hex only (no ASCII / repr interpretation of inner bytes).
        print(" ".join(f"0x{b:02X}," for b in msg))
    except ValueError as exc:
        print(f"ERROR: {exc}")
        return 2

    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            ser.write(msg)
            ser.flush()
            ok = wait_for_ack(ser, UBX_CLASS_CFG, UBX_ID_CFG_TP5, timeout_s=args.ack_timeout)
    except serial.SerialException as exc:
        print(f"ERROR: could not open serial port: {exc}")
        return 1

    if not ok:
        print("FAILED: did not receive UBX ACK for CFG-TP5.")
        return 3

    if args.disable:
        print(f"SUCCESS: disabled TimePulse on {args.port}.")
    else:
        print(
            f"SUCCESS: enabled TimePulse on {args.port} at {args.frequency} Hz, "
            f"duty={args.duty:.3f}, tp_idx={args.tp_idx}."
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
