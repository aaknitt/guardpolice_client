#!/usr/bin/env python3
"""
Minimal PlutoSDR IQ smoke test.

Purpose:
- Connect to Pluto via libiio/pyadi-iio
- Configure RX basics (frequency, sample rate, bandwidth, gain mode)
- Read a few buffers and print simple stats
"""

import argparse
import sys
import time

import adi
import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="PlutoSDR IQ smoke test")
    parser.add_argument(
        "--uri",
        default="ip:pluto.local",
        help="IIO URI, e.g. ip:192.168.2.1 or usb:1.24.5",
    )
    parser.add_argument(
        "--freq",
        type=float,
        default=915e6,
        help="RX LO Hz (stock Pluto typically supports ~325 MHz to 3.8 GHz)",
    )
    parser.add_argument("--rate", type=float, default=2e6, help="Sample rate sps")
    parser.add_argument("--bw", type=float, default=1.5e6, help="RF bandwidth Hz")
    parser.add_argument(
        "--samples",
        type=int,
        default=262144,
        help="Samples per RX buffer read",
    )
    parser.add_argument(
        "--buffers",
        type=int,
        default=5,
        help="Number of buffers to capture",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    print(f"Connecting to Pluto at {args.uri} ...")

    try:
        sdr = adi.Pluto(uri=args.uri)
    except Exception as exc:  # pragma: no cover
        print(f"ERROR: Could not connect to Pluto: {exc}")
        return 1

    # Basic RX configuration for smoke testing.
    try:
        sdr.sample_rate = int(args.rate)
        sdr.rx_lo = int(args.freq)
        sdr.rx_rf_bandwidth = int(args.bw)
        sdr.rx_buffer_size = int(args.samples)
        sdr.gain_control_mode_chan0 = "slow_attack"
    except OSError as exc:
        print(f"ERROR: Device rejected one of the RX settings: {exc}")
        print("Hint: stock Pluto LO range is usually about 325 MHz to 3.8 GHz.")
        print("Try: --freq 915e6")
        return 3

    print("Configured:")
    print(f"  sample_rate: {sdr.sample_rate}")
    print(f"  rx_lo:       {sdr.rx_lo}")
    print(f"  rx_bw:       {sdr.rx_rf_bandwidth}")
    print(f"  buffer_size: {sdr.rx_buffer_size}")
    print(f"  gain_mode:   {sdr.gain_control_mode_chan0}")
    print()

    # Flush stale buffers after reconfiguration.
    for _ in range(3):
        _ = sdr.rx()

    print(f"Capturing {args.buffers} buffer(s)...")
    for idx in range(args.buffers):
        t0 = time.time()
        iq = sdr.rx()
        dt_ms = (time.time() - t0) * 1000.0

        if not isinstance(iq, np.ndarray):
            print(f"[{idx}] ERROR: Unexpected RX type: {type(iq)}")
            return 2

        rms = float(np.sqrt(np.mean(np.abs(iq) ** 2)))
        peak = float(np.max(np.abs(iq)))
        mean_i = float(np.mean(np.real(iq)))
        mean_q = float(np.mean(np.imag(iq)))

        print(
            f"[{idx}] n={iq.size} read_ms={dt_ms:.2f} "
            f"rms={rms:.2f} peak={peak:.2f} meanI={mean_i:.2f} meanQ={mean_q:.2f}"
        )

    print("\nSuccess: IQ samples are streaming from Pluto.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
