#!/usr/bin/env python3
"""Capture raw N10 lidar bytes from a USB-serial adapter.

Plan step 3.2.1 (docs/PLAN_2026-12-07.md): grab a few seconds of raw
bytes so the parser can be proven offline before it is ported to the
ESP32.  The lidar must be powered and spinning; nothing else may hold
the serial port.

    python3 tools/n10_capture.py                          # auto-detect
    python3 tools/n10_capture.py -p /dev/ttyACM0 -s 10 \
        -o /tmp/opencode/n10_capture.bin

Expected size: 58-byte packets x 16 points, ~360 points / 10 Hz rev
=> ~225 packets/s => ~13 kB/s.  A 10 s capture is therefore ~130 kB.
A capture that is much smaller (or empty) means: no power, TX/RX
swapped, wrong port, or the lidar is not spinning.
"""

import argparse
import glob
import os
import sys
import time

BAUD = 230400


def find_port():
    """Prefer a stable /dev/serial/by-id link, then the usual names."""
    for pattern in ("/dev/serial/by-id/*", "/dev/ttyUSB*", "/dev/ttyACM*"):
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return None


def main():
    ap = argparse.ArgumentParser(description="Capture raw N10 lidar bytes.")
    ap.add_argument("-p", "--port", help="serial device (default: auto-detect)")
    ap.add_argument("-s", "--seconds", type=float, default=10.0,
                    help="capture duration in seconds (default: 10)")
    ap.add_argument("-o", "--out", default="/tmp/opencode/n10_capture.bin",
                    help="output file (default: /tmp/opencode/n10_capture.bin)")
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        sys.exit("pyserial is missing. Use the shell fallback instead:\n"
                 "  stty -F <port> 230400 raw -echo -crtscts\n"
                 "  timeout 10 cat <port> > /tmp/opencode/n10_capture.bin")

    port = args.port or find_port()
    if not port:
        sys.exit("no serial device found; plug the adapter in or pass --port")
    if not os.path.exists(port):
        sys.exit(f"{port} does not exist (check ls -l /dev/serial/by-id/)")

    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)

    try:
        ser = serial.Serial(port, BAUD, timeout=0.5)
    except serial.SerialException as exc:
        sys.exit(f"cannot open {port}: {exc}\n"
                 "is another process (container, ros2 driver) holding it?")

    total = 0
    deadline = time.monotonic() + args.seconds
    print(f"capturing {port} @ {BAUD} bps for {args.seconds:g} s -> {out}")
    with ser, open(out, "wb") as fh:
        ser.reset_input_buffer()
        while time.monotonic() < deadline:
            chunk = ser.read(4096)
            if chunk:
                fh.write(chunk)
                total += len(chunk)

    rate = total / args.seconds if args.seconds else 0
    print(f"{total} bytes ({rate:.0f} B/s, expected ~13000 B/s)")
    if total == 0:
        sys.exit("no bytes received: check 5 V power, TX/RX wiring, baud 230400, "
                 "and that the lidar head is spinning")
    if total < 2000:
        print("WARNING: very few bytes; the link is unstable or the baud is wrong")
    print("next: python3 tools/n10_offline_test.py " + out)


if __name__ == "__main__":
    main()
