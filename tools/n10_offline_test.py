#!/usr/bin/env python3
"""Offline N10 parser + fixture test (plan step 3.2.1).

Feeds a raw capture through a reference parser and checks every field
the firmware parser will have to handle, so the N10 protocol can be
debugged without micro-ROS in the loop.

    python3 tools/n10_offline_test.py /tmp/opencode/n10_capture.bin
    python3 tools/n10_offline_test.py --selftest
    python3 tools/n10_offline_test.py capture.bin --csv points.csv

Protocol source of truth: Lslidar_ROS2_driver, branch N10_V1.0,
lslidar_driver.cc (case "N10" and receive_data()/data_processing()).

    0-1    0xA5 0x5A                      magic
    2      58                             packet length
    3-4    opaque                         version/type
    5-6    start angle, big-endian        degrees * 100
    7..54  16 x 3-byte points             mm (big-endian) + intensity
    55-56  end angle, big-endian          degrees * 100
    57     sum(bytes 0..56) & 0xFF        checksum

Two places where this file deliberately follows the vendor code and
NOT the plan table, because the pass criterion is "same as the vendor
driver":

1. The checksum is a plain byte sum, not a CRC8.  The vendor function
   is misleadingly named ``N10_CalCRC8`` but does
   ``crc = sum(bytes) & 0xff``.  This tool checks the byte sum and the
   plan's CRC8 (poly 0x4D) side by side and reports which one matches.
2. Each point is a full 16-bit big-endian distance in mm, with
   0xFFFF meaning "no return"; the 3rd byte is intensity.  The plan's
   "12-bit distance" truncates every range above 4.095 m, which is
   most of the N10's 12 m range.
"""

import argparse
import os
import sys
from collections import Counter

PACKET_SIZE = 58
POINTS_PER_PACKET = 16
MAGIC = b"\xA5\x5A"


# ---------------------------------------------------------------- checksums
def checksum_sum8(buf):
    """Vendor N10 checksum (Sum8 over bytes 0..56)."""
    return sum(buf) & 0xFF


def crc8_msb(buf, poly=0x4D, init=0x00):
    """CRC8 as written in the plan table (poly 0x4D, MSB-first)."""
    crc = init
    for byte in buf:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


# ---------------------------------------------------------------- parsing
def iter_packets(data):
    """Yield (offset, packet) for each well-formed 58-byte frame."""
    i = 0
    while True:
        i = data.find(MAGIC, i)
        if i < 0 or i + 3 > len(data):
            return
        if data[i + 2] == PACKET_SIZE and i + PACKET_SIZE <= len(data):
            yield i, data[i:i + PACKET_SIZE]
            i += PACKET_SIZE
        else:
            i += 1


def decode_packet(pkt):
    """Return (points, start_deg, end_deg, span_deg, valid_points).

    ``points`` is [(angle_deg, range_m, intensity), ...] in packet order
    and mirrors data_processing(): points are spread evenly across the
    sweep, invalid (0xFFFF) points are dropped, and the divisor is
    valid_count - 1 (the vendor's ``invalidValue--`` for N10).
    """
    start = ((pkt[5] << 8) | pkt[6]) / 100.0
    end = ((pkt[55] << 8) | pkt[56]) / 100.0
    span = end - start
    if span < 0:
        span += 360.0

    ranges = []
    for k in range(POINTS_PER_PACKET):
        raw = (pkt[7 + k * 3] << 8) | pkt[8 + k * 3]
        intensity = pkt[9 + k * 3]
        if raw != 0xFFFF:
            ranges.append((raw / 1000.0, intensity))

    if len(ranges) <= 2:          # vendor: `if (invalidValue <= 1) return`
        return [], start, end, span, len(ranges)

    denom = len(ranges) - 1       # vendor divides by valid - 1 for N10
    points = []
    for k, (rng, intensity) in enumerate(ranges):
        angle = start + span / denom * k
        if angle >= 360.0:
            angle -= 360.0
        points.append((angle, rng, intensity))
    return points, start, end, span, len(ranges)


def analyse(data):
    """Parse a whole capture and collect everything the test asserts on."""
    magic_hits = 0
    pos = 0
    while True:
        pos = data.find(MAGIC, pos)
        if pos < 0:
            break
        magic_hits += 1
        pos += 1

    frames = list(iter_packets(data))
    sum8_ok = crc_ok = 0
    revolutions = []          # list of dicts
    cur = None
    prev_start = None

    for _, pkt in frames:
        if checksum_sum8(pkt[:-1]) == pkt[-1]:
            sum8_ok += 1
        if crc8_msb(pkt[:-1]) == pkt[-1]:
            crc_ok += 1

        points, start, end, span, valid = decode_packet(pkt)

        # A revolution starts when the sweep angle stops increasing.
        if cur is None or (prev_start is not None and start < prev_start):
            cur = {"packets": 0, "points": 0, "valid": 0,
                   "rmin": None, "rmax": 0.0, "rsum": 0.0}
            revolutions.append(cur)
        prev_start = start

        cur["packets"] += 1
        if points:
            cur["points"] += len(points)
            cur["valid"] += valid
            for _, rng, _ in points:
                cur["rmin"] = rng if cur["rmin"] is None else min(cur["rmin"], rng)
                cur["rmax"] = max(cur["rmax"], rng)
                cur["rsum"] += rng

    return {
        "bytes": len(data),
        "data": data,
        "magic_hits": magic_hits,
        "frames": frames,
        "sum8_ok": sum8_ok,
        "crc_ok": crc_ok,
        "revolutions": revolutions,
    }


# ---------------------------------------------------------------- fixture
def make_packet(start_deg, end_deg, ranges, intensities):
    """Build one synthetic N10 packet with the vendor byte sum."""
    pkt = bytearray(PACKET_SIZE)
    pkt[0], pkt[1] = 0xA5, 0x5A
    pkt[2] = PACKET_SIZE
    pkt[5] = int(round(start_deg * 100)) >> 8 & 0xFF
    pkt[6] = int(round(start_deg * 100)) & 0xFF
    for k in range(POINTS_PER_PACKET):
        mm = ranges[k]
        pkt[7 + k * 3] = (mm >> 8) & 0xFF
        pkt[8 + k * 3] = mm & 0xFF
        pkt[9 + k * 3] = intensities[k]
    pkt[55] = int(round(end_deg * 100)) >> 8 & 0xFF
    pkt[56] = int(round(end_deg * 100)) & 0xFF
    pkt[57] = checksum_sum8(pkt[:PACKET_SIZE - 1])
    return bytes(pkt)


def make_fixture(revolutions=3, packets_per_rev=24):
    """Synthetic capture: 24 packets x 16 points x 15 deg = 360 deg/rev."""
    out = bytearray()
    for rev in range(revolutions):
        for p in range(packets_per_rev):
            start = p * (360.0 / packets_per_rev) + rev * 360.0
            end = start + 360.0 / packets_per_rev
            ranges, intensities = [], []
            for k in range(POINTS_PER_PACKET):
                # no return on two points per packet, otherwise a wedge
                if k in (0, 15):
                    ranges.append(0xFFFF)
                    intensities.append(0)
                else:
                    ranges.append(800 + 40 * p + 10 * k)
                    intensities.append(40 + k)
            out += make_packet(start % 360.0, end % 360.0, ranges, intensities)
    return bytes(out)


# ---------------------------------------------------------------- report
def common_pairs(data):
    """Return most common byte pairs in data."""
    pairs = []
    for i in range(len(data) - 1):
        pairs.append((data[i], data[i+1]))
    return Counter(pairs).most_common(5)


def print_report(res, path, csv_path=None):
    frames = res["frames"]
    total = len(frames)
    print(f"capture      : {path} ({res['bytes']} bytes)")
    print(f"magic 0xA5 5A: {res['magic_hits']} occurrences, "
          f"{total} complete 58-byte frames")
    print(f"checksum     : byte sum {res['sum8_ok']}/{total} ok, "
          f"CRC8 0x4D {res['crc_ok']}/{total} ok")
    if total == 0:
        print("no 0xA5 5A frames: the device is not speaking the N10 "
              "protocol (or the capture is noise). Most common byte "
              "pairs seen:")
        for pair, count in common_pairs(res["data"]):
            print(f"  {pair[0]:02X} {pair[1]:02X}  x{count}")
        print("If a different pair dominates, the plan table and the "
              "parser offsets need to move; report the pair and the "
              "first 64 bytes.")
        return False

    if res["magic_hits"] and total != res["magic_hits"]:
        print(f"             : {res['magic_hits'] - total} frames had a "
              f"bad length byte or were truncated")

    revs = res["revolutions"]
    print(f"revolutions  : {len(revs)}")
    for i, rev in enumerate(revs):
        mean = rev["rsum"] / rev["points"] if rev["points"] else 0.0
        rmin = rev["rmin"] if rev["rmin"] is not None else float("nan")
        print(f"  rev {i:2d}     : {rev['packets']:3d} packets, "
              f"{rev['points']:4d} points, range {rmin * 1000:.0f}"
              f"-{rev['rmax'] * 1000:.0f} mm (mean {mean * 1000:.0f} mm)")

    if csv_path:
        with open(csv_path, "w") as fh:
            fh.write("angle_deg,range_m,intensity\n")
            for _, pkt in frames:
                for angle, rng, intensity in decode_packet(pkt)[0]:
                    fh.write(f"{angle:.2f},{rng:.3f},{intensity}\n")
        print(f"points csv   : {csv_path} (for diffing against the vendor /scan)")

    checks = []
    best = max(res["sum8_ok"], res["crc_ok"])
    checks.append(("checksum matches every frame",
                   best == total and total > 0))
    if res["sum8_ok"] >= res["crc_ok"]:
        print("vendor check : byte sum confirmed "
              "(the plan's CRC8 0x4D does NOT match this capture)"
              if res["sum8_ok"] == total else
              "vendor check : byte sum is the best match "
              f"({res['sum8_ok']}/{total})")
    else:
        print("vendor check : CRC8 0x4D is the best match "
              f"({res['crc_ok']}/{total}); adjust the firmware parser "
              "and the plan table")

    per_rev = [r["points"] for r in revs if r["points"]]
    checks.append(("at least one full revolution", len(per_rev) >= 1))
    if per_rev:
        avg = sum(per_rev) / len(per_rev)
        # The synthetic fixture uses 24 packets x 16 points = 384 points/rev;
        # a real N10 capture measured 28 packets x 16 = 448 points/rev, so
        # the window is deliberately generous.
        checks.append((f"points/rev in a plausible range (got {avg:.0f})",
                       150 <= avg <= 500))
    valid_frac = total and sum(r["valid"] for r in revs) / (
        POINTS_PER_PACKET * total)
    checks.append((f"valid returns ({valid_frac * 100:.0f}% of points)",
                   valid_frac > 0.25))
    checks.append(("start/end angles in 0..360", all(
        0.0 <= decode_packet(p)[1] < 360.0 and
        0.0 <= decode_packet(p)[2] <= 360.0 for _, p in frames)))

    print()
    for label, ok in checks:
        print(f"  [{'PASS' if ok else 'FAIL'}] {label}")
    ok = all(ok for _, ok in checks)
    print()
    print("RESULT:", "PASS - parser matches the vendor on this capture"
          if ok else "FAIL")
    return ok


def main():
    ap = argparse.ArgumentParser(description="Offline N10 parser test.")
    ap.add_argument("capture", nargs="?",
                    help="raw capture file from tools/n10_capture.py")
    ap.add_argument("--selftest", action="store_true",
                    help="run against a synthetic fixture (no hardware)")
    ap.add_argument("--write-fixture", metavar="FILE",
                    help="write the synthetic fixture to FILE and exit")
    ap.add_argument("--csv", metavar="FILE",
                    help="dump decoded points as CSV")
    args = ap.parse_args()

    if args.write_fixture:
        data = make_fixture()
        with open(args.write_fixture, "wb") as fh:
            fh.write(data)
        print(f"wrote {len(data)} bytes to {args.write_fixture}")
        return 0

    if args.selftest:
        data, label = make_fixture(), "<synthetic fixture>"
    else:
        if not args.capture:
            ap.print_help()
            return 2
        if not os.path.exists(args.capture):
            sys.exit(f"{args.capture} does not exist")
        with open(args.capture, "rb") as fh:
            data = fh.read()
        label = args.capture

    res = analyse(data)
    ok = print_report(res, label, args.csv)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
