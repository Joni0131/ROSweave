# N10 Lidar Investigation — corrected 2026-12-08

Original report: 2026-12-07. This version keeps the measurements, fixes the
window arithmetic, and adds the UART driver stall found on 2026-12-08.

## TL;DR

- The original "10 s window" was really **~23.3 s**. The loop ran at ~4 Hz
  (three 100 ms `spin_some()` calls plus `delay(100)`), and the status line
  counted 100 callbacks, not seconds.
- Correct rates for that run: **~16.3 kB/s, ~280 pkt/s, ~10 rev/s**, not
  23.8 rev/s / 38 kB/s / 69 kB/s. The N10 spec is 10 Hz; the spinner was not
  a blur.
- The **36% checksum-fail ratio is real** (`2284 / (4042 + 2284) = 36.1%`),
  and that run did receive every byte the device sent. The frames were
  genuinely corrupted. Root cause: **the ESP32 and the N10 supply did not
  share a ground**. With the grounds tied, the same firmware reports zero
  checksum failures (see "The 36% frame corruption" below).
- A later run collapsed to **1.4 kB/s / 16.2 pkt/s / 1303 FIFO overruns**.
  That is a separate firmware/driver bug, not a 1 Hz motor and not new
  corruption. It is explained in "The 1.4 kB/s collapse" below.
- Fixes applied: UART starts on the first timer tick (not in the
  constructor), FIFO-full threshold 120 → 32 bytes, self-healing probe
  read after a ring-buffer-full stall, loop slice 100 ms → 10 ms without the
  extra 100 ms delay, and correct `LaserScan.scan_time`/`time_increment`.
- After those fixes the link is at the full wire rate:
  `16.2 kB/s, 167.6 pkt/s, 9.90 scans/s, fifo_ovf=0 buffer_full=0`,
  `max drain gap 106 ms, max backlog 1654 B`.
- **Final resolution:** the remaining 38% checksum failure was the missing
  common ground. With the ESP ground connected:

  ```
  status (10.00 s): 162632 bytes (16.3 kB/s), 2804 packets (280.4 pkt/s),
                    100 scans (10.00 Hz)
  packets per scan: 28.0 (expected ~28)
  scheduling: max drain gap 109 ms, max backlog 1650 B
  rejects: 0 checksum-fail, 0 resync bytes
  uart errors: fifo_ovf=0 buffer_full=0 frame=0 parity=0 break=0
  ```

  That is a fully healthy N10. The first window's `fifo_ovf=297`,
  `buffer_full=3`, `max drain gap 2333 ms` are the N10 spin-up and first
  drain; they self-heal and do not repeat.

## Setup

- Board: ESP32-S3 dev kit (clone — exact silkscreen still unidentified)
- Lidar: LSLIDAR N10, 5 V / 1.5 A lab supply, common GND with the ESP
- Wiring: lidar TX → ESP GPIO18 (RX), ESP GPIO17 (TX) → lidar RX
- Firmware: branch `feedback-and-standard-messages`, commit "Fix N10 UART
  starvation and scan timing" (2026-12-08)
- Agent: micro-ROS over WiFi UDP, port 9999, jazzy

## Corrected rate arithmetic

The original status window lasted ~23.3 s, not 10 s:

```
380,088 bytes / 16,300 B/s        = 23.32 s
28 packets/rev x 58 B x 10 rev/s = 16,240 B/s
```

That matches the wire rate of the N10 at 10 Hz almost exactly. So:

```
 4,042 valid packets x 58 B        = 234,436 bytes
145,652 resync bytes               = 145,652 bytes
234,436 + 145,652                  = 380,088 bytes  (identity holds)
```

The original report's `(good + checksum-fail) x 58 = 367 kB sent` is not a
second independent total: it counts bytes that are also in the resync total,
so it double-counts failed frames.

Correct rates:

| Quantity | Original report | Corrected |
|---|---|---|
| Window | 10 s | ~23.3 s |
| Byte rate | ~38 kB/s | ~16.3 kB/s |
| Packet rate | ~670 pkt/s | ~271–281 pkt/s |
| Rotation | 23.8 rev/s | ~9.7–10 rev/s |
| Scan publish load | 69 kB/s | ~29 kB/s (10 Hz x 2.9 kB) |
| Checksum fail | 36% | 36% (real) |

The N10 is a 10 Hz device, not a 24 Hz device. Never hardcode the rate; the
firmware publishes on angle wrap, so it follows the device.

## What is already proven

| Fact | Evidence |
|---|---|
| Device + cable are clean | USB-UART adapter capture: clean stream, 100% valid frames, byte-sum checksum 100% |
| Frames that survive are genuine | Boot dump: every angle step a clean multiple of ~12.8°, wraps real, no decoder bug |
| Checksum is a byte sum, not CRC8 | 2824/2824 real frames pass byte sum; CRC8 0x4D passes 12/2824 |
| Device sends 28 packets/rev, 12.8° steps | Boot dump + adapter capture |
| Device spins at ~10 rev/s | 28 x 58 x 10 = 16.24 kB/s, matching the corrected 16.3 kB/s capture |
| Scans reach ROS | slam_toolbox/rviz message filters receive them |

## The 36% frame corruption (RESOLVED: missing common ground)

**Root cause:** the ESP32 was powered from one source and the N10 from the
5 V lab supply, but their grounds were not tied together. The UART signal
had no common reference, so ~0.8% of data bits were sampled wrongly. It was
not the GPIO, the cable, the baud rate, or the decoder.

**Fix:** connect ESP32 GND to the N10/5 V supply GND. After doing so, the
same firmware produced:

```
status (10.00 s): 162632 bytes (16.3 kB/s), 2804 packets (280.4 pkt/s),
                  100 scans (10.00 Hz)
packets per scan: 28.0 (expected ~28)
scheduling: max drain gap 109 ms, max backlog 1650 B
rejects: 0 checksum-fail, 0 resync bytes
uart errors: fifo_ovf=0 buffer_full=0 frame=0 parity=0 break=0
```

### Background / how it was diagnosed

In the ~23.3 s window the ESP read the full 380,088 bytes, yet 36% of the
frames that carried valid magic + length failed the byte sum. That means
roughly 0.8% of received bytes had the wrong value. It is not decoder
behaviour and it is not byte loss in that window.

The same ratio is still present after the stall fix, now with a clean
transport:

```
status (10.10 s): 163163 bytes (16.2 kB/s), 1692 packets (167.6 pkt/s),
                  100 scans (9.90 Hz), ...
packets per scan: 16.9 (expected ~28)
scheduling: max drain gap 106 ms, max backlog 1654 B
rejects: 1037 checksum-fail, 64970 resync bytes
uart errors: fifo_ovf=0 buffer_full=0 frame=0 parity=0 break=0
```

The byte rate is the full 16.2 kB/s and there are no FIFO/buffer errors, so
no bytes are being lost by the receiver. `1037 / (1692 + 1037) = 38%` of
frames fail the byte sum. A random per-byte error probability of ~0.8%
gives `1 - (1 - 0.008)^58 ≈ 37%` frame failure, which matches: this is
low-level signal corruption, not packet loss.

The boot `packets per scan` gap (e.g. 327→340→6 then a 26° jump) is mostly
the decoder burning bytes while resynchronising after a failed checksum.
Each failure discards up to 57 bytes, so one bad byte destroys the frame
and eats into the next one. That is why `resync bytes` is 40% of the
stream even though the wire rate is healthy.

### Order to check signal integrity (learned the hard way)

1. **Common ground first.** ESP32 GND ↔ N10/5 V supply GND, short and
   thick. A USB-UART adapter capture can look perfect while the ESP32 sees
   corrupted bits if only the adapter shares ground with the lidar. This
   was the actual cause here.
2. **Move the lidar RX wire to another free GPIO** (e.g. GPIO8 or GPIO9)
   only if the ground is already good. A loaded/damaged GPIO18 would show
   the same checksum failures.
3. **Scope the RX line** relative to ESP GND: amplitude, edge shape,
   ringing. Reduced amplitude or slow edges point at a loaded pin, a long
   cable, or a missing reference.
4. **Cable routing / supply noise.** Keep the lidar TX line away from motor
   power and check the 5 V rail for ripple under load.

The boot `rx(GPIO18)=0` samples were a red herring: the line toggles while
streaming, so a single sample can catch a low bit. After the ground fix the
same pin reads `rx=1` and produces zero rejects.

## The 1.4 kB/s collapse (fixed 2026-12-08)

Confirmed fixed by the next boot:

```
status (10.10 s): 163163 bytes (16.2 kB/s), 1692 packets (167.6 pkt/s),
                  100 scans (9.90 Hz), ...
scheduling: max drain gap 106 ms, max backlog 1654 B
uart errors: fifo_ovf=0 buffer_full=0 frame=0 parity=0 break=0
```

The first window still shows `max drain gap 1368 ms` (the N10 spin-up /
first-callback gap), but `max backlog` stayed at 1.6 kB with only 40 FIFO
overruns and 2 buffer-full events, all self-healed. Once streaming, the
transport is clean.

Original log:

```
status (11.39 s): 16500 bytes (1.4 kB/s), 184 packets (16.2 pkt/s),
                  10 scans (0.88 Hz), ...
rejects: 90 checksum-fail, 5771 resync bytes
uart errors: fifo_ovf=1303 buffer_full=1 frame=0 parity=0 break=0
```

`frame=parity=break=0` rules out baud/signal damage. The byte total is the
smoking gun:

```
device sends (11.39 s x 16.3 kB/s)      ~185.7 kB
received                                    16.5 kB
missing                                    169.2 kB
1303 FIFO overruns x ~128 B/FIFO         ~166.8 kB
```

`1303 x 128` accounts for essentially all of the missing data. The device
was still spinning at 10 Hz; the ESP was losing whole hardware FIFOs.

### Why the driver got stuck

ESP-IDF's UART driver (Arduino-ESP32 2.0.11) does this when its RX ring
buffer fills:

1. It stores the current FIFO contents in a one-block stash and sets
   `rx_buffer_full_flg = true`.
2. It **disables the RX FIFO-full/timeout interrupts**.
3. From then on, new bytes fill the hardware FIFO and overflow; the overflow
   ISR simply **resets the FIFO**, so every overrun discards ~120–128 bytes.
4. The stash is retried only by `uart_check_buf_full()`, which Arduino's
   `read()` path calls when the ring buffer comes up empty.

The old `drainUart()` read exactly `available()` bytes and stopped.
`available()` does **not** include the stash. So after the ring buffer
filled, the stash was never retried, `available()` stayed 0, and the driver
stayed stalled for the rest of the run. The ring buffer had filled during
boot because `begin()` ran in the constructor and `setup()` then spent more
than a second (Wi-Fi/agent setup + `delay(1000)`) before the first drain.
16 kB / 16.3 kB/s = 0.98 s, so one second is enough.

This is also why the earlier "8 kB vs 16 kB made no difference" observation
was misleading: the failure is a one-shot full-buffer stall, so changing
the buffer size only changes when it happens.

### Fixes applied

- **Start the UART on the first timer callback**, not in the constructor,
  and drain immediately. Nothing accumulates during setup.
- **Probe read when `available() == 0`**: one 1-byte `read()` lets the
  driver run `uart_check_buf_full()` and recover its stash. A future long
  stall self-heals instead of killing the stream until reboot.
- **Lower the RX FIFO-full threshold to 32 bytes** after `begin()`. The
  Arduino core forces 120 bytes for any baud > 57600, leaving only 8 bytes
  (0.35 ms at 230400) before overflow; 32 bytes gives ~4.2 ms of headroom
  for Wi-Fi/flash interrupt latency.
- **Loop slice 100 ms → 10 ms** and remove the extra `delay(spintime_ms)`.
  The old loop was three blocking `spin_some(100 ms)` calls plus a 100 ms
  delay, i.e. up to ~400 ms per cycle and ~2.5–4 Hz UART draining.
- `RCL_RET_TIMEOUT` is no longer logged as an error (it is the normal
  "nothing ready" result).
- `LaserScan.scan_time` now reports the measured revolution period in
  seconds and `time_increment` is `scan_time / bins`; previously
  `time_increment` was (wrongly) the angular increment in radians.

Expected healthy status after flashing:

```
~16.3 kB/s, ~280 pkt/s, ~9–10 scans/s,
packets per scan ~28,
fifo_ovf=0 buffer_full=0 frame=0 parity=0 break=0
```

## Downstream issue 1: `rcl_publish failed (rc=1)` / `errno 12`

- `rc=1` is `RCL_RET_ERROR`; the transport log shows
  `WiFiUdp.cpp endPacket(): could not send data: 12` (`ENOMEM`).
- The corrected publish load is ~10 scans/s x ~2.9 kB ≈ **29 kB/s**, not
  69 kB/s. That is not enough to explain the failures by bandwidth alone.
- Check, in this order: agent reachable at the configured IP/port, Wi-Fi RSSI
  and reconnect state, free heap (`ENOMEM` can be lwIP pbuf exhaustion), and
  Wi-Fi power save (`esp_wifi_set_ps(WIFI_PS_NONE)`).
- If a smaller scan still fails at the same rate, it is the transport/agent,
  not the scan size.

## Downstream issue 2: TF drops (`Extrapolation Error` / `queue is full`)

Two different host-side symptoms have been seen, both meaning the same
thing: rviz2/slam_toolbox cannot transform `laser_link` at the scan stamp.

- `Extrapolation Error`: `/scan` requested at `1796729630.16` but the
  earliest TF data is `1796729664.11` — the scan stamp is ~34 s older than
  the host TF buffer.
- `Message Filter dropping message ... discarding message because the
  queue is full`: the transform is missing entirely, so messages wait in
  the filter queue until it overflows.

Important: **the firmware only sets `header.frame_id = laser_link`; it does
not publish `/tf` or `/tf_static`.** The host must provide the chain:

```
map -> odom -> base_link -> laser_link
```

- `base_link -> laser_link`: `robot_state_publisher` (URDF) or a static
  transform.
- `odom -> base_link`: wheel odometry, or a static transform for a bench
  test. The firmware provides no odometry (`docs/README.md`).
- `map -> odom`: published by slam_toolbox once it can process scans.

Diagnose:

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo base_link laser_link
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map laser_link
ros2 topic echo /scan --field header.frame_id --once
ros2 topic delay /scan
```

For a quick display sanity check, set rviz2 **Fixed Frame** to
`laser_link`. That bypasses TF and proves the scan itself is good. For a
stationary bench test, add:

```bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link laser_link
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 odom base_link
```

Remove the static `odom -> base_link` once real odometry exists.

The timestamp also matters: the stamp comes from `rmw_uros_epoch_nanos()`
(set by `rmw_uros_sync_session()` once in the `MicroRosPublishers`
constructor). A 34 s lag means the host clock jumped after that sync or the
ESP's offset is stale. tf2 keeps only ~10 s of history, so the scan cannot
be extrapolated. Fix by re-running `rmw_uros_sync_session()` periodically
or when the host clock changes; verify with
`ros2 topic echo /scan --field header.stamp` against `date +%s`.

## Downstream issue 3: scan mirrored left/right in RViz (fixed 2026-12-08)

Symptom: front and rear line up with the car, but obstacles on the car's left
appear on the right in RViz (and vice versa). A pure mirror like this cannot be
a mount pose error - a yaw offset would swap front and rear as well.

Cause: the N10 reports its sweep angle **clockwise** (the vendor point cloud
uses `y = -range*sin(angle)`), while `sensor_msgs/LaserScan` defines +angle to
the **left** (counter-clockwise). The firmware's `ScanAccumulator::binFor()`
was indexing bins directly with the device angle, so a point on the right
(device +90 deg) was published at ROS +90 deg (left). The vendor ROS driver
avoids this by indexing with `360 - degree`.

Fix: `binFor()` now mirrors the device angle through `360 - angle` before
binning. Device 0 deg stays at bin 0 (forward), device 90 deg (right) maps to
-90 deg, and device 180 deg stays at the rear. No firmware config or URDF
change is needed; reflash and the RViz scan should match the room. The mirror
is already covered by `test/test_n10_parser/test_n10_parser.cpp`.

## Diagnostic cheat-sheet (already in firmware)

- Boot: `[N10Lidar] boot pkt N: start=.. end=.. points=..` (first 40 frames —
  angle step and packets-per-rev at a glance)
- Every ~10 s of wall clock: `status (N s): bytes, packets, scans,
  publish errors` + `packets per scan` (≈28 healthy, ≈18 = ~36% loss) +
  `rejects: N checksum-fail, M resync bytes` +
  `uart errors: fifo_ovf / buffer_full / frame / parity / break`
- `[N10Lidar] first bytes:` hex dump (valid stream starts `A5 5A 3A`)
- Loopback self-test: `#define N10_TX_SELFTEST 1` in
  `lib/RangeSensor/src/N10Lidar.cpp` + jumper TX↔RX (lidar unplugged)
- Host tooling: `tools/n10_offline_test.py <capture>` (byte-sum + rev
  checks), `--selftest` for the synthetic fixture

## Fixed during this investigation (commit refs)

- `a745400` setRxBufferSize before begin() (was silently ignored → 256 B
  buffer → total loss at 230400)
- `a4cb083` per-window status counters + first-bytes hex dump
- `43610c2` TX/RX role inference from pin names + wiring log line
- `2214557` real rcl rc printing; 16 kB RX buffer
- `aa094bc` boot packet dump + packets-per-scan metric
- `5037182` decoder rejection counters (checksum-fail vs resync bytes)
- `b57f1b6` MODE_PIN 15 → 5 (precautionary; UART1 is 17/18, no conflict)
- this commit: wall-clock status window, UART error counters, deferred UART
  start, FIFO threshold, stall recovery, loop-speed and LaserScan time fixes
- this commit: mirror the N10's clockwise device angles into the
  counter-clockwise LaserScan convention (left/right swap in RViz)
