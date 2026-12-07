# ROSWeave firmware-side changes for interface compatibility

Companion to
[`ROSWeave_Interface/docs/README.md`](../../ROSWeave_Interface/docs/README.md).
That file is the full plan; this one lists only the changes that belong in
this repository.

Date: 2026-11-30 (updated 2026-12-02: N10 runs on ESP32)
Branch: `feedback-and-standard-messages` (HEAD `17a81d7`)

## Goal

Make the firmware's ROS interface stable and configurable enough that
`ROSWeave_Interface` can drive the robot with the same Nav2/RViz stack used in
simulation, regardless of whether the final motors are servos, DC, BLDC, or
steppers.

## Current hardware baseline (2026-11-30)

- **Drive:** one `SG90_360` continuous-rotation servo on the rear axle, open
  loop (no encoder).
- **Steering:** one front servo (type still open; assume `SG90_180` semantics
  until confirmed), mechanical Ackermann linkage.
- **Scanner:** LSLIDAR N10 over UART on the ESP32 (target). The firmware
  parses the N10 stream and publishes `sensor_msgs/LaserScan`. The host-side
  ROS 2 driver remains the fallback and early bring-up path.
- **Power/data:** tethered cable; battery management deferred. The N10 needs
  5 V / 1 W, which is a separate rail concern from the ESP32 USB supply.
- **Not yet present:** GPS, encoders. The IMU (MPU-9250 / GY-9250 over I2C)
  is implemented; see the IMU note under "Firmware core" below.
- **Entity budget:** the baseline (2 servos + N10) uses 3 publishers + 2
  subscribers, well within `MAX_PUBLISHER 7` / `MAX_SUBSCRIBER 5`. The IMU
  adds one publisher (`<name>_info`, `sensor_msgs/Imu`) plus one more when
  the magnetometer is enabled (`<name>_mag`, `sensor_msgs/MagneticField`).

## 1. Config schema

Add to the saved configuration:

```json
"robot": {
  "name": "simple_pickup",
  "urdf_file": "robot.urdf",
  "kinematics": "ackermann",
  "geometry": { "wheelbase": 0.26, "track": 0.145,
                "wheel_radius": 0.03, "max_steer": 0.65 },
  "frames": { "odom": "odom", "base": "base_footprint",
              "base_link": "base_link", "map": "map" }
}
```

Add per component. Current baseline (one steer + one drive):

```json
{ "role": "steer", "accepts": ["steer_angle"],
  "provides": ["joint_state"],
  "config": { "jointName": "front_left_steer_joint", "type": "SG90_180" },
  "pose": { "xyz": [0.13, 0.07, 0.03], "rpy": [0, 0, 0] } },

{ "role": "drive", "accepts": ["wheel_velocity"],
  "provides": ["joint_state"],
  "config": { "jointName": "rear_left_wheel_joint", "type": "SG90_360",
              "maxSpeed": 20.0 },
  "pose": { "xyz": [-0.13, 0.0, 0.03], "rpy": [0, 0, 0] } },

{ "type": "N10", "role": "scan", "provides": ["scan"],
  "config": { "baud": 230400, "txPin": 17, "rxPin": 18,
              "frameId": "laser_link", "topic": "/scan",
              "angleMin": -3.14159, "angleMax": 3.14159,
              "rangeMin": 0.02, "rangeMax": 12.0, "bins": 720 },
  "pose": { "xyz": [0.0, 0.0, 0.10], "rpy": [0, 0, 0] } }
```

When the car gets two steering or two drive servos, use `steer_left` /
`steer_right` / `drive_left` / `drive_right`.

`config.robot` is already preserved by `data/app.js`; it needs a schema, UI,
and a firmware consumer. Default missing fields so old configs keep working.

## 2. Validation (before Wi-Fi and ROS entities)

- Role coverage matches `robot.kinematics`.
- Every `jointName`/`frameId` resolves against the robot model.
- Entity budget fits `MAX_PUBLISHER` / `MAX_SUBSCRIBER`.
- Servo type is supported. `SG90_180` and `SG90_360` exist today; add a
  configurable angle range if the front servo turns out to be 270 degrees.
- HC-SR04 trigger and echo pins are distinct and valid.
- N10: UART pins are free, baud is 230400, `frameId` is `laser_link`, and the
  scan limits/bins fit the transport budget.
- `wifi.port` matches the agent port (interface default `9999`).
- Component names are unique and ROS-safe.

## 3. Web UI (`data/`)

- Upload/edit the robot model (URDF/xacro or structured description) and save
  it with the config.
- Add fields for `robot.kinematics`, `geometry`, `frames`, and per-component
  `role`/`pose`.
- Keep the current Servo component as the baseline. Add IMU, GPS, and other
  motor types only when implemented; hide or mark unimplemented types.
- Keep `config.robot` on save and read.
- Show validation errors before `/api/save-config`.

## 4. Firmware core

- Baseline: Servo already covers the single steer + single drive. Make sure
  `maxSpeed` is configurable and used for the drive servo clamp.
- Add one capability/role registry shared by UI, validation, and factories.
- Add IMU, GPS, and other motor-driver factories later, next to Servo and
  HC-SR04.
- Add the LSLIDAR N10 as a firmware component (target) that owns the UART,
  parses the 58-byte packets (`0xA5 0x5A`, start/end angle in degrees x 100,
  16 x 3-byte distance blocks in mm, checksum = byte sum over bytes 0..56;
  the vendor's CRC8 poly `0x4D` was checked against a real capture and does
  not match - the byte sum passed 2824/2824 packets while CRC8 passed only
  12/2824), assembles a full revolution, and publishes
  `sensor_msgs/LaserScan` with `frame_id: laser_link`. Run it in its own task
  (or non-blocking poll) so `spin()`/`delay(SPINTIME_MS)` is not blocked.
- N10 parsing load: 230400 bps is ~23 kB/s, about one 58-byte packet every
  2.5 ms. Use a UART ring buffer and parse incrementally; do not block the
  micro-ROS spin loop. Pin the parser task to the other core if latency
  becomes a problem.
- Add a rotation-speed setting (6/8/10/12 Hz) via the N10 command frame; do
  not hardcode 10 Hz.
- N10 transport: a full scan is ~2.9 KB (720 bins) versus the 512 B micro-ROS
  transport MTU, which looked risky - but the prebuilt jazzy libmicroros
  supports fragmented publishing (`uxr_prepare_output_stream_fragmented`,
  `rmw_uros_set_continous_serialization_callbacks` are present in
  `libmicroros.a`), so a scan spanning several 512-byte packets is fine. The
  firmware keeps the 360-bin default (~1.4 KB) with a max of 720. Verify
  explicitly with `ros2 topic echo /scan` on real hardware.
- N10 power: 5 V / 1 W. Use a separate regulator or powered hub; USB current
  limits and motor noise on the 5 V rail are the main hardware risks.
- Stay within the entity budget when sensors are added:
  - one `sensor_msgs/JointState` for all joints instead of one per servo;
  - optionally one aggregated range/scan message instead of one `Range`
    publisher per sonar.
- IMU: `sensor_msgs/Imu` with real covariances. DONE: the MPU-9250 / GY-9250
  component (`lib/IMU`) publishes `sensor_msgs/Imu` on `<name>_info` with
  diagonal covariances from the PS-MPU-9250A-01 noise densities (gyro
  0.01 deg/s/√Hz, accel 300 µg/√Hz) times the DLPF bandwidth, and
  `sensor_msgs/MagneticField` on `<name>_mag` when the AK8963 is enabled
  (read through the MPU's internal I2C master, ASA sensitivity bytes from
  fuse ROM applied). I2C only (the SPI path is not implemented); the web UI
  no longer offers an SPI toggle. `orientation_covariance[0] = -1` marks
  the orientation as unestimated. Scaling math is unit-tested on the host
  (`test/test_mpu9250_scaling`).
- GPS: `sensor_msgs/NavSatFix` with a valid timestamp.
- Motor drivers with encoders: publish `JointState`/`Odometry`; without
  encoders, document open-loop behaviour.
- Only change `MAX_PUBLISHER`/`MAX_SUBSCRIBER`/`MAX_SERVICES` after checking
  the prebuilt micro-ROS limits and ESP32-S3 RAM/flash. `MAX_SERVICES` is
  already capped by the prebuilt library.
- Keep `rmw_uros_sync_session` (already in `MicroRosPublishers`) and use it
  for IMU/GPS stamps.

## 5. Storage and HTTP API

- Store `robot.urdf` (and a backup) in SPIFFS next to
  `config.json`/`config.bak`.
- `POST /api/save-config` persists the `robot` block.
- Add `POST /api/upload-robot` and `GET /robot.urdf` for config-mode fetch by
  the interface.
- Enforce maximum sizes, validate JSON and URDF before replacing active files,
  and keep the atomic swap.
- Stop printing the Wi-Fi password to serial.

## 6. Docs and tests

- Fix `test/exampleConfig.json`: `SG_180` -> `SG90_180`; add `jointName`,
  `frameId`, `role`, and a `robot` block.
- Update the README topic table with the N10 `/scan`, IMU/GPS/motor
  components, and document the `robot` schema and upload flow.
- Add a captured-packet fixture and a host-side unit test for the N10 parser
  (byte-sum checksum, packet assembly, angle wrap) before the firmware
  integration test. DONE: `test/test_n10_parser` (native Unity suite) +
  `tools/n10_offline_test.py --selftest` against a synthetic fixture and a
  real 163 KB capture.
- Sync or remove `extra_packages/custom_interfaces` versus the interface's
  `mycontainer/src/custom_interfaces` (they differ by `GeoPoint.msg`).
- Add host-side tests for schema validation, role coverage, capacity budget,
  and factory success/failure.

## 7. Sequencing

1. Freeze schema + validation for the single steer + single drive + N10
   baseline.
2. Bring the N10 up on the host first, capture packets, and unit-test the
   parser offline. Then port the parser to the ESP32 and publish `LaserScan`
   from the firmware.
3. Add UI upload and SPIFFS storage.
4. Confirm the front servo type; add a 270-degree mode only if needed.
5. Add IMU/GPS/motor drivers only when the project actually needs them.
6. Add aggregation only when the entity budget requires it.

## Known bugs to fix along the way

- ~~`test/exampleConfig.json` uses invalid `SG_180`.~~ FIXED (now `SG90_180`,
  with `jointName`/`frameId` and an N10 example).
- ~~Example config port `8888` vs interface agent default `9999`.~~ FIXED
  (config now uses `9999`).
- `MAX_SERVICES 1` is a hard cap from the prebuilt micro-ROS library.
- `extra_packages/custom_interfaces` is out of sync with the interface copy.
- Front servo type is unknown; `SG90_180` assumes a 180-degree range.
- Open-loop drive: `maxSpeed` must be calibrated against measured linear
  speed, and the firmware provides no odometry feedback.
- ~~The N10 parser is new firmware work~~ DONE: host-side Unity unit tests
  (`test/test_n10_parser`) pass and the byte-sum checksum was confirmed on a
  real 163 KB capture via `tools/n10_offline_test.py`. Still worth a hardware
  `ros2 topic echo /scan` smoke test.
- ~~N10 scan size (~2.9 KB) may exceed the prebuilt micro-ROS buffers/MTU~~
  RESOLVED: the prebuilt libmicroros supports fragmented publishing, so scans
  span multiple 512-byte transport packets; the 360-bin default (~1.4 KB)
  stays comfortably below one MTU-sized scan.
- The `N10_V1.0` host driver branch must still be verified to build on Jazzy
  for the fallback path.
- N10 `txPin`/`rxPin` and 3.3 V vs 5 V logic level are not confirmed yet.
- The MPU-9250 component is new firmware work: the scaling math is
  unit-tested on the host (`test/test_mpu9250_scaling`), but the I2C master
  magnetometer path (ASA fuse read, burst read of `EXT_SENS_DATA`) still
  needs a `ros2 topic echo /IMU_1_info /IMU_1_mag` smoke test on real
  hardware. AK8963 axis order is taken from the datasheet (X/Y/Z as
  mounted); if a particular GY-9250 board swaps axes, the fix belongs in
  `MPU9250::magCallback`.
