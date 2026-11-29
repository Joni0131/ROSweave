# Code review feedback: reliability, component support, validation, and tests

Hello,

I reviewed ROSweave at commit `ac96327`. The overall idea is promising: combining an ESP32-S3 provisioning UI, declarative JSON configuration, component factories, and micro-ROS publisher/subscriber/service managers could become a useful embedded framework.

I found several issues that currently prevent dependable end-to-end use. I grouped them by priority below. This review is based on static inspection. I could validate the JavaScript syntax and example JSON, but I could not run the PlatformIO build because PlatformIO was unavailable in my review environment.

## Critical reliability issues

### 1. Operational mode can dereference uninitialized managers

`Configuration::setupHW()` returns early when SPIFFS initialization, opening or parsing `config.json`, or parsing network values fails. `setup()` nevertheless installs a loop that always calls `config->spin()`:

- `src/main.cpp:28-33`
- `src/Configuration.cpp:104-194`

`spin()` dereferences `publishers`, `services`, and `subscribers`, which may never have been initialized. A missing or malformed configuration can therefore cause undefined behavior or repeated resets.

Suggested fix: initialize all owning pointers to `nullptr`, make `setupHW()` return a success/failure result, and only enable operational spinning after successful setup. A visible error/recovery mode would be useful.

### 2. `RCCHECK` evaluates a failed expression twice

In `lib/CoreComponents/include/GeneralRosDefinitions.h`, `RCCHECK(fn)` stores the result in `temp_rc`, but the error log invokes `fn` again:

```cpp
rcl_ret_t temp_rc = fn;
if (temp_rc != RCL_RET_OK) {
    log_e("An error occured %d", fn);
    error_loop();
}
```

Initialization and executor registration calls should not be repeated as a side effect of logging.

Suggested fix: log `temp_rc`, preferably together with the source expression, file, and line.

### 3. HC-SR04 cannot be configured successfully end to end

There are conflicting assumptions between the frontend and firmware:

- `data/components.js:328-359` renders pin selectors for capabilities named `trigger` and `echo`.
- `HC_SR04Component::isCapabilityValid()` only accepts `gpio`.
- The pin lists therefore provide `gpio` pins, but the component form searches for `trigger` and `echo`, so selected pins do not appear in the expected fields.
- `lib/RangeSensor/src/HC-SR04.cpp:105-121` assigns `mode = 0` to every pin and ignores the saved capability.
- The HC-SR04 constructor requires trigger `OUTPUT` and echo `INPUT`, so it returns before creating `NewPing` or registering its publisher.
- The factory still returns a non-null sensor and topic, causing configuration to report success for a nonfunctional component.

Suggested fix: define an explicit pin-role schema shared by UI and firmware, validate exactly one trigger and one echo pin, derive the correct modes, and return a factory failure when device initialization fails.

## Security and configuration integrity

### 4. Provisioning access point and API have no protection

`MyWebServer` starts an open access point with an empty password. `/api/save-config` accepts and persists any request body without authentication, size limits, or JSON/schema validation.

For field configuration, anyone in radio range could read or replace network credentials and hardware configuration.

Suggested fix: require a per-device provisioning password or short-lived setup token, validate request content before replacing the current configuration, enforce a maximum body size, and use an atomic write/rename strategy.

### 5. Wi-Fi credentials are exposed

`src/Configuration.cpp:144-152` prints the parsed Wi-Fi password to serial. The browser read endpoint also returns the stored password, and credentials are stored as plaintext in SPIFFS.

Suggested fix: never log passwords, avoid returning an existing password to the browser, and document the device's credential-storage threat model. Encryption only helps if key storage is addressed as well.

### 6. Configuration validation is incomplete

The firmware does not adequately reject:

- missing or null `wifi` and component fields;
- invalid IP addresses and out-of-range ports;
- empty or duplicate component names/topic names;
- missing, duplicate, or incompatible pins;
- zero, negative, or unreasonable update intervals;
- component counts exceeding executor capacities;
- unsupported component types.

Several `const char*` values obtained from JSON are passed to `strcmp`, `printf`, or `sscanf` without first guaranteeing that they are present.

Suggested fix: validate the complete document before connecting Wi-Fi or creating ROS entities, and return structured errors that the UI can display.

## Functional completeness

### 7. The UI advertises components that firmware does not implement

`data/index.html` exposes Servo, IMU, LED, Button, Sensor, and HC-SR04. `Configuration::createComponent()` only attempts Servo and HC-SR04. IMU explicitly returns `false`; LED, Button, and Sensor are reported as unknown.

Suggested fix: hide unfinished components behind an experimental flag or clearly mark them as unavailable. Ideally, define supported component metadata once and use it to drive both UI and firmware validation.

### 8. Capacity failures are not propagated reliably

Publisher, subscriber, and service managers return `-1` after reaching their configured maxima, but component constructors and factories generally do not propagate registration failure. A component can be stored as successfully configured with missing ROS entities or an unset topic ID.

Suggested fix: make each registration return an explicit result, roll back partially created entities, and reject the whole component when any required registration fails.

### 9. Servo model semantics need correction

The `SG90_360` path accepts target angles from 0 to 360 and passes them to `Servo::write()`. A continuous-rotation servo generally interprets the normal servo range as speed and direction rather than absolute angular position; it cannot report a real angle through `Servo::read()`.

Suggested fix: model positional and continuous-rotation servos separately, with position commands for the former and normalized speed/direction commands for the latter.

### 10. Executor timing differs from the documented loop frequency

Each loop calls three separate `rclc_executor_spin_some()` operations with the full `SPINTIME_MS` timeout, followed by another delay of that duration. The worst-case loop period may therefore approach four times the configured spin time.

Suggested fix: use one executor where practical, use nonblocking/remaining-budget spins, or rename and document the setting according to its actual timing behavior.

## Ownership and lifecycle

### 11. Components lose type-safe ownership

`include/Configuration.h:37` stores component instances as `std::map<std::string, void*>`. They cannot be safely destroyed through this representation, and `Configuration::~Configuration()` deletes only the three manager objects. Dynamically allocated components and topics leak.

Suggested fix: introduce a polymorphic component base class with a virtual destructor and store `std::unique_ptr<Component>`. Store topics with clear ownership as well.

### 12. Servo factory retains a dangling pin-vector pointer

`ServoMotor::createFromJsonServo()` creates a local `std::vector<PinConfiguration>` and passes its address to `ServoMotor`/`Motor`, which stores the pointer. It becomes dangling after the factory returns. Current behavior mostly consumes it during construction, but retaining it makes later use unsafe.

Suggested fix: store the vector by value, move it into the component, or accept a read-only span only during construction without retaining it.

### 13. ROS entities are not finalized individually

Destructors clear vectors and finalize executors but do not call the corresponding `rcl_*_fini()` functions for publishers, subscriptions, services, timers, the node, or support context. The publisher callback map is global and cleared by any publisher-manager destructor.

Suggested fix: give every entity explicit RAII ownership and finalize in reverse initialization order. Keep callback routing scoped to the manager instance where possible.

### 14. Some pointers and message storage are not initialized safely

Examples include manager pointers in `Configuration`, `HC_SR04::sonar`, topic IDs, and message buffers allocated with `malloc`. Early constructor returns can leave objects in partially initialized states.

Suggested fix: use in-class initialization, zero-initialize ROS message storage correctly, avoid constructors that can silently produce invalid objects, and use factory results for fallible initialization.

## Error handling and diagnostics

### 15. `RCSOFTCHECK` discards all errors

Publish and executor-spin failures are silently ignored. This makes agent disconnects, capacity errors, and transport failures difficult to distinguish from sensor/device problems.

Suggested fix: record rate-limited diagnostics and expose connection/health state. Decide explicitly which errors are retryable and which require reinitialization.

### 16. Webserver setup continues after filesystem failure

`MyWebServer::startFS()` only prints failures. `setup()` continues creating handlers and starts the server even when SPIFFS or `index.html` is unavailable.

Suggested fix: propagate setup failure and serve a minimal recovery response or stop with a clear status.

### 17. Configuration writes are not atomic

Opening `/config.json` with `"w"` truncates the active configuration before the new payload has been validated or completely written. A reset or full filesystem can leave the device unbootable in operational mode.

Suggested fix: validate first, write a temporary file, flush/check the write, then replace the active file atomically where SPIFFS semantics permit.

## Frontend correctness and usability

### 18. Reading configuration updates the generated output too early

`readConfigFromDevice()` calls `generateConfig()` immediately after starting `fetch()`, outside the promise completion path. The displayed JSON can therefore show stale state after a read.

Suggested fix: call `generateConfig()` after data has been applied in the successful `.then()` handler.

### 19. Pin and component constraints are incomplete

The UI allows repeated pin additions within a component, does not consistently enforce required pin counts, and does not validate component names or update intervals before saving. Protocol-bus sharing is not supported, as already tracked in issue #2.

Suggested fix: define declarative constraints for each component and validate them both client-side and firmware-side. Firmware validation must remain authoritative.

### 20. Browser-generated HTML interpolates unsanitized component names

Component names loaded from configuration are inserted into `innerHTML`. Since the configuration API accepts arbitrary JSON, a crafted name can inject markup or script into the provisioning page.

Suggested fix: build DOM nodes using `textContent`, or escape all untrusted values before interpolation. Validate names to a conservative ROS-compatible character set.

## Build, testing, and repository maintenance

### 21. There are no executable tests or CI workflows

The `test` directory contains only a README and example JSON. There are no PlatformIO test source files and no GitHub Actions workflows, despite the README saying to run `platformio test`.

Suggested initial coverage:

- JSON schema and malformed-input tests;
- component factory success/failure tests;
- pin-role and duplicate-pin validation;
- executor capacity and partial-registration rollback;
- frontend tests for add/remove/load/save flows;
- a PlatformIO compile job and a ROS interface package build job.

### 22. PlatformIO filesystem option appears misspelled

`platformio.ini:23` uses:

```ini
board_build.fielsystem = SPIFFS
```

The documented key is `board_build.filesystem`.

### 23. Dependency versions are not fully reproducible

`micro_ros_platformio` is referenced by an unpinned Git URL, while the other dependencies use version ranges. Future upstream changes can break builds.

Suggested fix: pin a tested tag or commit and document the compatible ROS distribution, PlatformIO platform version, Arduino core version, and micro-ROS agent version.

### 24. The documented agent container is absent

The README says a prepared Podman container is included for the micro-ROS agent/custom interfaces, but the repository has no Containerfile, compose/quadlet definition, launch script, or agent instructions.

Suggested fix: add the container definition and exact build/run commands, or adjust the README until it is available.

### 25. Setup documentation is not reproducible yet

The README does not explain dependency installation, firmware build, SPIFFS image upload, mode-pin wiring/logic, AP connection, JSON schema, micro-ROS agent startup, custom interface build, or supported hardware wiring.

A short tested quick-start would make the prototype much easier to evaluate and contribute to.

### 26. License metadata should be clarified

The repository root is GPL-3.0, while `extra_packages/custom_interfaces/package.xml` declares Apache License 2.0. That may be intentional for the interface package, but per-directory licensing should be documented clearly and accompanied by the appropriate license notices.

## Suggested implementation order

1. Make operational setup transactional and prevent spinning after failure.
2. Correct `RCCHECK` and add actionable diagnostics.
3. Fix HC-SR04 pin roles and initialization-result propagation.
4. Add complete JSON validation and capacity checks.
5. Remove password logging and secure provisioning/configuration writes.
6. Add type-safe ownership and ROS entity cleanup.
7. Align advertised UI components with implemented firmware support.
8. Add CI compile checks and focused host-side tests.
9. Complete the quick-start and agent-container documentation.

Thanks for publishing the project. The configurable component approach is worth developing; addressing the initialization and validation boundaries first would provide a much stronger base for adding more hardware types.
