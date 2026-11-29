Subject: ROSWeave review: concrete issues and proposed starter patch

Hi Joni,

I reviewed ROSWeave at commit `ac96327062694390f09f638015b4e0c3a7719ad9`. The configurable ESP32-S3/micro-ROS component approach is promising. Below are the issues I found, with links pinned to that exact commit so the line numbers remain stable.

I have also attached `ROSWEAVE_STARTER_FIXES.patch`. It addresses the immediate correctness problems that can be fixed without choosing a new architecture: failed-setup safety, ROS error reporting, HC-SR04 pin handling, the dangling servo pin vector, registration failure propagation, basic configuration validation and recoverable writes, frontend name normalization and async refresh, unsupported UI entries, and the PlatformIO typo.

The patch does not claim to settle design-dependent topics such as the provisioning authentication model, a polymorphic ownership hierarchy, continuous-rotation servo semantics, the executor architecture, or licensing intent.

1. Operational mode can spin after setup failure

`Configuration::setupHW()` returns early on filesystem, file, JSON, IP, or port errors, but `setup()` unconditionally installs a loop that calls `config->spin()`. `spin()` then dereferences managers that may never have been created.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/main.cpp#L28-L33
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L66-L72
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L104-L193
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/include/Configuration.h#L32-L34

Suggested fix: make setup return `bool`, initialize manager pointers to `nullptr`, install the operational loop only after success, and guard `spin()`. Included in the attached patch.

2. `RCCHECK` evaluates failed operations twice

The macro stores `fn` in `temp_rc`, then invokes `fn` again in `log_e`. Repeating initialization or executor registration can alter state and obscure the first error.

Location:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/include/GeneralRosDefinitions.h#L10-L18

Suggested fix: log `temp_rc` and stringify the expression without evaluating it. Included in the patch.

3. HC-SR04 cannot be configured successfully end to end

The UI searches for `trigger` and `echo` pins but accepts only `gpio`. Firmware then assigns mode `0` to both pins, while the constructor requires `OUTPUT` followed by `INPUT`. The constructor returns early, but the factory still reports a non-null sensor.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/components.js#L328-L364
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/RangeSensor/src/HC-SR04.cpp#L3-L33
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/RangeSensor/src/HC-SR04.cpp#L86-L126

Suggested fix: assign explicit trigger/echo roles, require exactly two different pins, derive `OUTPUT`/`INPUT`, and expose initialization success. Included in the patch.

4. Provisioning AP and configuration API have no protection

The AP password is empty. The save/read endpoints have no authentication, and save accepts the body without size or schema checks.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/MyWebserver/src/MyWebServer.cpp#L3-L22
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/MyWebserver/src/MyWebServer.cpp#L46-L66
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/MyWebserver/src/MyWebServer.cpp#L144-L178

Suggested fix: choose a per-device password or temporary setup-token model. The patch adds body-size and basic JSON-shape checks, but authentication needs a product decision.

5. Wi-Fi credentials are exposed

The firmware prints the Wi-Fi password to serial. The read endpoint returns the entire configuration, including that password.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L143-L152
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/MyWebserver/src/MyWebServer.cpp#L166-L179

Suggested fix: never log passwords and do not return the stored password to the browser. Password logging is removed by the patch; credential redaction/storage policy still needs design work.

6. Configuration validation is incomplete

Missing/null Wi-Fi and component fields can reach `sscanf`, `atoi`, `strcmp`, and formatted output. Names, update intervals, pin counts, duplicate topics, component counts, and executor capacities are not validated as one transaction.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L143-L186
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/Motor/src/ServoMotor.cpp#L80-L137
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/RangeSensor/src/HC-SR04.cpp#L86-L123

Suggested fix: validate the full document before connecting Wi-Fi or creating ROS entities. The patch adds immediate null/range/pin-count checks but not a complete schema engine.

7. The UI advertises unsupported components

The UI lists Servo, IMU, LED, Button, Sensor, and HC-SR04. Firmware supports Servo and attempts HC-SR04; IMU explicitly fails, while LED, Button, and Sensor are unknown.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/index.html#L18-L26
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L195-L213

Suggested fix: hide unfinished entries or label them experimental. The patch hides the four unsupported entries.

8. ROS registration failures are not propagated

Managers return `-1` at capacity, but component callback registration ignores those results. A component can be reported as configured with missing ROS entities or an unset topic ID.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosPublishers.cpp#L65-L82
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosSubscribers.cpp#L38-L52
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosServices.cpp#L31-L44
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/Motor/src/ServoMotor.cpp#L40-L48
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/RangeSensor/src/HC-SR04.cpp#L79-L83

Suggested fix: propagate registration results and reject/roll back partially initialized components. Basic Servo and HC-SR04 propagation is included in the patch.

9. Continuous-rotation servo semantics are incorrect

`SG90_360` is given a 0-360 absolute-angle range and commands are passed to `Servo::write()`. A continuous-rotation servo normally interprets the servo command as speed/direction and cannot report physical angle through `Servo::read()`.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/Motor/src/ServoMotor.cpp#L10-L17
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/Motor/src/ServoMotor.cpp#L51-L77
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/components.js#L88-L93

Suggested fix: separate positional and continuous-rotation command/message models. This is not changed by the patch because it affects the public ROS interface.

10. Executor timing differs from the documented spin time

Each loop performs three `spin_some()` calls, each with the full `SPINTIME_MS`, and then delays for that duration. A quiet worst-case loop can approach four times the configured value.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/include/main.h#L4-L9
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L66-L72
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosPublishers.cpp#L97-L100
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosSubscribers.cpp#L69-L72
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosServices.cpp#L57-L60

Suggested fix: use one executor where practical or budget nonblocking spins against a single loop deadline. This requires an architecture choice and is not in the patch.

11. Components lose type-safe ownership and allocated objects leak

Components are stored as `void*`, topics as raw pointers, and the destructor deletes only the manager objects. Component and topic instances allocated by factories are never destroyed.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/include/Configuration.h#L32-L40
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/include/Configuration.h#L84-L94
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L12-L17
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L216-L242

Suggested fix: introduce an owned polymorphic component base and `std::unique_ptr`, with explicit topic ownership. This is not in the starter patch because it is a cross-cutting redesign.

12. Servo retains a pointer to a local vector

`Motor` stores a pointer to the pin vector. The servo factory passes the address of a local vector that is destroyed when the factory returns.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/Motor/include/Motor.h#L14-L30
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/Motor/src/ServoMotor.cpp#L121-L140

Suggested fix: store the pin configuration by value or move it into the component. Included in the patch.

13. ROS entities are not finalized individually

Destructors clear containers and finalize executors, but do not call the corresponding finalizers for publishers, timers, subscriptions, services, node, and support. The publisher callback map is global and cleared wholesale.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosPublishers.cpp#L3-L4
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosPublishers.cpp#L26-L33
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosSubscribers.cpp#L16-L20
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/MicroRosServices.cpp#L15-L18
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/src/Configuration.cpp#L12-L17

Suggested fix: use RAII wrappers and finalize entities in reverse initialization order. Not included because this should be coordinated with the ownership redesign.

14. Several objects and message buffers can remain uninitialized

Manager pointers, `HC_SR04::sonar`, topic IDs, and `malloc`-allocated message storage are not initialized. Early constructor returns leave partially valid objects.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/include/Configuration.h#L24-L34
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/RangeSensor/include/HC-SR04.h#L19-L28
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/GeneralTopic.cpp#L5-L22
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/src/GeneralTopic.cpp#L35-L38

Suggested fix: in-class initialize state, zero-initialize message storage correctly, and make fallible constructors return explicit results. The patch initializes the immediately dangerous pointers and adds component initialization state.

15. `RCSOFTCHECK` silently discards errors

Executor and publish failures disappear without diagnostics, making agent disconnects and transport failures difficult to diagnose.

Location:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/CoreComponents/include/GeneralRosDefinitions.h#L20-L26

Suggested fix: emit rate-limited diagnostics and define retry/reinitialize behavior. The patch adds logging; rate limiting remains advisable for production.

16. Webserver setup continues after filesystem failure

`startFS()` only prints errors. `setup()` proceeds to create handlers and start HTTP even when SPIFFS or `index.html` is unavailable.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/MyWebserver/src/MyWebServer.cpp#L25-L44
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/MyWebserver/src/MyWebServer.cpp#L46-L66

Suggested fix: return setup status and expose a minimal recovery page or stop cleanly. Not included because the desired recovery behavior needs to be chosen.

17. Configuration writes can destroy the active configuration

Opening `/config.json` with `w` truncates it before validating or confirming a complete write. A reset or storage error can leave operational mode unusable.

Location:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/lib/MyWebserver/src/MyWebServer.cpp#L144-L158

Suggested fix: validate first, write and verify a temporary file, preserve the previous file, then rename. Included in the patch with backup restoration on activation failure.

18. Read-config refresh runs before the asynchronous request completes

`generateConfig()` is called immediately after starting `fetch()`, outside the successful promise handler, so the displayed JSON can remain stale.

Location:
- https://github.com/Joni0131/ROSWeave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/app.js#L228-L269

Suggested fix: call it after applying the received data. Included in the patch.

19. Frontend component and pin constraints are incomplete

The base component appends pins without enforcing per-component counts or duplicates. Names and intervals are accepted with minimal normalization, and firmware is not authoritative over the full schema.

Locations:
- https://github.com/Joni0131/ROSWeave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/components.js#L1-L31
- https://github.com/Joni0131/ROSWeave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/components.js#L45-L72
- https://github.com/Joni0131/ROSWeave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/components.js#L328-L364

Suggested fix: define declarative component constraints shared by UI generation and firmware validation. The patch adds HC-SR04 count/role handling and conservative name normalization only.

20. Configuration values are interpolated into `innerHTML`

Component and pin names loaded from configuration are inserted directly into HTML. Because arbitrary JSON can be saved, crafted values can inject markup/script into the provisioning page.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/app.js#L104-L135
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/app.js#L172-L179
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/data/components.js#L45-L55

Suggested fix: create DOM nodes with `textContent`; do not interpolate untrusted strings. The patch normalizes component/type names as an immediate mitigation, but converting all dynamic rendering to safe DOM construction is still recommended.

21. There are no executable project tests or CI workflows

`test/README` instructs users to run `platformio test`, but the `test` directory has no test source files. The reviewed tree also has no `.github/workflows` entries.

Location:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/test/README#L1-L16
- Repository tree at the reviewed commit: https://github.com/Joni0131/ROSweave/tree/ac96327062694390f09f638015b4e0c3a7719ad9

Suggested fix: add JSON/factory/pin/capacity tests plus PlatformIO and ROS interface package CI builds. No speculative tests are included in the starter patch because the hardware seams first need injectable abstractions.

22. PlatformIO filesystem option is misspelled

Location:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/platformio.ini#L23

`board_build.fielsystem` should be `board_build.filesystem`. Included in the patch.

23. Dependencies are not fully reproducible

The Espressif platform is unpinned, micro-ROS is an unpinned Git URL, and the remaining libraries use version ranges.

Location:
- https://github.com/Joni0131/ROSWeave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/platformio.ini#L11-L21

Suggested fix: pin a tested platform version and micro-ROS tag/commit, then document the compatible ROS distribution and agent version. Not changed because the tested versions are not stated in the repository.

24. The documented Podman agent container is absent

The README says a prepared Podman container exists, but the reviewed tree contains no Containerfile, Dockerfile, compose/quadlet definition, or launch script.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/README.md#L80-L82
- Repository tree: https://github.com/Joni0131/ROSweave/tree/ac96327062694390f09f638015b4e0c3a7719ad9

Suggested fix: add the container definition and exact build/run commands, or adjust the claim until it is published.

25. Setup documentation is not reproducible

The README describes the architecture but omits dependency installation, firmware build, SPIFFS upload, mode-pin wiring/logic, AP connection, configuration schema, agent startup, custom interface build, supported wiring, and troubleshooting.

Location:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/README.md#L17-L82

Suggested fix: add a tested quick-start from a clean machine and an explicit supported-component table.

26. License metadata needs clarification

The root license is GPL-3.0, while the custom interface package declares Apache License 2.0. Separate licensing may be intentional, but the boundary and notices should be explicit.

Locations:
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/LICENSE#L1-L5
- https://github.com/Joni0131/ROSweave/blob/ac96327062694390f09f638015b4e0c3a7719ad9/extra_packages/custom_interfaces/package.xml#L8-L12

Suggested fix: document per-directory licensing and include the corresponding license text/notices where appropriate. This requires your licensing intent and is not changed by the patch.

Suggested order of work:

1. Prevent spinning after failed setup.
2. Correct ROS error handling.
3. Fix HC-SR04 pin roles and initialization propagation.
4. Add complete transactional configuration validation and capacity checks.
5. Remove credential exposure and choose a provisioning authentication model.
6. Introduce type-safe ownership and complete ROS resource cleanup.
7. Align UI entries with implemented firmware support.
8. Add CI builds and focused tests.
9. Complete the setup and micro-ROS agent documentation.

Patch validation performed:

- `node --check data/app.js`
- `node --check data/components.js`
- `git diff --check`
- VS Code diagnostics: no reported errors in touched files

I could not run a PlatformIO firmware build because PlatformIO is unavailable in my review environment, so the attached patch should be compiled and hardware-tested before merging.

Apply the attachment from the repository root with:

    git apply --check ROSWEAVE_STARTER_FIXES.patch
    git apply ROSWEAVE_STARTER_FIXES.patch

Thanks for publishing ROSWeave. The core idea is useful, and tightening the initialization, validation, and ownership boundaries would make it a much stronger base for additional hardware components.

Best regards,
[Your name]
