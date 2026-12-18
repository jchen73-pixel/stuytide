# TeamCode Robot Software Design

## Goals

Keep the robot code safe to operate, easy to tune, and straightforward to
extend. TeleOp should be a readable control cycle, autonomous routes should
read as ordered actions, and shared behavior should have one implementation.
Prefer small, cohesive subsystem classes over a single large OpMode or a class
for every individual motor and servo.

The current robot uses a four-motor mecanum drive, an IMU, two shooter motors,
an intake and indexer, a gate, two ramps, and an optional HuskyLens. Prism LED
support is isolated and optional. New features must not make safe drive or
shutdown behavior depend on Dashboard, camera, or LED availability.

## Target package layout

Move code into these boundaries incrementally as each area needs work. Do not
perform a broad package-only rewrite; keep each step compiling and testable.

```text
org.firstinspires.ftc.teamcode/
  opmode/
    teleop/                 Annotated TeleOp entry point
    auto/                   AutoBase and annotated route entry points
  config/                   Dashboard-tunable constants and validation
  hardware/                 Hardware mapping and low-level safe-state setup
  controls/                 Gamepad bindings, edge detection, input state
  drive/                    Mecanum math and autonomous drive control
  mechanisms/               Shooter, intake/indexer, gate/ramp behavior
  vision/                   HuskyLens access and tag-alignment behavior
  telemetry/                Driver Station and Dashboard reporting
  prism/                    Optional Prism driver and animations
```

### Responsibilities

- **OpModes** own FTC lifecycle callbacks and coordinate subsystems. Keep
  TeleOp's loop short and keep each autonomous route focused on route order
  and route-specific choices.
- **Hardware mapping** resolves configured device names, directions, run modes,
  IMU orientation, and safe initial/shutdown states. It should not interpret
  gamepad buttons or decide route behavior.
- **Drive** owns field-to-robot conversion, mecanum wheel mixing, normalization,
  encoder movement, heading correction, and movement timeouts. Keep coordinate
  conventions and units explicit: autonomous `+forward` is away from the
  drivers, and `+right` is the drivers' right.
- **Mechanisms** group behavior by function. For example, `Shooter` can own
  both flywheel motors, PIDF updates, and readiness; `IntakeIndexer` can own
  coordinated intake/indexer commands; and a feed/launcher subsystem can own
  gate and ramp sequencing. Avoid exposing raw motor operations to routes or
  button handlers when a subsystem action expresses the intent more clearly.
- **Vision** (`vision/TagVision`) owns HuskyLens initialization, tag selection,
  polling, observation freshness, alignment state, and bounded turn correction.
  OpModes decide how to use the result; they must not access HuskyLens blocks
  directly. Camera absence, stale observations, and no matching target are
  explicit outcomes, never successful alignment.
  TeleOp filters tags by `CAMERA_TAG_COLOR` (0 = red IDs 1-8, 1 = blue IDs
  9-16), sorts detections by descending Y, chooses the group containing the
  first tag, and aligns to the average X of visible tags in that group.
- **Controls** translates gamepad state into named intents such as
  `manualShot`, `reverseMechanisms`, and `alignToTag`. Keep toggle edge
  detection in one place so a held button cannot retrigger a press action.
- **Telemetry** reports state without owning robot decisions. Rate-limit
  peripheral reads and telemetry independently of motor-control updates.
- **Configuration** starts as one validated `RobotConfig`. Split it into
  drive, shooter, vision, or route configuration classes only when the file
  becomes difficult to navigate or the settings need distinct ownership.

## Current TeleOp controls

Use the Driver Station's face-button names—**Circle, Square, Cross, and
Triangle**—not A/B/X/Y labels. Currently only Circle is assigned among the
face buttons. Square, Cross, and Triangle are unassigned and reserved for
future controls.

| Controller 1 control | Current action |
|---|---|
| Left stick | Field-centric translation |
| Right stick X | Manual rotation unless R1 alignment is held |
| R1 / right bumper (hold) | Select the topmost tag's four-tag group, align its average X, then feed after the configured delay |
| Circle (hold) | Manual shot: open the gate and run the intake/indexer |
| R2 / right trigger (hold) | Run intake/indexer and close the ramps |
| L1 / left bumper (hold) | Run intake/indexer |
| L2 / left trigger (hold) | Reverse the intake/indexer |
| D-pad up (press) | Reset IMU yaw |
| D-pad down (press) | Toggle the shooter |
| D-pad right (hold) | Reverse mechanisms, open the gate, and open the ramps |

Controller 2 currently uses **Circle** for manual shooting; its other controls
are unassigned. A future binding change must update this table and the
operator-facing initialization telemetry together. Keep the existing
auto-to-TeleOp heading handoff: TeleOp start must not reset yaw; D-pad up is
the deliberate manual reset.

With no active command, stop intake and indexer and keep the gate blocking.
Give conflicting inputs a documented, deterministic priority. Camera alignment
must use a fresh observation for the configured target, clear alignment when
the target becomes stale or R1 is released, and clamp its turn correction.

## Autonomous structure

An autonomous OpMode initializes hardware, reports readiness, waits for start,
runs one named route, and shuts down in `finally`. A route should read
top-to-bottom as a sequence of bounded actions, for example: start launcher,
shoot, drive to a collection point, collect, and park. Keep common movement,
turning, mechanism, vision, and wait behavior in reusable subsystem actions,
not duplicated in route classes.

Shared autonomous actions should provide:

- Encoder-based forward/right movement with IMU heading compensation,
  calibrated strafe, progress reporting, and a timeout.
- Relative and absolute IMU turns with tolerance, slowdown, and a timeout.
- Launcher readiness checks with a bounded spin-up wait. Do not feed when the
  shooter is disabled or not ready; report why a shot was skipped.
- Bounded tag alignment with an explicit result and a route-selected fallback.
- Cooperative waits that exit promptly when the OpMode stops.
- Safe cleanup on normal completion, stop requests, and exceptions: stop all
  motors, block the gate, restore safe ramp positions, and stop optional
  peripherals.

Keep route distances, headings, and timings named and grouped by route when
they become numerous. Add mirrored or selectable routes only when the
starting-side/alliance requirements are established; do not hide route
decisions inside hardware classes.

## Safety and lifecycle requirements

These are target requirements, not a claim that every one is implemented
already. In particular, current TeleOp feeding is not yet interlocked with
shooter readiness or the shooter-enabled toggle; treat that as a follow-up
behavior fix before relying on the interlock.

- Validate Dashboard-tunable values before they can command hardware. Reject
  non-finite values and enforce physical bounds for motor velocity, servo
  positions, timeouts, and camera settings.
- Every movement, turn, alignment, and wait must be bounded and stop promptly
  when the OpMode is inactive.
- Initialize motor directions, modes, zero-power behavior, sensor orientation,
  and mechanism positions explicitly. Use configured hardware-map names.
- Loss of Dashboard, camera, or optional lighting must not interrupt safe
  operation. Report unavailable hardware honestly and use a deliberate
  fallback.
- Keep manual and camera-triggered feeding interlocked with shooter readiness
  and the shooter-enabled state. Display an operator-visible reason when a
  feed request is inhibited.
- Make stop behavior idempotent and centralize it so every OpMode exit reaches
  the same safe state.

## Efficiency and operator feedback

- Keep gamepad sampling and motor commands responsive; throttle telemetry and
  camera polling separately. Do not put blocking camera, formatting, or
  Dashboard work on the drive-control path.
- Send concise Driver Station status and rate-limited Dashboard packets for
  graphable values: active route/action, heading, drive powers, shooter target
  and measured velocities, intake/indexer state, gate/ramp positions, and
  camera target/alignment state.
- Report configuration errors, timeouts, unavailable devices, and fallback
  decisions explicitly rather than presenting a success-shaped status.
- Add a diagnostic OpMode or checklist for verifying motor directions, encoder
  signs, IMU orientation/yaw reset, servo endpoints, shooter readiness, and
  camera target ID before competition.

## Expansion roadmap

1. **Establish boundaries:** extract pure mecanum/angle math, then mechanism
   and camera behavior behind small classes. Preserve current behavior and
   hardware names during each extraction.
2. **Make controls explicit:** centralize button bindings and input priority;
   keep this document synchronized with the actual gamepad mapping.
3. **Improve driver options:** consider a precision-drive mode and heading
   hold, with a clear disable/override path. Assign reserved face buttons only
   after driver review and update initialization instructions.
4. **Improve autonomous reuse:** add named route configuration and route
   selection/mirroring when field setup requirements are known. Keep all
   actions timed out and provide safe fallbacks.
5. **Add diagnostics and tests:** unit-test pure drive math, angle wrapping,
   input edge detection, configuration validation, and camera freshness. Use
   hardware test OpModes for motor/sensor behavior that cannot be validated
   off-robot.
6. **Consider localization later:** add a pose estimator or trajectory follower
   only after encoder/IMU calibration and repeatable field testing justify the
   added complexity.

## Testing and contribution

Keep pure calculations independent of FTC hardware where practical so they
can be unit-tested. Hardware-dependent behavior must be checked on the robot
with the wheels safely lifted or mechanisms otherwise secured. For TeamCode
changes, build with `./gradlew :TeamCode:assembleDebug`; run focused unit tests
when tests exist. Do not treat a successful compile as proof of motor
direction, field orientation, camera alignment, or safe mechanism behavior.
