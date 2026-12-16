# TeamCode Robot Software Design

## Ideal state

Keep the robot code easy to operate, tune, and change. TeleOp should read like
a short control cycle, autonomous routes should read like a sequence of actions,
and shared hardware behavior should be implemented once. Preserve field-centric
mecanum driving, launcher and intake control, servo control, HuskyLens
alignment, autonomous encoder/IMU movement, Dashboard telemetry, and safe
shutdown.

## Structure

- **`RobotConfig`** holds shared, Dashboard-tunable calibration and mechanism
  values, plus autonomous-specific movement and route values. Keep live sensor
  readings and runtime state out of configuration. Validate tunables before
  using them to command hardware.
- **`RobotHardware`** owns hardware lookup, directions, run modes, brake
  behavior, IMU orientation, safe servo positions, and low-level motor/servo
  commands. Give both OpModes the same setup and shutdown behavior. Treat the
  HuskyLens as optional; its absence must never count as a successful alignment.
- **TeleOp** owns driver input and short, named update steps for drive,
  mechanisms, vision, and telemetry. Keep button history and active control
  state private to the OpMode.
- **`AutoBase`** owns reusable movement, turning, mechanism, vision, wait, and
  telemetry actions. Each route subclass contains only its route name and
  ordered actions; it should not duplicate hardware setup or movement logic.
- Keep Prism LED feedback optional and isolated from driving and route logic.
  A missing or inactive LED driver must not affect robot operation.

Prefer a few small helpers over extra layers or one class per mechanism. Use
consistent names, units, coordinate conventions, and safe defaults throughout.
In autonomous, positive forward means away from the drivers and positive right
means the drivers' right.

## TeleOp

Each loop should follow the same readable order: validate configuration, read
controls, update drive, update mechanisms, refresh changed settings, and
publish telemetry. Keep camera polling bounded and telemetry/peripheral work
from delaying motor updates.

| Control | Action |
|---|---|
| Left stick | Field-oriented translation |
| Right stick | Manual rotation when camera alignment is inactive |
| Right bumper (hold) | Align to the configured AprilTag; open the gate and feed only after continuous alignment for the configured delay |
| X (hold) | Manual shot: open the gate and feed |
| Right trigger (hold) | Run intake/indexer and close the ramps |
| Left bumper (hold) | Run intake/indexer |
| Left trigger (hold) | Reverse the intake |
| Y (hold) | Close the ramps; release to open |
| D-pad up (press) | Reset IMU yaw |
| D-pad down (press) | Toggle the launcher |
| D-pad right (hold) | Reverse mechanisms, open the gate, and open the ramps |

With no active command, stop intake and indexer and keep the gate blocking.
Button toggles and resets should trigger once per press. Losing or aging out a
camera observation must clear alignment and cancel camera-triggered feeding.
Clamp camera turn correction and require a fresh matching tag before treating
the robot as aligned.

Keep field-to-robot coordinate conversion, mecanum mixing, and wheel-power
normalization in one well-named drive helper. Apply the configured field
heading offset and strafe correction consistently. Set shooter velocity and
PIDF from the shared configuration; update PIDF only when its values change.

## Autonomous

An OpMode should initialize, report readiness, wait for start, run one named
route, and always shut down in `finally`. A route should read top-to-bottom as
an ordered sequence of bounded actions, for example: start intake, drive, turn,
shoot, park. Keep route decisions and route-specific values in the route class
or its named configuration entries; keep reusable behavior in `AutoBase`.

The shared autonomous actions should provide:

- Encoder-based forward/right movement with IMU heading compensation,
  calibrated strafe, progress reporting, and a timeout.
- Relative and absolute IMU turns with tolerance, slowdown, and a timeout.
- Launcher start/stop, intake start/stop, ramp positioning, and a `shoot`
  action that waits a bounded time for shooter readiness, feeds for a bounded
  duration, then closes the gate and stops feeding even if interrupted.
- Bounded tag alignment that returns an explicit result. Routes choose their
  fallback in their action sequence; no camera or no target must not be
  reported as success.
- Cooperative waits that exit when the OpMode stops.

Check `opModeIsActive()` throughout actions. Start mechanisms only when the
route needs them. On every exit, stop all motors, block the gate, restore safe
ramp positions, and stop optional peripherals.

## Shared calibration and behavior

Expose only values that need robot-side tuning: field heading and drive/strafe
gains; shooter targets, PIDF, readiness tolerance, and spin-up timeout; intake
and indexer targets; servo positions; camera target, center, tolerance, polling
and alignment limits; encoder calibration; turn/move limits; and route distances,
headings, and timings. Keep safety bounds and implementation details private
unless field tuning demonstrates a need to expose them.

Use the existing hardware-map names and explicit motor directions. Configure
the IMU as logo backward / USB up. Select HuskyLens tag recognition and poll it
at a bounded interval. Choose only the configured tag, use fresh observations,
and clamp correction. Keep camera and LED hardware optional and report their
availability honestly.

## Telemetry and lifecycle

Use concise Driver Station telemetry for operator status and throttled
FTC Dashboard packets for graphable values. Report heading, drive powers,
launcher targets and measured velocities, intake/indexer state, gate/ramp
positions, active route/action, and camera connection/target/alignment. Include
timeouts, configuration errors, and fallback outcomes explicitly. Dashboard
connectivity and optional peripherals must never be prerequisites for safe
operation.

Initialize mechanisms to safe positions, stop outputs when a command is
inactive, and use one shutdown path for normal completion, stop requests, and
exceptions. Keep the Prism driver in its existing `prism` package; if enabled,
map it under a confirmed hardware name and update its status only when the
high-level robot state changes.
