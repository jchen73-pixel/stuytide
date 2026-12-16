# Copilot instructions for FtcRobotController

## Build, test, and lint

Run commands from the repository root with the Gradle wrapper:

```bash
./gradlew :TeamCode:assembleDebug
./gradlew :TeamCode:build
./gradlew :TeamCode:lint
./gradlew :TeamCode:testDebugUnitTest
```

Use the corresponding `:FtcRobotController:<task>` task when changing the SDK/controller module. There are currently no checked-in unit or instrumentation test sources. If a local unit test is added, run one test with:

```bash
./gradlew :TeamCode:testDebugUnitTest --tests 'fully.qualified.TestClass.testMethod'
```

Instrumentation tests require a connected Android device or emulator:

```bash
./gradlew :TeamCode:connectedDebugAndroidTest
```

The wrapper uses Gradle 9.1.0, Android Gradle Plugin 8.13.2, compile SDK 30, and Java 8 source/target compatibility. The project is intended for Android Studio Narwhal 3 Feature Drop or later.

## Architecture

- `FtcRobotController` is the FTC SDK/controller library module. It contains the Android robot-controller app code, resources, SDK integration, and the official sample OpModes under `src/main/java/org/firstinspires/ftc/robotcontroller/external/samples`.
- `TeamCode` is the application module for the team's robot code. It depends on `FtcRobotController`; Java classes under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode` are compiled into the deployable Robot Controller APK.
- `build.common.gradle` centralizes shared Android configuration, signing, build types, ABI filters, and version propagation. `build.dependencies.gradle` centralizes FTC SDK, AndroidX, and FTC Dashboard dependencies. Keep module-specific customization in `TeamCode/build.gradle`; avoid editing shared files unless an SDK/build-system update requires it.
- OpModes are discovered at runtime through FTC annotations such as `@TeleOp` and `@Autonomous`. The annotation `name` and `group` determine how an OpMode appears on the Driver Station; `@Disabled` prevents it from appearing.
- Robot behavior is hardware-map driven. Device names passed to `hardwareMap.get(...)` must exactly match the names in the robot configuration on the Control Hub. Initialization should explicitly set motor direction, run mode, zero-power behavior, and sensor orientation instead of relying on state left by another OpMode.

## TeamCode conventions

- Current OpModes use the `_37246_StuyTide_<purpose>` naming pattern and group entries such as `StarterBot` or `Test`. Preserve the Java package `org.firstinspires.ftc.teamcode`.
- TeleOp code uses `OpMode` for loop-based control and handles edge-triggered button toggles with stored previous button state. Autonomous code uses `LinearOpMode`, `waitForStart()`, explicit safety timeouts, encoder/IMU odometry, and documented field coordinates.
- The drive code uses a four-motor mecanum layout with explicit left-side reversal, `RUN_WITHOUT_ENCODER` for TeleOp driving, and `RUN_USING_ENCODER` when launcher velocity control is needed. Keep heading conventions and tunable constants documented alongside the code because field orientation is part of the control behavior.
- Hardware-specific integrations are kept in the TeamCode package. The current code includes FTC Dashboard/HuskyLens camera telemetry and a custom `Prism` package for the goBILDA Prism LED driver and animations. Preserve the existing package casing (`org.firstinspires.ftc.teamcode.Prism`) when extending those classes.
- Use the official sample OpModes as the starting point for new FTC patterns. The TeamCode readme documents the sample naming scheme and the process for copying a sample into TeamCode before enabling it by removing `@Disabled`.

## Repository workflow

The repository is the upstream FTC SDK/controller project, while TeamCode is team-specific robot software. Before opening a pull request, follow `.github/CONTRIBUTING.md` and use `.github/PULL_REQUEST_TEMPLATE.md`; changes intended only for the team's robot should not be treated as SDK changes.
