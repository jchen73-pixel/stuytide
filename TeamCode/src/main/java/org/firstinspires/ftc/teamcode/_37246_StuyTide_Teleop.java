package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "_37246_StuyTide_Teleop", group = "Test")
public class _37246_StuyTide_Teleop extends OpMode {
    private static final long DASHBOARD_INTERVAL_MS = 50;

    private RobotHardware robot;
    private FtcDashboard dashboard;
    private boolean shooterEnabled = true;
    private boolean previousDpadUp;
    private boolean previousDpadDown;
    private boolean cameraAligned;
    private long cameraAlignedSinceNanos;
    private long lastCameraPollNanos;
    private long cameraObservationNanos;
    private int cameraTargetId = -1;
    private double cameraTargetX = Double.NaN;
    private double cameraTurnPower;
    private double frontLeftPower;
    private double frontRightPower;
    private double backLeftPower;
    private double backRightPower;
    private double intakeTargetVelocity;
    private double indexerTargetVelocity;
    private String cameraStatus = "Not initialized";

    @Override
    public void init() {
        robot = new RobotHardware();
        robot.initialize(hardwareMap, false);
        dashboard = FtcDashboard.getInstance();
        dashboard.setTelemetryTransmissionInterval((int) DASHBOARD_INTERVAL_MS);
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Field forward offset", "%.1f deg",
                RobotConfig.FIELD_FORWARD_HEADING_DEGREES);
        telemetry.addData("Camera", cameraConnectionStatus());
        telemetry.addLine("Hold R1 to align and feed; either controller's Circle shoots.");
        telemetry.addLine("R2 closes ramps and runs intake/indexer; L1 runs intake/indexer.");
        telemetry.addLine("L2 outtakes intake; D-pad up resets yaw; down toggles shooter.");
        telemetry.addLine("D-pad right reverses mechanisms and opens gate/ramps.");
        telemetry.update();
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Field Forward Heading Degrees",
                RobotConfig.FIELD_FORWARD_HEADING_DEGREES);
        packet.put("Camera Connected", robot.cameraConnected ? 1 : 0);
        packet.put("Camera Status", cameraConnectionStatus());
        dashboard.sendTelemetryPacket(packet);
    }

    @Override
    public void start() {
        robot.resetYaw();
        shooterEnabled = true;
        previousDpadUp = false;
        previousDpadDown = false;
        resetCameraState();
    }

    @Override
    public void loop() {
        String configError = RobotConfig.validationError();
        if (configError != null) {
            robot.shutDown();
            telemetry.addData("Configuration error", configError);
            telemetry.addData("Camera", cameraConnectionStatus());
            telemetry.update();
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Configuration Error", configError);
            packet.put("Camera Status", cameraConnectionStatus());
            packet.put("Camera Connected", robot.cameraConnected ? 1 : 0);
            dashboard.sendTelemetryPacket(packet);
            return;
        }

        if (gamepad1.dpad_up && !previousDpadUp) {
            robot.resetYaw();
        }
        previousDpadUp = gamepad1.dpad_up;
        if (gamepad1.dpad_down && !previousDpadDown) {
            shooterEnabled = !shooterEnabled;
        }
        previousDpadDown = gamepad1.dpad_down;

        boolean reverseEverything = gamepad1.dpad_right;
        boolean cameraAlignActive = gamepad1.right_bumper;
        boolean manualShot = gamepad1.circle || gamepad2.circle;
        boolean runIntakeAndIndexer = gamepad1.right_trigger > 0.1
                || gamepad1.left_bumper;
        boolean outtakeIntake = gamepad1.left_trigger > 0.1;

        updateCameraObservation(cameraAlignActive);
        if (cameraAlignActive) {
            updateAlignmentState();
        } else {
            cameraAligned = false;
            cameraAlignedSinceNanos = 0;
            cameraTurnPower = 0;
        }

        driveFieldRelative(
                gamepad1.left_stick_x * RobotConfig.DRIVE_SPEED_GAIN,
                -gamepad1.left_stick_y * RobotConfig.DRIVE_SPEED_GAIN,
                cameraAlignActive
                        ? cameraTurnPower
                        : gamepad1.right_stick_x * RobotConfig.DRIVE_TURN_GAIN,
                robot.getHeadingDegrees());

        boolean cameraFeedReady = cameraAlignActive && cameraAligned
                && cameraAlignedSinceNanos != 0
                && System.nanoTime() - cameraAlignedSinceNanos
                >= RobotConfig.CAMERA_GATE_DELAY_MS * 1_000_000L;
        boolean shooting = manualShot || cameraFeedReady;
        boolean gateOpen = reverseEverything || shooting;
        boolean runIndexer = reverseEverything || shooting
                || runIntakeAndIndexer || outtakeIntake;
        updateMechanisms(
                reverseEverything, outtakeIntake,
                runIntakeAndIndexer || shooting,
                runIndexer, gateOpen);

        boolean rampsClosed = !reverseEverything && gamepad1.right_trigger > 0.1;
        robot.setRampPositions(
                rampsClosed
                        ? RobotConfig.RAMP_LEFT_CLOSED_POSITION
                        : RobotConfig.RAMP_LEFT_OPEN_POSITION,
                rampsClosed
                        ? RobotConfig.RAMP_RIGHT_CLOSED_POSITION
                        : RobotConfig.RAMP_RIGHT_OPEN_POSITION);
        robot.applyShooterPidf();
        updateTelemetry(reverseEverything, outtakeIntake, gateOpen, cameraAlignActive);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.shutDown();
        }
    }

    private void updateMechanisms(
            boolean reverseEverything,
            boolean outtakeIntake,
            boolean runIntakeAndIndexer,
            boolean runIndexer,
            boolean gateOpen) {
        double intakeVelocity;
        if (reverseEverything || outtakeIntake) {
            intakeVelocity = -RobotConfig.INTAKE_TARGET_VELOCITY;
        } else if (runIntakeAndIndexer) {
            intakeVelocity = RobotConfig.INTAKE_TARGET_VELOCITY;
        } else {
            intakeVelocity = 0;
        }

        double shooterDirection = reverseEverything ? -1 : 1;
        robot.setShooterVelocity(
                shooterEnabled
                        ? shooterDirection * RobotConfig.FRONT_SHOOTER_TARGET_VELOCITY : 0,
                shooterEnabled
                        ? shooterDirection * RobotConfig.BACK_SHOOTER_TARGET_VELOCITY : 0);
        intakeTargetVelocity = intakeVelocity;
        double indexerDirection = reverseEverything || outtakeIntake ? -1 : 1;
        indexerTargetVelocity = runIndexer
                ? indexerDirection * RobotConfig.INDEXER_TARGET_VELOCITY : 0;
        robot.intake.setVelocity(intakeVelocity);
        robot.indexer.setVelocity(indexerTargetVelocity);
        robot.gate.setPosition(gateOpen
                ? RobotConfig.GATE_OPEN_POSITION
                : RobotConfig.GATE_BLOCKING_POSITION);
    }

    private void updateCameraObservation(boolean alignActive) {
        if (!alignActive) {
            cameraTargetId = -1;
            cameraTargetX = Double.NaN;
            cameraObservationNanos = 0;
            cameraTurnPower = 0;
            cameraStatus = cameraConnectionStatus();
            return;
        }
        if (robot.camera == null || !robot.cameraConnected) {
            cameraTargetId = -1;
            cameraTargetX = Double.NaN;
            cameraObservationNanos = 0;
            cameraTurnPower = 0;
            cameraStatus = cameraConnectionStatus();
            return;
        }
        if (RobotConfig.CAMERA_TARGET_ID < 1 || RobotConfig.CAMERA_TARGET_ID > 16) {
            cameraTargetId = -1;
            cameraTargetX = Double.NaN;
            cameraObservationNanos = 0;
            cameraTurnPower = 0;
            cameraStatus = "Target ID not configured (set 1-16 in Dashboard)";
            return;
        }

        long now = System.nanoTime();
        if (lastCameraPollNanos != 0
                && now - lastCameraPollNanos
                < RobotConfig.CAMERA_POLL_INTERVAL_MS * 1_000_000L) {
            expireStaleObservation(now);
            return;
        }
        lastCameraPollNanos = now;
        HuskyLens.Block[] blocks = robot.camera.blocks();
        HuskyLens.Block selected = null;
        int selectedDistance = Integer.MAX_VALUE;
        for (HuskyLens.Block block : blocks) {
            if (block.id == RobotConfig.CAMERA_TARGET_ID) {
                int distance = Math.abs(block.x - RobotConfig.CAMERA_CENTER_X);
                if (distance < selectedDistance) {
                    selected = block;
                    selectedDistance = distance;
                }
            }
        }

        if (selected == null) {
            cameraTargetId = -1;
            cameraTargetX = Double.NaN;
            cameraObservationNanos = 0;
            cameraTurnPower = 0;
            cameraStatus = "No matching target";
            return;
        }

        cameraTargetId = selected.id;
        cameraTargetX = selected.x;
        cameraObservationNanos = now;
        cameraStatus = "Target " + cameraTargetId;
    }

    private void expireStaleObservation(long now) {
        if (cameraObservationNanos == 0
                || now - cameraObservationNanos
                > RobotConfig.CAMERA_OBSERVATION_MAX_AGE_MS * 1_000_000L) {
            cameraTargetId = -1;
            cameraTargetX = Double.NaN;
            cameraObservationNanos = 0;
            cameraTurnPower = 0;
            cameraStatus = "Target observation stale";
        }
    }

    private void updateAlignmentState() {
        if (!hasFreshCameraObservation()) {
            cameraAligned = false;
            cameraAlignedSinceNanos = 0;
            cameraTurnPower = 0;
            return;
        }

        double errorX = RobotConfig.CAMERA_CENTER_X - cameraTargetX;
        cameraAligned = Math.abs(errorX) <= RobotConfig.CAMERA_CENTER_TOLERANCE;
        if (cameraAligned) {
            cameraTurnPower = 0;
            if (cameraAlignedSinceNanos == 0) {
                cameraAlignedSinceNanos = System.nanoTime();
            }
            cameraStatus = "Aligned to target " + cameraTargetId;
            return;
        }

        cameraAlignedSinceNanos = 0;
        double turn = errorX * RobotConfig.CAMERA_TURN_GAIN;
        if (Math.abs(turn) > 0 && Math.abs(turn) < RobotConfig.CAMERA_MIN_TURN_POWER) {
            turn = Math.copySign(RobotConfig.CAMERA_MIN_TURN_POWER, turn);
        }
        cameraTurnPower = Math.max(-RobotConfig.CAMERA_MAX_TURN_POWER,
                Math.min(RobotConfig.CAMERA_MAX_TURN_POWER, turn));
        cameraStatus = "Aligning to target " + cameraTargetId;
    }

    private boolean hasFreshCameraObservation() {
        return cameraTargetId == RobotConfig.CAMERA_TARGET_ID
                && cameraObservationNanos != 0
                && System.nanoTime() - cameraObservationNanos
                <= RobotConfig.CAMERA_OBSERVATION_MAX_AGE_MS * 1_000_000L;
    }

    private void driveFieldRelative(
            double fieldRight, double fieldForward, double turn, double headingDegrees) {
        double heading = Math.toRadians(headingDegrees);
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double robotForward = fieldForward * cos - fieldRight * sin;
        double robotRight = (fieldRight * cos + fieldForward * sin)
                * RobotConfig.STRAFE_CORRECTION;
        driveRobotRelative(robotForward, robotRight, turn);
    }

    private void driveRobotRelative(double forward, double right, double turn) {
        double fl = forward + right + turn;
        double fr = forward - right - turn;
        double bl = forward - right + turn;
        double br = forward + right - turn;
        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }
        frontLeftPower = fl;
        frontRightPower = fr;
        backLeftPower = bl;
        backRightPower = br;
        robot.setDrivePower(fl, fr, bl, br);
    }

    private void resetCameraState() {
        cameraAligned = false;
        cameraAlignedSinceNanos = 0;
        lastCameraPollNanos = 0;
        cameraObservationNanos = 0;
        cameraTargetId = -1;
        cameraTargetX = Double.NaN;
        cameraTurnPower = 0;
        cameraStatus = cameraConnectionStatus();
    }

    private String cameraConnectionStatus() {
        if (robot == null || robot.camera == null) {
            return "Not configured";
        }
        return robot.cameraConnected ? "Connected" : "Not connected";
    }

    private void updateTelemetry(
            boolean reverseEverything,
            boolean outtakeIntake,
            boolean gateOpen,
            boolean cameraAlignActive) {
        double heading = robot.getHeadingDegrees();
        double frontActual = robot.frontShooter.getVelocity();
        double backActual = robot.backShooter.getVelocity();
        double frontTarget = shooterEnabled
                ? RobotConfig.FRONT_SHOOTER_TARGET_VELOCITY
                * (reverseEverything ? -1 : 1) : 0;
        double backTarget = shooterEnabled
                ? RobotConfig.BACK_SHOOTER_TARGET_VELOCITY
                * (reverseEverything ? -1 : 1) : 0;
        boolean shooterReady = shooterEnabled
                && Math.abs(frontTarget - frontActual)
                <= RobotConfig.SHOOTER_READY_TOLERANCE
                && Math.abs(backTarget - backActual)
                <= RobotConfig.SHOOTER_READY_TOLERANCE;

        telemetry.addData("Heading", "%.1f deg", heading);
        telemetry.addData("Field forward offset", "%.1f deg",
                RobotConfig.FIELD_FORWARD_HEADING_DEGREES);
        telemetry.addData("Shooter enabled", shooterEnabled);
        telemetry.addData("Shooter ready", shooterReady);
        telemetry.addData("Camera", cameraStatus);
        telemetry.addData("Camera alignment", cameraAlignActive
                ? (cameraAligned ? "ALIGNED" : "ALIGNING") : "INACTIVE");
        telemetry.addData("Camera target ID / X", cameraTargetId < 1
                ? "No target"
                : cameraTargetId + " / " + cameraTargetX);
        telemetry.addData("Gate", gateOpen ? "OPEN" : "BLOCKING");
        telemetry.addData("Ramp positions", "%.3f / %.3f",
                robot.rampLeft.getPosition(), robot.rampRight.getPosition());
        telemetry.addData("Front shooter", "target %.0f | actual %.0f | error %.0f",
                frontTarget, frontActual, frontTarget - frontActual);
        telemetry.addData("Back shooter", "target %.0f | actual %.0f | error %.0f",
                backTarget, backActual, backTarget - backActual);
        telemetry.addData("Intake", "target %.0f | actual %.0f",
                intakeTargetVelocity, robot.intake.getVelocity());
        telemetry.addData("Indexer", "target %.0f | actual %.0f",
                indexerTargetVelocity, robot.indexer.getVelocity());
        telemetry.addData("Outtake intake", outtakeIntake);
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Heading Degrees", heading);
        packet.put("Field Forward Heading Degrees",
                RobotConfig.FIELD_FORWARD_HEADING_DEGREES);
        packet.put("Drive Front Left Power", frontLeftPower);
        packet.put("Drive Front Right Power", frontRightPower);
        packet.put("Drive Back Left Power", backLeftPower);
        packet.put("Drive Back Right Power", backRightPower);
        packet.put("Front Shooter Target Velocity", frontTarget);
        packet.put("Front Shooter Actual Velocity", frontActual);
        packet.put("Front Shooter Velocity Error", frontTarget - frontActual);
        packet.put("Back Shooter Target Velocity", backTarget);
        packet.put("Back Shooter Actual Velocity", backActual);
        packet.put("Back Shooter Velocity Error", backTarget - backActual);
        packet.put("Shooter Ready", shooterReady ? 1 : 0);
        packet.put("Shooter P", RobotConfig.SHOOTER_P);
        packet.put("Shooter I", RobotConfig.SHOOTER_I);
        packet.put("Shooter D", RobotConfig.SHOOTER_D);
        packet.put("Shooter F", RobotConfig.SHOOTER_F);
        packet.put("Intake Target Velocity", intakeTargetVelocity);
        packet.put("Intake Actual Velocity", robot.intake.getVelocity());
        packet.put("Indexer Target Velocity", indexerTargetVelocity);
        packet.put("Indexer Actual Velocity", robot.indexer.getVelocity());
        packet.put("Gate Open", gateOpen ? 1 : 0);
        packet.put("Gate Position", robot.gate.getPosition());
        packet.put("Ramp Left Position", robot.rampLeft.getPosition());
        packet.put("Ramp Right Position", robot.rampRight.getPosition());
        packet.put("Camera Connected", robot.cameraConnected ? 1 : 0);
        packet.put("Camera Target ID", cameraTargetId);
        packet.put("Camera Target X", cameraTargetX);
        packet.put("Camera Observation Age Ms", cameraObservationNanos == 0
                ? -1 : (System.nanoTime() - cameraObservationNanos) / 1_000_000.0);
        packet.put("Camera Aligned", cameraAligned ? 1 : 0);
        packet.put("Camera Turn Power", cameraTurnPower);
        packet.put("Camera Status", cameraStatus);
        packet.put("Shooter Enabled", shooterEnabled ? 1 : 0);
        packet.put("Reverse Everything", reverseEverything ? 1 : 0);
        dashboard.sendTelemetryPacket(packet);
    }
}
