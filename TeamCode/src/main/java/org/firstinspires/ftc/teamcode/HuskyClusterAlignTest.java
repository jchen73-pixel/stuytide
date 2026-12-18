package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Husky Cluster Align Test", group = "Test")
public class HuskyClusterAlignTest extends LinearOpMode {

    private static final double TAG_SPACING_TO_WIDTH_RATIO = 1.38;
    private static final double DEGREES_PER_PIXEL = 0.17;
    private static final double TURN_KP = 0.025;
    private static final double HEADING_TOLERANCE_DEG = 1.5;
    private static final int MIN_TAG_WIDTH_PX = 18;
    private static final long DASHBOARD_INTERVAL_MS = 50;

    private enum AlignState {
        COARSE_SCAN,
        COARSE_TURN,
        FINE_SCAN,
        FINE_TURN,
        DONE
    }

    private static class ClusterReading {
        final double centerX;
        final int tagCount;

        ClusterReading(double centerX, int tagCount) {
            this.centerX = centerX;
            this.tagCount = tagCount;
        }
    }

    private RobotHardware robot;
    private HuskyLens huskyLens;
    private FtcDashboard dashboard;
    private AlignState state = AlignState.COARSE_SCAN;
    private boolean shooterEnabled = true;
    private boolean previousDpadUp;
    private boolean previousDpadDown;
    private boolean previousAlignButton;
    private boolean previousRetestButton;
    private double frontLeftPower;
    private double frontRightPower;
    private double backLeftPower;
    private double backRightPower;
    private double intakeTargetVelocity;
    private double indexerTargetVelocity;
    private double lockedCenterX = 160.0;
    private int lockedTagCount;
    private int steadyFrames;
    private double previousCenterX = -1;
    private double targetHeadingDeg;
    private long alignedSinceNanos;

    @Override
    public void runOpMode() {
        robot = new RobotHardware();
        robot.initialize(hardwareMap, false, false);
        huskyLens = hardwareMap.get(HuskyLens.class, "cam");
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);

        robot.imu.initialize(new com.qualcomm.robotcore.hardware.IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        dashboard = FtcDashboard.getInstance();
        dashboard.setTelemetryTransmissionInterval((int) DASHBOARD_INTERVAL_MS);
        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Hold R1 to align using the Husky cluster camera and feed after alignment.");
        telemetry.addLine("A re-tests alignment; either controller's Circle shoots manually.");
        telemetry.addLine("R2 closes ramps and runs intake/indexer; L1 runs intake/indexer.");
        telemetry.addLine("L2 outtakes intake; D-pad up resets yaw; down toggles shooter.");
        telemetry.addLine("D-pad right reverses mechanisms and opens gate/ramps.");
        telemetry.update();

        waitForStart();
        robot.resetYaw();
        ElapsedTime pollTimer = new ElapsedTime();
        pollTimer.reset();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !previousDpadUp) {
                robot.resetYaw();
            }
            previousDpadUp = gamepad1.dpad_up;
            if (gamepad1.dpad_down && !previousDpadDown) {
                shooterEnabled = !shooterEnabled;
            }
            previousDpadDown = gamepad1.dpad_down;

            boolean alignmentActive = gamepad1.right_bumper;
            boolean retestPressed = gamepad1.a && !previousRetestButton;
            if ((alignmentActive && !previousAlignButton) || retestPressed) {
                resetAlignment();
                pollTimer.reset();
            }
            previousAlignButton = alignmentActive;
            previousRetestButton = gamepad1.a;

            double currentHeading = robot.imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.DEGREES);
            double alignmentTurn = alignmentActive
                    ? updateAlignment(currentHeading, pollTimer) : 0;

            boolean reverseEverything = gamepad1.dpad_right;
            boolean manualShot = gamepad1.circle || gamepad2.circle;
            boolean runIntakeAndIndexer = gamepad1.right_trigger > 0.1
                    || gamepad1.left_bumper;
            boolean outtakeIntake = gamepad1.left_trigger > 0.1;

            driveFieldRelative(
                    gamepad1.left_stick_x * RobotConfig.DRIVE_SPEED_GAIN,
                    -gamepad1.left_stick_y * RobotConfig.DRIVE_SPEED_GAIN,
                    alignmentActive
                            ? -alignmentTurn
                            : gamepad1.right_stick_x * RobotConfig.DRIVE_TURN_GAIN,
                    robot.getHeadingDegrees());

            boolean alignedLongEnough = alignmentActive
                    && state == AlignState.DONE
                    && alignedSinceNanos != 0
                    && System.nanoTime() - alignedSinceNanos
                    >= RobotConfig.CAMERA_GATE_DELAY_MS * 1_000_000L;
            boolean shooting = manualShot || alignedLongEnough;
            boolean gateOpen = reverseEverything || shooting;
            boolean runIndexer = reverseEverything || shooting
                    || runIntakeAndIndexer || outtakeIntake;
            updateMechanisms(
                    reverseEverything, outtakeIntake,
                    runIntakeAndIndexer || shooting, runIndexer, gateOpen);

            boolean rampsClosed = !reverseEverything && gamepad1.right_trigger > 0.1;
            robot.setRampPositions(
                    rampsClosed ? RobotConfig.RAMP_LEFT_CLOSED_POSITION
                            : RobotConfig.RAMP_LEFT_OPEN_POSITION,
                    rampsClosed ? RobotConfig.RAMP_RIGHT_CLOSED_POSITION
                            : RobotConfig.RAMP_RIGHT_OPEN_POSITION);
            robot.applyShooterPidf();
            updateTelemetry(
                    reverseEverything, outtakeIntake, gateOpen,
                    alignmentActive, currentHeading, alignmentTurn);
        }

        robot.shutDown();
    }

    private void resetAlignment() {
        state = AlignState.COARSE_SCAN;
        steadyFrames = 0;
        previousCenterX = -1;
        alignedSinceNanos = 0;
        lockedTagCount = 0;
    }

    private double updateAlignment(double currentHeading, ElapsedTime pollTimer) {
        switch (state) {
            case COARSE_SCAN:
            case FINE_SCAN:
                if (pollTimer.milliseconds() >= 40) {
                    pollTimer.reset();
                    ClusterReading reading = getClusterReading();

                    if (reading != null) {
                        if (previousCenterX >= 0
                                && Math.abs(reading.centerX - previousCenterX) < 10.0) {
                            steadyFrames++;
                        } else {
                            steadyFrames = 1;
                        }
                        previousCenterX = reading.centerX;

                        int needed = reading.tagCount >= 2 ? 3 : 5;
                        if (state == AlignState.FINE_SCAN) {
                            needed = Math.max(2, needed - 1);
                        }

                        if (steadyFrames >= needed) {
                            lockedCenterX = reading.centerX;
                            lockedTagCount = reading.tagCount;
                            double pixelError = lockedCenterX - 160.0;
                            targetHeadingDeg = normalizeAngle(
                                    currentHeading - pixelError * DEGREES_PER_PIXEL);
                            steadyFrames = 0;
                            previousCenterX = -1;
                            state = state == AlignState.COARSE_SCAN
                                    ? AlignState.COARSE_TURN : AlignState.FINE_TURN;
                        }
                    } else if (steadyFrames > 0) {
                        steadyFrames--;
                    }
                }
                return 0;

            case COARSE_TURN:
            case FINE_TURN:
                double headingError = normalizeAngle(targetHeadingDeg - currentHeading);
                if (Math.abs(headingError) <= HEADING_TOLERANCE_DEG) {
                    if (state == AlignState.COARSE_TURN
                            && Math.abs(lockedCenterX - 160.0) > 6.0) {
                        state = AlignState.FINE_SCAN;
                    } else {
                        state = AlignState.DONE;
                        alignedSinceNanos = System.nanoTime();
                    }
                    return 0;
                }

                double turnPower = Range.clip(headingError * TURN_KP, -0.45, 0.45);
                if (Math.abs(turnPower) < 0.12) {
                    turnPower = Math.signum(turnPower) * 0.12;
                }
                return turnPower;

            case DONE:
                return 0;

            default:
                return 0;
        }
    }

    private ClusterReading getClusterReading() {
        HuskyLens.Block[] blocks = huskyLens.blocks();
        if (blocks == null || blocks.length == 0) {
            return null;
        }

        HuskyLens.Block[] bestById = new HuskyLens.Block[5];
        for (HuskyLens.Block block : blocks) {
            if (block.id >= 1 && block.id <= 4 && block.width >= MIN_TAG_WIDTH_PX
                    && (bestById[block.id] == null
                    || block.width > bestById[block.id].width)) {
                bestById[block.id] = block;
            }
        }

        double[] centerOffsetUnits = {0.0, +1.5, +0.5, -0.5, -1.5};
        double sumCenterX = 0;
        int count = 0;
        for (int id = 1; id <= 4; id++) {
            HuskyLens.Block block = bestById[id];
            if (block != null) {
                double estimatedCenter = block.x
                        + centerOffsetUnits[id] * block.width * TAG_SPACING_TO_WIDTH_RATIO;
                sumCenterX += estimatedCenter;
                count++;
            }
        }
        return count == 0 ? null : new ClusterReading(sumCenterX / count, count);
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

    private void updateTelemetry(
            boolean reverseEverything,
            boolean outtakeIntake,
            boolean gateOpen,
            boolean alignmentActive,
            double currentHeading,
            double alignmentTurn) {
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
                && Math.abs(frontTarget - frontActual) <= RobotConfig.SHOOTER_READY_TOLERANCE
                && Math.abs(backTarget - backActual) <= RobotConfig.SHOOTER_READY_TOLERANCE;

        telemetry.addData("Heading", "%.1f deg", heading);
        telemetry.addData("Shooter enabled", shooterEnabled);
        telemetry.addData("Shooter ready", shooterReady);
        telemetry.addData("Camera", "HuskyLens");
        telemetry.addData("Camera alignment", alignmentActive ? state : "INACTIVE");
        telemetry.addData("Locked cluster center / tags", "%.1f px / %d",
                lockedCenterX, lockedTagCount);
        telemetry.addData("Current / target yaw", "%.1f / %.1f deg",
                currentHeading, targetHeadingDeg);
        telemetry.addData("Alignment turn power", alignmentTurn);
        telemetry.addData("Gate", gateOpen ? "OPEN" : "BLOCKING");
        telemetry.addData("Ramp positions", "%.3f / %.3f",
                robot.rampLeft.getPosition(), robot.rampRight.getPosition());
        telemetry.addData("Front shooter", "target %.0f | actual %.0f",
                frontTarget, frontActual);
        telemetry.addData("Back shooter", "target %.0f | actual %.0f",
                backTarget, backActual);
        telemetry.addData("Intake", "target %.0f | actual %.0f",
                intakeTargetVelocity, robot.intake.getVelocity());
        telemetry.addData("Indexer", "target %.0f | actual %.0f",
                indexerTargetVelocity, robot.indexer.getVelocity());
        telemetry.addData("Outtake intake", outtakeIntake);
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Heading Degrees", heading);
        packet.put("Drive Front Left Power", frontLeftPower);
        packet.put("Drive Front Right Power", frontRightPower);
        packet.put("Drive Back Left Power", backLeftPower);
        packet.put("Drive Back Right Power", backRightPower);
        packet.put("Alignment State", state.name());
        packet.put("Cluster Center X", lockedCenterX);
        packet.put("Cluster Tag Count", lockedTagCount);
        packet.put("Current Heading Degrees", currentHeading);
        packet.put("Target Heading Degrees", targetHeadingDeg);
        packet.put("Alignment Turn Power", alignmentTurn);
        packet.put("Shooter Enabled", shooterEnabled ? 1 : 0);
        packet.put("Shooter Ready", shooterReady ? 1 : 0);
        packet.put("Intake Target Velocity", intakeTargetVelocity);
        packet.put("Indexer Target Velocity", indexerTargetVelocity);
        packet.put("Gate Open", gateOpen ? 1 : 0);
        packet.put("Gate Position", robot.gate.getPosition());
        packet.put("Ramp Left Position", robot.rampLeft.getPosition());
        packet.put("Ramp Right Position", robot.rampRight.getPosition());
        packet.put("Reverse Everything", reverseEverything ? 1 : 0);
        dashboard.sendTelemetryPacket(packet);
    }

    private double normalizeAngle(double degrees) {
        while (degrees > 180) {
            degrees -= 360;
        }
        while (degrees <= -180) {
            degrees += 360;
        }
        return degrees;
    }
}
