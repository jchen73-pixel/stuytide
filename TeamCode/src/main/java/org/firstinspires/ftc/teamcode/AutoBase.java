package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

public abstract class AutoBase extends LinearOpMode {
    protected RobotHardware robot;

    private final ElapsedTime elapsedTime = new ElapsedTime();
    private final ElapsedTime cameraPollTimer = new ElapsedTime();
    private FtcDashboard dashboard;
    private boolean shootersSpinning;
    private boolean shutdownComplete;
    private int targetEncoderCounts;
    private int frontRightTargetEncoderCounts;
    private int backLeftTargetEncoderCounts;
    private int backRightTargetEncoderCounts;
    private String currentStep = "Initializing";
    private String visionResult = "Not requested";
    private TagObservation latestObservation;

    protected abstract String routeName();

    protected abstract void runRoute() throws InterruptedException;

    @Override
    public final void runOpMode() throws InterruptedException {
        robot = new RobotHardware();
        robot.initialize(hardwareMap, true);
        dashboard = FtcDashboard.getInstance();
        dashboard.setTelemetryTransmissionInterval(50);
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Route", routeName());
        telemetry.addData("Field forward offset", "%.1f deg",
                RobotConfig.FIELD_FORWARD_HEADING_DEGREES);
        telemetry.addData("Camera", cameraStatus());
        telemetry.addLine("+Forward = away from drivers, +Right = drivers' right.");
        telemetry.update();
        updateAutoTelemetry();

        try {
            waitForStart();
            if (!opModeIsActive()) {
                return;
            }
            robot.resetYaw();
            elapsedTime.reset();
            currentStep = "Running " + routeName();
            runRoute();
        } finally {
            shutDown();
        }
    }

    protected void driveRobot(double forwardInches, double rightInches) {
        requireFinite(forwardInches, rightInches);
        requireValidConfig();
        if (!opModeIsActive()) {
            return;
        }

        double headingRadians = Math.toRadians(getHeadingDegrees());
        double sinHeading = Math.sin(headingRadians);
        double cosHeading = Math.cos(headingRadians);
        double robotForward = forwardInches * sinHeading + rightInches * cosHeading;
        double robotRight = rightInches * sinHeading - forwardInches * cosHeading;
        double strafe = robotRight * RobotConfig.AUTO_STRAFE_CORRECTION;
        double frontLeftInches = robotForward + strafe;
        double frontRightInches = robotForward - strafe;
        double backLeftInches = robotForward - strafe;
        double backRightInches = robotForward + strafe;
        double maxTravel = Math.max(
                Math.max(Math.abs(frontLeftInches), Math.abs(frontRightInches)),
                Math.max(Math.abs(backLeftInches), Math.abs(backRightInches)));
        if (maxTravel < 0.01) {
            currentStep = "Drive skipped (zero distance)";
            updateAutoTelemetry();
            return;
        }

        int frontLeftTarget = robot.frontLeft.getCurrentPosition()
                + toCounts(frontLeftInches);
        frontRightTargetEncoderCounts = robot.frontRight.getCurrentPosition()
                + toCounts(frontRightInches);
        backLeftTargetEncoderCounts = robot.backLeft.getCurrentPosition()
                + toCounts(backLeftInches);
        backRightTargetEncoderCounts = robot.backRight.getCurrentPosition()
                + toCounts(backRightInches);
        targetEncoderCounts = frontLeftTarget;
        robot.frontLeft.setTargetPosition(frontLeftTarget);
        robot.frontRight.setTargetPosition(frontRightTargetEncoderCounts);
        robot.backLeft.setTargetPosition(backLeftTargetEncoderCounts);
        robot.backRight.setTargetPosition(backRightTargetEncoderCounts);
        robot.setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.setDrivePower(
                Math.abs(frontLeftInches) / maxTravel,
                Math.abs(frontRightInches) / maxTravel,
                Math.abs(backLeftInches) / maxTravel,
                Math.abs(backRightInches) / maxTravel);

        currentStep = String.format(
                "Driving forward %.1f in, right %.1f in", forwardInches, rightInches);
        ElapsedTime timer = new ElapsedTime();
        try {
            while (opModeIsActive() && isDriveBusy()
                    && timer.seconds() < RobotConfig.MOVE_TIMEOUT_SECONDS) {
                requireValidConfig();
                updateAutoTelemetry();
                idle();
            }
            if (opModeIsActive() && isDriveBusy()) {
                currentStep = "Drive timed out";
            }
        } finally {
            stopDrive();
            robot.setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        updateAutoTelemetry();
    }

    protected void turnBy(double degrees) {
        requireFinite(degrees);
        requireValidConfig();
        if (!opModeIsActive()) {
            return;
        }

        double startHeading = getHeadingDegrees();
        double targetHeading = RobotHardware.normalizeDegrees(startHeading + degrees);
        double startError = RobotHardware.normalizeDegrees(targetHeading - startHeading);
        currentStep = String.format("Turning by %.1f deg", degrees);
        ElapsedTime timer = new ElapsedTime();
        try {
            while (opModeIsActive() && timer.seconds() < RobotConfig.TURN_TIMEOUT_SECONDS) {
                requireValidConfig();
                double heading = getHeadingDegrees();
                double error = RobotHardware.normalizeDegrees(targetHeading - heading);
                if (Math.abs(error) <= RobotConfig.TURN_TOLERANCE_DEGREES
                        || error * startError <= 0) {
                    break;
                }
                double turnPower = RobotConfig.TURN_MAX_POWER
                        * Math.min(1.0, Math.abs(error)
                        / RobotConfig.TURN_SLOWDOWN_DEGREES);
                turnPower = Math.max(RobotConfig.TURN_MIN_POWER, turnPower);
                setDrivePowers(0, 0, -Math.signum(error) * turnPower);
                updateAutoTelemetry();
                idle();
            }
            double remainingError =
                    RobotHardware.normalizeDegrees(targetHeading - getHeadingDegrees());
            if (opModeIsActive()
                    && Math.abs(remainingError) > RobotConfig.TURN_TOLERANCE_DEGREES
                    && timer.seconds() >= RobotConfig.TURN_TIMEOUT_SECONDS) {
                currentStep = "Turn timed out";
            }
        } finally {
            stopDrive();
        }
        updateAutoTelemetry();
    }

    protected void turnTo(double absoluteDegrees) {
        requireFinite(absoluteDegrees);
        turnBy(RobotHardware.normalizeDegrees(absoluteDegrees - getHeadingDegrees()));
    }

    protected void startLauncher() {
        requireValidConfig();
        if (!opModeIsActive()) {
            return;
        }
        robot.setShooterVelocity(
                RobotConfig.FRONT_SHOOTER_TARGET_VELOCITY,
                RobotConfig.BACK_SHOOTER_TARGET_VELOCITY);
        shootersSpinning = true;
        currentStep = "Launcher spinning";
        updateAutoTelemetry();
    }

    protected void stopLauncher() {
        robot.setShooterVelocity(0, 0);
        shootersSpinning = false;
        updateAutoTelemetry();
    }

    protected void shoot(long feedMs) {
        if (feedMs < 0) {
            throw new IllegalArgumentException("feedMs must not be negative");
        }
        requireValidConfig();
        if (!opModeIsActive()) {
            return;
        }

        boolean keepSpinning = shootersSpinning;
        startLauncher();
        try {
            currentStep = "Waiting for shooter readiness";
            ElapsedTime spinupTimer = new ElapsedTime();
            while (opModeIsActive()
                    && spinupTimer.milliseconds() < RobotConfig.SHOOTER_SPINUP_TIMEOUT_MS
                    && !isShooterReady()) {
                requireValidConfig();
                updateAutoTelemetry();
                idle();
            }
            if (!isShooterReady()) {
                currentStep = "Shooter not ready; feed skipped";
                updateAutoTelemetry();
                return;
            }

            currentStep = "Shooting";
            robot.gate.setPosition(RobotConfig.GATE_OPEN_POSITION);
            robot.intake.setVelocity(RobotConfig.INTAKE_TARGET_VELOCITY);
            robot.indexer.setVelocity(RobotConfig.INDEXER_TARGET_VELOCITY);
            waitMs(feedMs);
        } finally {
            robot.gate.setPosition(RobotConfig.GATE_BLOCKING_POSITION);
            robot.intake.setVelocity(0);
            robot.indexer.setVelocity(0);
            if (!keepSpinning) {
                stopLauncher();
            }
        }
        currentStep = "Shot complete";
        updateAutoTelemetry();
    }

    protected void startIntake(double power) {
        if (!Double.isFinite(power) || power < -1 || power > 1) {
            throw new IllegalArgumentException("power must be between -1.0 and 1.0");
        }
        requireValidConfig();
        if (opModeIsActive()) {
            robot.intake.setVelocity(power * RobotConfig.INTAKE_TARGET_VELOCITY);
            currentStep = power < 0 ? "Outtaking" : "Intaking";
            updateAutoTelemetry();
        }
    }

    protected void stopIntake() {
        robot.intake.setVelocity(0);
        currentStep = "Intake stopped";
        updateAutoTelemetry();
    }

    protected void startIndexer() {
        requireValidConfig();
        if (opModeIsActive()) {
            robot.indexer.setVelocity(RobotConfig.INDEXER_TARGET_VELOCITY);
            currentStep = "Indexer spinning";
            updateAutoTelemetry();
        }
    }

    protected void stopIndexer() {
        robot.indexer.setVelocity(0);
        currentStep = "Indexer stopped";
        updateAutoTelemetry();
    }

    protected void setRampClosed(boolean closed) {
        setRampPositions(
                closed ? RobotConfig.RAMP_LEFT_CLOSED_POSITION
                        : RobotConfig.RAMP_LEFT_OPEN_POSITION,
                closed ? RobotConfig.RAMP_RIGHT_CLOSED_POSITION
                        : RobotConfig.RAMP_RIGHT_OPEN_POSITION);
    }

    protected void setRampPositions(double leftPosition, double rightPosition) {
        if (!inUnitRange(leftPosition) || !inUnitRange(rightPosition)) {
            throw new IllegalArgumentException("ramp positions must be between 0.0 and 1.0");
        }
        if (opModeIsActive()) {
            robot.setRampPositions(leftPosition, rightPosition);
        }
    }

    protected boolean alignToTag(int targetId, long timeoutMs) {
        if (timeoutMs < 0) {
            throw new IllegalArgumentException("timeoutMs must not be negative");
        }
        requireValidConfig();
        if (targetId == 0) {
            targetId = RobotConfig.CAMERA_TARGET_ID;
        }
        if (targetId < 1 || targetId > 16 || !robot.cameraConnected) {
            visionResult = targetId < 1 || targetId > 16
                    ? "Skipped: target ID is not configured"
                    : "Skipped: camera unavailable";
            currentStep = visionResult;
            updateAutoTelemetry();
            return false;
        }

        ElapsedTime timer = new ElapsedTime();
        cameraPollTimer.reset();
        latestObservation = null;
        visionResult = "Searching for tag " + targetId;
        currentStep = "Aligning to tag " + targetId;
        try {
            while (opModeIsActive() && timer.milliseconds() < timeoutMs) {
                requireValidConfig();
                if (cameraPollTimer.milliseconds() >= RobotConfig.CAMERA_POLL_INTERVAL_MS) {
                    cameraPollTimer.reset();
                    latestObservation = findTag(targetId);
                }
                if (latestObservation == null) {
                    visionResult = "No target; route may continue on fixed path";
                    stopDrive();
                } else {
                    double errorX = RobotConfig.CAMERA_CENTER_X - latestObservation.x;
                    if (Math.abs(errorX) <= RobotConfig.CAMERA_CENTER_TOLERANCE) {
                        visionResult = "Aligned to tag " + targetId;
                        stopDrive();
                        updateAutoTelemetry();
                        return true;
                    }
                    double turn = boundedCameraTurn(errorX);
                    setDrivePowers(0, 0, turn);
                    visionResult = "Aligning to tag " + targetId;
                }
                updateAutoTelemetry();
                idle();
            }
        } finally {
            stopDrive();
        }
        visionResult = "Alignment timed out; use fixed route";
        currentStep = visionResult;
        updateAutoTelemetry();
        return false;
    }

    protected boolean alignToTag(int targetId) {
        return alignToTag(targetId, RobotConfig.CAMERA_ALIGNMENT_TIMEOUT_MS);
    }

    protected void waitMs(long ms) {
        if (ms < 0) {
            throw new IllegalArgumentException("ms must not be negative");
        }
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            updateAutoTelemetry();
            idle();
        }
    }

    protected double getHeadingDegrees() {
        return robot.getHeadingDegrees();
    }

    protected void updateAutoTelemetry() {
        if (robot == null || dashboard == null) {
            return;
        }
        double heading = getHeadingDegrees();
        telemetry.addData("Route", routeName());
        telemetry.addData("Step", currentStep);
        telemetry.addData("Elapsed", "%.1f s", elapsedTime.seconds());
        telemetry.addData("Heading", "%.1f deg", heading);
        telemetry.addData("Camera", cameraStatus());
        telemetry.addData("Drive encoder target", targetEncoderCounts);
        telemetry.addData("Front shooter", "%.0f / %.0f",
                RobotConfig.FRONT_SHOOTER_TARGET_VELOCITY,
                robot.frontShooter.getVelocity());
        telemetry.addData("Back shooter", "%.0f / %.0f",
                RobotConfig.BACK_SHOOTER_TARGET_VELOCITY,
                robot.backShooter.getVelocity());
        telemetry.addData("Vision", visionResult);
        telemetry.addData("Tag ID / X", latestObservation == null
                ? "No target"
                : latestObservation.id + " / " + latestObservation.x);
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Route", routeName());
        packet.put("Drive Step", currentStep);
        packet.put("Elapsed Seconds", elapsedTime.seconds());
        packet.put("Heading Degrees", heading);
        packet.put("Target Encoder Counts", targetEncoderCounts);
        packet.put("Front Left Target Encoder", targetEncoderCounts);
        packet.put("Front Right Target Encoder", frontRightTargetEncoderCounts);
        packet.put("Back Left Target Encoder", backLeftTargetEncoderCounts);
        packet.put("Back Right Target Encoder", backRightTargetEncoderCounts);
        packet.put("Front Left Encoder", robot.frontLeft.getCurrentPosition());
        packet.put("Front Right Encoder", robot.frontRight.getCurrentPosition());
        packet.put("Back Left Encoder", robot.backLeft.getCurrentPosition());
        packet.put("Back Right Encoder", robot.backRight.getCurrentPosition());
        packet.put("Front Shooter Target Velocity",
                RobotConfig.FRONT_SHOOTER_TARGET_VELOCITY);
        packet.put("Front Shooter Actual Velocity", robot.frontShooter.getVelocity());
        packet.put("Back Shooter Target Velocity",
                RobotConfig.BACK_SHOOTER_TARGET_VELOCITY);
        packet.put("Back Shooter Actual Velocity", robot.backShooter.getVelocity());
        packet.put("Shooter Ready", isShooterReady() ? 1 : 0);
        packet.put("Intake Actual Velocity", robot.intake.getVelocity());
        packet.put("Indexer Actual Velocity", robot.indexer.getVelocity());
        packet.put("Gate Position", robot.gate.getPosition());
        packet.put("Ramp Left Position", robot.rampLeft.getPosition());
        packet.put("Ramp Right Position", robot.rampRight.getPosition());
        packet.put("Camera Connected", robot.cameraConnected ? 1 : 0);
        packet.put("Camera Status", cameraStatus());
        packet.put("Camera Target ID", latestObservation == null
                ? RobotConfig.CAMERA_TARGET_ID : latestObservation.id);
        packet.put("Camera Target X", latestObservation == null
                ? Double.NaN : latestObservation.x);
        packet.put("Camera Alignment Result", visionResult);
        dashboard.sendTelemetryPacket(packet);
    }

    protected void shutDown() {
        if (shutdownComplete || robot == null) {
            return;
        }
        shutdownComplete = true;
        currentStep = "Stopped";
        robot.shutDown();
        shootersSpinning = false;
        if (dashboard != null) {
            updateAutoTelemetry();
        }
    }

    private boolean isShooterReady() {
        return Math.abs(robot.frontShooter.getVelocity()
                - RobotConfig.FRONT_SHOOTER_TARGET_VELOCITY)
                <= RobotConfig.SHOOTER_READY_TOLERANCE
                && Math.abs(robot.backShooter.getVelocity()
                - RobotConfig.BACK_SHOOTER_TARGET_VELOCITY)
                <= RobotConfig.SHOOTER_READY_TOLERANCE;
    }

    private TagObservation findTag(int targetId) {
        if (robot.camera == null || !robot.cameraConnected) {
            return null;
        }
        HuskyLens.Block[] blocks = robot.camera.blocks();
        TagObservation selected = null;
        int distanceFromCenter = Integer.MAX_VALUE;
        for (HuskyLens.Block block : blocks) {
            if (block.id == targetId
                    && Math.abs(block.x - RobotConfig.CAMERA_CENTER_X) < distanceFromCenter) {
                selected = new TagObservation(block.id, block.x);
                distanceFromCenter = Math.abs(block.x - RobotConfig.CAMERA_CENTER_X);
            }
        }
        return selected;
    }

    private double boundedCameraTurn(double errorX) {
        double turn = errorX * RobotConfig.CAMERA_TURN_GAIN;
        if (Math.abs(turn) > 0 && Math.abs(turn) < RobotConfig.CAMERA_MIN_TURN_POWER) {
            turn = Math.copySign(RobotConfig.CAMERA_MIN_TURN_POWER, turn);
        }
        return Math.max(-RobotConfig.CAMERA_MAX_TURN_POWER,
                Math.min(RobotConfig.CAMERA_MAX_TURN_POWER, turn));
    }

    private void setDrivePowers(double forward, double right, double turn) {
        double frontLeft = forward + right + turn;
        double frontRight = forward - right - turn;
        double backLeft = forward - right + turn;
        double backRight = forward + right - turn;
        double max = Math.max(Math.max(Math.abs(frontLeft), Math.abs(frontRight)),
                Math.max(Math.abs(backLeft), Math.abs(backRight)));
        if (max > 1) {
            frontLeft /= max;
            frontRight /= max;
            backLeft /= max;
            backRight /= max;
        }
        robot.setDrivePower(frontLeft, frontRight, backLeft, backRight);
    }

    private void stopDrive() {
        robot.setDrivePower(0, 0, 0, 0);
    }

    private boolean isDriveBusy() {
        return robot.frontLeft.isBusy() || robot.frontRight.isBusy()
                || robot.backLeft.isBusy() || robot.backRight.isBusy();
    }

    private String cameraStatus() {
        if (robot.camera == null) {
            return "Not configured";
        }
        return robot.cameraConnected ? "Connected" : "Not connected";
    }

    private static int toCounts(double inches) {
        double counts = inches * RobotConfig.COUNTS_PER_INCH;
        if (!Double.isFinite(counts) || counts < Integer.MIN_VALUE
                || counts > Integer.MAX_VALUE) {
            throw new IllegalArgumentException("Requested movement is too large");
        }
        return (int) Math.round(counts);
    }

    private static boolean inUnitRange(double value) {
        return Double.isFinite(value) && value >= 0 && value <= 1;
    }

    private static void requireFinite(double... values) {
        for (double value : values) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("Values must be finite numbers");
            }
        }
    }

    private static void requireValidConfig() {
        String error = RobotConfig.validationError();
        if (error != null) {
            throw new IllegalArgumentException(error);
        }
    }

    private static final class TagObservation {
        final int id;
        final int x;

        TagObservation(int id, int x) {
            this.id = id;
            this.x = x;
        }
    }
}
