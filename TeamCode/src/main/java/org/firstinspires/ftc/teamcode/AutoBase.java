package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

public abstract class AutoBase extends LinearOpMode {
    private static final long AUTO_TELEMETRY_INTERVAL_NANOS = 50_000_000L;

    protected RobotHardware robot;

    private final ElapsedTime elapsedTime = new ElapsedTime();
    private FtcDashboard dashboard;
    private long lastAutoTelemetryNanos;
    private boolean shootersSpinning;
    private boolean shutdownComplete;
    private double startFieldHeadingDegrees;
    private int targetEncoderCounts;
    private int frontRightTargetEncoderCounts;
    private int backLeftTargetEncoderCounts;
    private int backRightTargetEncoderCounts;
    private String currentStep = "Initializing";
    private String visionResult = "Not requested";

    protected abstract String routeName();

    protected abstract void runRoute() throws InterruptedException;

    @Override
    public final void runOpMode() throws InterruptedException {
        robot = new RobotHardware();
        robot.initialize(hardwareMap, true);
        startFieldHeadingDegrees = RobotConfig.FIELD_FORWARD_HEADING_DEGREES;
        dashboard = FtcDashboard.getInstance();
        dashboard.setTelemetryTransmissionInterval(50);
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Route", routeName());
        telemetry.addData("Field forward offset", "%.1f deg",
                RobotConfig.FIELD_FORWARD_HEADING_DEGREES);
        telemetry.addData("Camera", robot.vision.getConnectionStatus());
        telemetry.addLine("+Forward = away from drivers, +Right = drivers' right.");
        telemetry.update();
        updateAutoTelemetry();

        boolean autonomousStarted = false;
        try {
            waitForStart();
            if (!opModeIsActive()) {
                return;
            }
            autonomousStarted = true;
            startFieldHeadingDegrees = RobotConfig.FIELD_FORWARD_HEADING_DEGREES;
            robot.resetYaw();
            elapsedTime.reset();
            currentStep = "Running " + routeName();
            runRoute();
        } finally {
            if (autonomousStarted) {
                RobotHardware.preserveFieldHeading(getHeadingDegrees());
            }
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
                updateAutoTelemetryIfDue();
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
                updateAutoTelemetryIfDue();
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
        if (targetId < 1 || targetId > 16 || !robot.vision.isConnected()) {
            visionResult = targetId < 1 || targetId > 16
                    ? "Skipped: target ID is not configured"
                    : "Skipped: camera unavailable";
            currentStep = visionResult;
            updateAutoTelemetry();
            return false;
        }

        ElapsedTime timer = new ElapsedTime();
        robot.vision.reset();
        visionResult = "Searching for tag " + targetId;
        currentStep = "Aligning to tag " + targetId;
        try {
            while (opModeIsActive() && timer.milliseconds() < timeoutMs) {
                requireValidConfig();
                robot.vision.updateAlignment(true, targetId);
                visionResult = robot.vision.getStatus();
                if (!robot.vision.hasFreshObservation()) {
                    visionResult = "No target; route may continue on fixed path";
                    stopDrive();
                } else if (robot.vision.isAligned()) {
                    visionResult = "Aligned to tag " + targetId;
                    stopDrive();
                    updateAutoTelemetry();
                    return true;
                } else {
                    setDrivePowers(0, 0, robot.vision.getTurnPower());
                }
                updateAutoTelemetryIfDue();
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
            updateAutoTelemetryIfDue();
            idle();
        }
    }

    protected double getHeadingDegrees() {
        return RobotHardware.normalizeDegrees(
                robot.getYawDegrees() + startFieldHeadingDegrees);
    }

    /** Sets this route's robot heading in the fixed field frame; 0 degrees is field-forward. */
    protected void setStartingRobotHeading(double headingDegrees) {
        requireFinite(headingDegrees);
        startFieldHeadingDegrees = RobotHardware.normalizeDegrees(headingDegrees);
        updateAutoTelemetry();
    }

    protected void updateAutoTelemetry() {
        if (robot == null || dashboard == null) {
            return;
        }
        lastAutoTelemetryNanos = System.nanoTime();
        double heading = getHeadingDegrees();
        telemetry.addData("Route", routeName());
        telemetry.addData("Step", currentStep);
        telemetry.addData("Elapsed", "%.1f s", elapsedTime.seconds());
        telemetry.addData("Heading", "%.1f deg", heading);
        telemetry.addData("Camera", robot.vision.getConnectionStatus());
        telemetry.addData("Drive encoder target", targetEncoderCounts);
        telemetry.addData("Front shooter", "%.0f / %.0f",
                RobotConfig.FRONT_SHOOTER_TARGET_VELOCITY,
                robot.frontShooter.getVelocity());
        telemetry.addData("Back shooter", "%.0f / %.0f",
                RobotConfig.BACK_SHOOTER_TARGET_VELOCITY,
                robot.backShooter.getVelocity());
        telemetry.addData("Vision", visionResult);
        telemetry.addData("Tag ID / X", robot.vision.getTargetId() < 1
                ? "No target"
                : robot.vision.getTargetId() + " / " + robot.vision.getTargetX());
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
        packet.put("Camera Connected", robot.vision.isConnected() ? 1 : 0);
        packet.put("Camera Status", robot.vision.getConnectionStatus());
        packet.put("Camera Target ID", robot.vision.getTargetId());
        packet.put("Camera Target X", robot.vision.getTargetX());
        packet.put("Camera Alignment Result", visionResult);
        dashboard.sendTelemetryPacket(packet);
    }

    private void updateAutoTelemetryIfDue() {
        long now = System.nanoTime();
        if (lastAutoTelemetryNanos == 0
                || now - lastAutoTelemetryNanos >= AUTO_TELEMETRY_INTERVAL_NANOS) {
            updateAutoTelemetry();
        }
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

}
