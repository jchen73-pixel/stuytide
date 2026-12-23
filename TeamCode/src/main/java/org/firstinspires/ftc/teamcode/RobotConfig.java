package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class RobotConfig {
    public static double FIELD_FORWARD_HEADING_DEGREES = 0;
    public static double STRAFE_CORRECTION = 1.1;
    public static double DRIVE_SPEED_GAIN = 1.2;
    public static double DRIVE_TURN_GAIN = 1.2;

    public static double FRONT_SHOOTER_TARGET_VELOCITY = 2050;
    public static double BACK_SHOOTER_TARGET_VELOCITY = 2050;
    public static double SHOOTER_P = 40;
    public static double SHOOTER_I = 0;
    public static double SHOOTER_D = 0;
    public static double SHOOTER_F = 12.5;
    public static double SHOOTER_READY_TOLERANCE = 100;

    public static double INTAKE_TARGET_VELOCITY = 2800;
    public static double INDEXER_TARGET_VELOCITY = 2800;

    public static double RAMP_LEFT_OPEN_POSITION = 0.9;
    public static double RAMP_LEFT_CLOSED_POSITION = 0.27;
    public static double RAMP_RIGHT_OPEN_POSITION = 1.0;
    public static double RAMP_RIGHT_CLOSED_POSITION = 0.43;
    public static double GATE_BLOCKING_POSITION = 0.172;
    public static double GATE_OPEN_POSITION = 0.038;

    public static double CAMERA_TURN_GAIN = 0.006;
    public static double CAMERA_MIN_TURN_POWER = 0.2;
    public static double CAMERA_MAX_TURN_POWER = 0.45;
    public static int CAMERA_CENTER_X = 120;
    public static int CAMERA_WANTED_X = 120;
    public static int CAMERA_CENTER_TOLERANCE = 10;
    public static int CAMERA_GATE_DELAY_MS = 400;
    public static int CAMERA_POLL_INTERVAL_MS = 50;
    public static int CAMERA_OBSERVATION_MAX_AGE_MS = 250;
    public static int CAMERA_TARGET_ID = 0;
    public static int CAMERA_TAG_COLOR = 0; // 0 = red (1-8), 1 = blue (9-16)

    public static double COUNTS_PER_INCH = 537.7 / (4.0 * Math.PI);
    public static double AUTO_STRAFE_CORRECTION = 1.1;
    public static double TURN_TOLERANCE_DEGREES = 1.5;
    public static double TURN_MAX_POWER = 0.30;
    public static double TURN_MIN_POWER = 0.07;
    public static double TURN_SLOWDOWN_DEGREES = 25.0;
    public static double MOVE_TIMEOUT_SECONDS = 8.0;
    public static double TURN_TIMEOUT_SECONDS = 4.0;
    public static int CAMERA_ALIGNMENT_TIMEOUT_MS = 2000;

    private RobotConfig() {
    }

    public static String validationError() {
        if (!finite(FIELD_FORWARD_HEADING_DEGREES)
                || !inRange(STRAFE_CORRECTION, 0.01, 3)
                || !inRange(DRIVE_SPEED_GAIN, 0, 2)
                || !inRange(DRIVE_TURN_GAIN, 0, 2)) {
            return "Invalid drive configuration";
        }
        if (!inRange(FRONT_SHOOTER_TARGET_VELOCITY, 0, 6000)
                || !inRange(BACK_SHOOTER_TARGET_VELOCITY, 0, 6000)
                || !inRange(SHOOTER_P, 0, 10000)
                || !inRange(SHOOTER_I, 0, 10000)
                || !inRange(SHOOTER_D, 0, 10000)
                || !inRange(SHOOTER_F, 0, 10000)
                || !inRange(SHOOTER_READY_TOLERANCE, 0, 6000)
                || !inRange(INTAKE_TARGET_VELOCITY, 0, 6000)
                || !inRange(INDEXER_TARGET_VELOCITY, 0, 6000)) {
            return "Invalid motor or shooter configuration";
        }
        if (!servoPosition(RAMP_LEFT_OPEN_POSITION)
                || !servoPosition(RAMP_LEFT_CLOSED_POSITION)
                || !servoPosition(RAMP_RIGHT_OPEN_POSITION)
                || !servoPosition(RAMP_RIGHT_CLOSED_POSITION)
                || !servoPosition(GATE_BLOCKING_POSITION)
                || !servoPosition(GATE_OPEN_POSITION)) {
            return "Servo positions must be between 0 and 1";
        }
        if (!inRange(CAMERA_TURN_GAIN, 0, 1)
                || !inRange(CAMERA_MIN_TURN_POWER, 0, 1)
                || !inRange(CAMERA_MAX_TURN_POWER, 0, 1)
                || CAMERA_MIN_TURN_POWER > CAMERA_MAX_TURN_POWER
                || CAMERA_CENTER_TOLERANCE < 0
                || CAMERA_GATE_DELAY_MS < 0
                || CAMERA_POLL_INTERVAL_MS <= 0
                || CAMERA_OBSERVATION_MAX_AGE_MS <= 0
                || CAMERA_TARGET_ID < 0 || CAMERA_TARGET_ID > 16
                || CAMERA_WANTED_X < 0 || CAMERA_WANTED_X > 320
                || CAMERA_TAG_COLOR < 0 || CAMERA_TAG_COLOR > 1) {
            return "Invalid camera configuration";
        }
        if (!inRange(COUNTS_PER_INCH, 0.01, 10000)
                || !inRange(AUTO_STRAFE_CORRECTION, 0.01, 3)
                || !inRange(TURN_TOLERANCE_DEGREES, 0.01, 45)
                || !inRange(TURN_MAX_POWER, 0.01, 1)
                || !inRange(TURN_MIN_POWER, 0.01, TURN_MAX_POWER)
                || !inRange(TURN_SLOWDOWN_DEGREES, TURN_TOLERANCE_DEGREES, 180)
                || !inRange(MOVE_TIMEOUT_SECONDS, 0.1, 30)
                || !inRange(TURN_TIMEOUT_SECONDS, 0.1, 30)
                || CAMERA_ALIGNMENT_TIMEOUT_MS < 0) {
            return "Invalid autonomous configuration";
        }
        return null;
    }

    private static boolean servoPosition(double value) {
        return inRange(value, 0, 1);
    }

    private static boolean inRange(double value, double minimum, double maximum) {
        return finite(value) && value >= minimum && value <= maximum;
    }

    private static boolean finite(double value) {
        return Double.isFinite(value);
    }
}
