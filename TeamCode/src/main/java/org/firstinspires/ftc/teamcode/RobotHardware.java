package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.vision.TagVision;

final class RobotHardware {
    private static double preservedFieldHeadingDegrees = Double.NaN;

    DcMotorEx frontLeft;
    DcMotorEx frontRight;
    DcMotorEx backLeft;
    DcMotorEx backRight;
    DcMotorEx frontShooter;
    DcMotorEx backShooter;
    DcMotorEx intake;
    DcMotorEx indexer;
    Servo gate;
    Servo rampLeft;
    Servo rampRight;
    IMU imu;
    TagVision vision;

    private double safeGatePosition;
    private double safeLeftRampPosition;
    private double safeRightRampPosition;
    private double lastP = Double.NaN;
    private double lastI = Double.NaN;
    private double lastD = Double.NaN;
    private double lastF = Double.NaN;

    void initialize(HardwareMap hardwareMap, boolean autonomous) {
        initialize(hardwareMap, autonomous, true);
    }

    void initialize(HardwareMap hardwareMap, boolean autonomous, boolean initializeVision) {
        String configError = RobotConfig.validationError();
        if (configError != null) {
            throw new IllegalArgumentException(configError);
        }
        safeGatePosition = RobotConfig.GATE_BLOCKING_POSITION;
        safeLeftRampPosition = RobotConfig.RAMP_LEFT_OPEN_POSITION;
        safeRightRampPosition = RobotConfig.RAMP_RIGHT_OPEN_POSITION;

        frontLeft = hardwareMap.get(DcMotorEx.class, "front_left_motor");
        frontRight = hardwareMap.get(DcMotorEx.class, "front_right_motor");
        backLeft = hardwareMap.get(DcMotorEx.class, "back_left_motor");
        backRight = hardwareMap.get(DcMotorEx.class, "back_right_motor");
        frontShooter = hardwareMap.get(DcMotorEx.class, "front_shooter_motor");
        backShooter = hardwareMap.get(DcMotorEx.class, "back_shooter_motor");
        intake = hardwareMap.get(DcMotorEx.class, "intake_motor");
        indexer = hardwareMap.get(DcMotorEx.class, "indexer_motor");
        gate = hardwareMap.get(Servo.class, "gate_servo");
        rampLeft = hardwareMap.get(Servo.class, "ramp_left_servo");
        rampRight = hardwareMap.get(Servo.class, "ramp_right_servo");
        imu = hardwareMap.get(IMU.class, "imu");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        setDriveMode(autonomous
                ? DcMotor.RunMode.STOP_AND_RESET_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setDriveBrake();

        frontShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        backShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        indexer.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx motor : new DcMotorEx[]{
                frontShooter, backShooter, intake, indexer}) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(BRAKE);
        }
        rampLeft.setDirection(Servo.Direction.FORWARD);
        rampRight.setDirection(Servo.Direction.REVERSE);

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        applyShooterPidf();
        setSafePositions();
        stopMotors();

        if (initializeVision) {
            vision = new TagVision(hardwareMap);
        }
    }

    void setShooterVelocity(double frontVelocity, double backVelocity) {
        applyShooterPidf();
        frontShooter.setVelocity(frontVelocity);
        backShooter.setVelocity(backVelocity);
    }

    void applyShooterPidf() {
        if (RobotConfig.SHOOTER_P != lastP || RobotConfig.SHOOTER_I != lastI
                || RobotConfig.SHOOTER_D != lastD || RobotConfig.SHOOTER_F != lastF) {
            PIDFCoefficients coefficients = new PIDFCoefficients(
                    RobotConfig.SHOOTER_P, RobotConfig.SHOOTER_I,
                    RobotConfig.SHOOTER_D, RobotConfig.SHOOTER_F);
            frontShooter.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, coefficients);
            backShooter.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, coefficients);
            lastP = RobotConfig.SHOOTER_P;
            lastI = RobotConfig.SHOOTER_I;
            lastD = RobotConfig.SHOOTER_D;
            lastF = RobotConfig.SHOOTER_F;
        }
    }

    double getHeadingDegrees() {
        return normalizeDegrees(
                getYawDegrees() + RobotConfig.FIELD_FORWARD_HEADING_DEGREES);
    }

    double getYawDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    void resetYaw() {
        imu.resetYaw();
    }

    static synchronized void preserveFieldHeading(double headingDegrees) {
        preservedFieldHeadingDegrees = normalizeDegrees(headingDegrees);
    }

    static synchronized double consumePreservedFieldHeadingDegrees(double fallbackDegrees) {
        double preservedHeading = preservedFieldHeadingDegrees;
        preservedFieldHeadingDegrees = Double.NaN;
        return Double.isNaN(preservedHeading) ? fallbackDegrees : preservedHeading;
    }

    void setDrivePower(double frontLeftPower, double frontRightPower,
                       double backLeftPower, double backRightPower) {
        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
    }

    void setDriveMode(DcMotor.RunMode mode) {
        frontLeft.setMode(mode);
        frontRight.setMode(mode);
        backLeft.setMode(mode);
        backRight.setMode(mode);
    }

    void setDriveBrake() {
        frontLeft.setZeroPowerBehavior(BRAKE);
        frontRight.setZeroPowerBehavior(BRAKE);
        backLeft.setZeroPowerBehavior(BRAKE);
        backRight.setZeroPowerBehavior(BRAKE);
    }

    void setSafePositions() {
        gate.setPosition(safeGatePosition);
        setRampPositions(safeLeftRampPosition, safeRightRampPosition);
    }

    void setRampPositions(double leftPosition, double rightPosition) {
        rampLeft.setPosition(leftPosition);
        rampRight.setPosition(rightPosition);
    }

    void stopMotors() {
        setDrivePower(0, 0, 0, 0);
        frontShooter.setVelocity(0);
        backShooter.setVelocity(0);
        intake.setVelocity(0);
        indexer.setVelocity(0);
    }

    void shutDown() {
        stopMotors();
        setSafePositions();
    }

    static double normalizeDegrees(double degrees) {
        return ((degrees + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}
