package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "_37246_StuyTide_TeleopTagTest", group = "Test")
public class _37246_StuyTide_TeleopTagTest extends OpMode {
    private RobotHardware robot;

    @Override
    public void init() {
        robot = new RobotHardware();
        robot.initialize(hardwareMap, false);
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Camera", robot.vision.getConnectionStatus());
        telemetry.addLine("Hold R1 to rotate toward the selected AprilTag group.");
        telemetry.addLine("All other driver controls are ignored.");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.vision.reset();
    }

    @Override
    public void loop() {
        boolean alignRequested = gamepad1.right_bumper;
        robot.vision.updateGroupAlignment(alignRequested, RobotConfig.CAMERA_TAG_COLOR);

        double turnPower = alignRequested ? robot.vision.getTurnPower() : 0;
        robot.setDrivePower(turnPower, -turnPower, turnPower, -turnPower);

        telemetry.addData("Camera", robot.vision.getStatus());
        telemetry.addData("Alignment", alignRequested
                ? (robot.vision.isAligned() ? "ALIGNED" : "ALIGNING")
                : "INACTIVE");
        telemetry.addData("Target ID / X", robot.vision.getTargetId() < 1
                ? "No target"
                : robot.vision.getTargetId() + " / " + robot.vision.getTargetX());
        telemetry.addData("Tag group", robot.vision.getSelectedGroupStart() < 0
                ? "Not selected"
                : robot.vision.getSelectedGroupStart() + "-"
                + (robot.vision.getSelectedGroupStart() + 3));
        telemetry.addData("Detected tags (highest y first)", robot.vision.getDetectedTags());
        telemetry.addData("Turn power", turnPower);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.shutDown();
        }
    }
}
