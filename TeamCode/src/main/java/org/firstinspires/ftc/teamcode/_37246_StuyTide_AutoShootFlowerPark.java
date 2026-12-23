package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "_37246_StuyTide_AutoShootFlowerPark", group = "Autos")
public class _37246_StuyTide_AutoShootFlowerPark extends AutoBase {
    @Override
    protected String routeName() {
        return "Shoot Flower Park";
    }

    @Override
    protected void runRoute() {
        setStartingRobotHeading(180);
        startLauncher();
        waitMs(7000);
        shoot(1000);
        driveRobot(0, 15);
        driveRobot(-15, 0);
        setRampClosed(true);
        waitMs(500);
        driveRobot(0,-3);
        startIndexer();
        startIntake(1);
        driveRobot(0, -8);
        driveRobot(5, 0);
        driveRobot(-5, 0);
        driveRobot(0, 10);
        setRampClosed(false);
        driveRobot(18, 0);
        stopIndexer();
        driveRobot(0, -19);
        driveRobot(-5, 0);
        stopIntake();
        shoot(1250);
        driveRobot(0, 15);
        driveRobot(-47, 5);
        turnBy(-90);
    }
}
