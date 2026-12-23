package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "_37246_StuyTide_AutoShootGardenPark", group = "Autos")
public class _37246_StuyTide_AutoShootGardenPark extends AutoBase {
    @Override
    protected String routeName() {
        return "Shoot Garden Park";
    }

    @Override
    protected void runRoute() {
        setStartingRobotHeading(0.0);
        startLauncher();
        waitMs(500);
        shoot(1500);
        driveRobot(-48, -12);
        startIndexer();
        startIntake(1.0);
        driveRobot(-1, 14);
        waitMs(1000);
        driveRobot(15, -5);
        stopIndexer();
        stopIntake();
        driveRobot(-17, -77);
        driveRobot(2, 0);
        turnBy(90);
    }
}
