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
        shoot(1500);
        waitMs(500);
        driveRobot(-48, -12);
        startIndexer();
        startIntake(1.0);
        waitMs(500);
        driveRobot(-1, 14);
        waitMs(1000);
        driveRobot(10, -5);
        stopIndexer();
        stopIntake();
        driveRobot(-12, -77);
        driveRobot(4, 0);
    }
}
