package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "_37246_StuyTide_AutoShootParkFar", group = "Autos")
public class _37246_StuyTide_AutoShootParkFar extends AutoBase {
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
        waitMs(500);
        driveRobot(-24, 0);
        driveRobot(-24, -82);
        driveRobot(2, 0);
        turnBy(90);
    }
}
