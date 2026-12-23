package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "_37246_StuyTide_AutoSimpleLeftToRight", group = "Autos")
public class _37246_StuyTide_AutoSimpleLeftToRight extends AutoBase {
    @Override
    protected String routeName() {
        return "Move left to right 10 inches";
    }

    @Override
    protected void runRoute() {
        // Add route-specific actions here. Shared movement and mechanism
        // commands are provided by AutoBase.
        setStartingRobotHeading(0.0);
        driveRobot(0, 16);
        turnBy(90);
;    }
}
