package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "_37246_StuyTide_AutoTemplate", group = "Autos")
public class _37246_StuyTide_AutoTemplate extends AutoBase {
    @Override
    protected String routeName() {
        return "Autonomous Template";
    }

    @Override
    protected void runRoute() {
        setStartingRobotHeading(0.0);
        // Add route-specific actions here. Shared movement and mechanism
        // commands are provided by AutoBase.
    }
}
