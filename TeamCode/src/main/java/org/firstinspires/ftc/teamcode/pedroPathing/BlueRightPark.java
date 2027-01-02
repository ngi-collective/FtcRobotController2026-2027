package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BlueRight's start: parks in the LOADING ZONE at once, firing nothing. */
@Autonomous(name = "BlueRight Park", group = "Autonomous")
public class BlueRightPark extends AllianceAuto {
    public BlueRightPark() {
        super(BLUE, Start.BEHIND_LOWERED_CELL, Routine.PARK);
    }
}
