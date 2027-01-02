package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BlueLeft's start: parks in the LOADING ZONE at once, firing nothing. */
@Autonomous(name = "BlueLeft Park", group = "Autonomous")
public class BlueLeftPark extends AllianceAuto {
    public BlueLeftPark() {
        super(BLUE, Start.FACING_RAISED_CELL, Routine.PARK);
    }
}
