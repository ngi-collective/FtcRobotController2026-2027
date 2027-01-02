package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RedRight's start: parks in the LOADING ZONE at once, firing nothing. */
@Autonomous(name = "RedRight Park", group = "Autonomous")
public class RedRightPark extends AllianceAuto {
    public RedRightPark() {
        super(RED, Start.BEHIND_LOWERED_CELL, Routine.PARK);
    }
}
