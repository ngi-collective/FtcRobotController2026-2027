package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RedLeft's start: parks in the LOADING ZONE at once, firing nothing. */
@Autonomous(name = "RedLeft Park", group = "Autonomous")
public class RedLeftPark extends AllianceAuto {
    public RedLeftPark() {
        super(RED, Start.FACING_RAISED_CELL, Routine.PARK);
    }
}
