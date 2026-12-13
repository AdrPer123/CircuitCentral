package org.firstinspires.ftc.teamcode.BIOBUZZ.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * RED AUTO, park only: starts flush in the far corner of our side wall and drives straight to PARK. No shooting.
 * All the code is in AllianceAutoBase (parkOnly()).
 */
@Autonomous(name = "Red Auto Park Only", group = "Competition", preselectTeleOp = "Red TeleOp")
public class RedAutoPark extends AllianceAutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected boolean parkOnly() {
        return true;
    }
}
