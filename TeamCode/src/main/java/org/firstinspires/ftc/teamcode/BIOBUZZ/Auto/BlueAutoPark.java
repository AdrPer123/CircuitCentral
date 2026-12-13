package org.firstinspires.ftc.teamcode.BIOBUZZ.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE AUTO, park only: starts flush in the far corner of our side wall and drives straight to PARK. No shooting.
 * All the code is in AllianceAutoBase (parkOnly()).
 */
@Autonomous(name = "Blue Auto Park Only", group = "Competition", preselectTeleOp = "Blue TeleOp")
public class BlueAutoPark extends AllianceAutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected boolean parkOnly() {
        return true;
    }
}
