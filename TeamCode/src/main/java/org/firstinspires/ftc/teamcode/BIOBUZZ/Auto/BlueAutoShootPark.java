package org.firstinspires.ftc.teamcode.BIOBUZZ.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE AUTO, safe version: same start as Blue Auto, shoots the 4 pre-loads at SHOOT_A, then parks.
 * No GARDEN pickup, no second volley. All the code is in AllianceAutoBase.
 */
@Autonomous(name = "Blue Auto Shoot+Park", group = "Competition", preselectTeleOp = "Blue TeleOp")
public class BlueAutoShootPark extends AllianceAutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected boolean shootThenParkOnly() {
        return true;
    }
}
