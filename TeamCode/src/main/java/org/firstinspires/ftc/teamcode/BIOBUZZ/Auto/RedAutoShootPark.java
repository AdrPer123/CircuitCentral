package org.firstinspires.ftc.teamcode.BIOBUZZ.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * RED AUTO, safe version: same start as Red Auto, shoots the 4 pre-loads at SHOOT_A, then parks.
 * No GARDEN pickup, no second volley. All the code is in AllianceAutoBase.
 */
@Autonomous(name = "Red Auto Shoot+Park", group = "Competition", preselectTeleOp = "Red TeleOp")
public class RedAutoShootPark extends AllianceAutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected boolean shootThenParkOnly() {
        return true;
    }
}
