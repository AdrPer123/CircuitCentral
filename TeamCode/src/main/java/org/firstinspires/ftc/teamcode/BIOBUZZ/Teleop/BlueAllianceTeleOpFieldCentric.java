package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Blue TeleOp with FIELD-CENTRIC drive: stick forward = away from our drivers, whatever way the robot faces.
 * Everything else is the same as "Blue TeleOp" (robot-centric). Needs a correct heading: press Back in our
 * GARDEN corner if driving goes the wrong way.
 */
@TeleOp(name = "Blue TeleOp Field Centric", group = "Competition")
public class BlueAllianceTeleOpFieldCentric extends BlueAllianceTeleOp {
    @Override
    protected boolean fieldCentric() {
        return true;
    }
}
