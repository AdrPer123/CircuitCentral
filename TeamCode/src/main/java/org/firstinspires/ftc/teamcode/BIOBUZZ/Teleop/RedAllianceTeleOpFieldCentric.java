package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Red TeleOp with FIELD-CENTRIC drive: stick forward = away from our drivers, whatever way the robot faces.
 * Everything else is the same as "Red TeleOp" (robot-centric). Needs a correct heading: press Back in our
 * GARDEN corner if driving goes the wrong way.
 */
@TeleOp(name = "Red TeleOp Field Centric", group = "Competition")
public class RedAllianceTeleOpFieldCentric extends RedAllianceTeleOp {
    @Override
    protected boolean fieldCentric() {
        return true;
    }
}
