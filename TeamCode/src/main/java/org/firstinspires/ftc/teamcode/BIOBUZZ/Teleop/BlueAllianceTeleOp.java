package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Competition TeleOp, BLUE alliance. All the code is in AllianceTeleOpBase.
 * Blue is the RED setup mirrored across the field's center line x = 72:
 * start corner (144 - 8.875, 8.875) facing 180 deg, and field-centric drive turned 180 deg.
 * CHECK ON THE ROBOT that this matches where blue robots really start and where the blue drivers stand.
 */
@TeleOp(name = "Blue TeleOp", group = "Competition")
public class BlueAllianceTeleOp extends AllianceTeleOpBase {

    @Override
    protected String allianceName() {
        return "BLUE";
    }

    @Override
    protected double hiveX() {
        return 85.0; // blue HIVE cells (as in TurretTrackingLL)
    }

    @Override
    protected Pose cornerStartPose() {
        return new Pose(144 - 8.875, 8.875, Math.toRadians(180)); // red corner mirrored
    }

    @Override
    protected double driverHeadingOffsetRadians() {
        return Math.PI; // mirrored: "stick forward" points the other way across the field
    }
}
