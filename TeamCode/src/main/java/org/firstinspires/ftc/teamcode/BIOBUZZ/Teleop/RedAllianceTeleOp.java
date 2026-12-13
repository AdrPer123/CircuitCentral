package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Competition TeleOp, RED alliance. All the code is in AllianceTeleOpBase. */
@TeleOp(name = "Red TeleOp", group = "Competition")
public class RedAllianceTeleOp extends AllianceTeleOpBase {

    @Override
    protected String allianceName() {
        return "RED";
    }

    @Override
    protected double hiveX() {
        return 59.0; // red HIVE cells (as in TurretTrackingLL)
    }

    @Override
    protected Pose cornerStartPose() {
        return new Pose(8.875, 8.875, Math.toRadians(0)); // same corner as ShotDistanceTuner
    }

    @Override
    protected double driverHeadingOffsetRadians() {
        return 0; // same field-centric drive as ShotDistanceTuner
    }
}
