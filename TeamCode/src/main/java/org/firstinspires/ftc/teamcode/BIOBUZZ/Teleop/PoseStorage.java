package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.pedropathing.math.Pose;

/**
 * Hands the robot's position from AUTO to TeleOp.
 *
 * AUTO should set {@code PoseStorage.currentPose = follower.pose();} at the end (in stop()).
 * TeleOp uses it as its start pose, then clears it so a later practice run does not reuse an old one.
 * A static field survives between OpModes, but NOT an app restart, power cycle or new code install;
 * then TeleOp falls back to its alliance's start corner.
 */
public class PoseStorage {
    /** null = no AUTO pose available. */
    public static Pose currentPose = null;
}
