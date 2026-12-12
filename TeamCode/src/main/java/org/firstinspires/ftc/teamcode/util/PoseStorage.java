package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.geometry.Pose;

/**
 * Hands the robot's position from autonomous to TeleOp.
 *
 * The auto writes here every loop. When TeleOp starts, it reads the pose back, so the robot
 * still knows where it is on the field (and the turret and launcher keep working) without
 * re-placing it. "static" values live as long as the Robot Controller app stays running;
 * restarting the app or power-cycling the robot clears them.
 */
public final class PoseStorage {
    /** Last known robot pose, or null if no auto has run since the app started. */
    public static Pose pose = null;
    /** Alliance of the last auto that ran. */
    public static boolean isBlue = false;

    private PoseStorage() {}
}
