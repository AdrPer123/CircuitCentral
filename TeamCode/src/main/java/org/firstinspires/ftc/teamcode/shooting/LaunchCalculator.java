package org.firstinspires.ftc.teamcode.shooting;

import com.pedropathing.geometry.Pose;

/**
 * Picks the launcher speed from how far the robot is from the HIVE.
 *
 * Farther away = spin the launcher faster. You fill in the table below by testing:
 * park the robot at a few distances, change the speed until POLLEN goes in every time,
 * and write down (distance, speed). Between two rows, the speed is blended in a straight line.
 * Closer than the first row uses the first speed; farther than the last row uses the last speed.
 *
 * Works for TeleOp too: give it the follower's pose and the aim point.
 */
public class LaunchCalculator {

    // ---- Tune this table on the real field -----------------------------------
    // { distance to the aim point in INCHES, launcher speed in TICKS/SEC }
    // Keep the rows in order of distance. These are STARTING GUESSES built around the old
    // fixed 1800 ticks/sec. Replace them with numbers you measured.
    private static final double[][] SPEED_TABLE = {
            { 24, 1500 },
            { 36, 1650 },
            { 48, 1800 },
            { 60, 1950 },
            { 72, 2100 },
            { 96, 2400 },
    };

    // Highest speed the launcher motor can really reach.
    // goBILDA 6000 RPM (28 ticks/rev) is about 2800 ticks/sec. Lower this for a slower motor.
    public static final double MAX_VELOCITY = 2800;

    // How close to the target speed the launcher must be before we feed (ticks/sec).
    public static final double AT_SPEED_TOLERANCE = 60;
    // ---------------------------------------------------------------------------

    private LaunchCalculator() {}

    /** Straight-line distance (inches) from the robot to the aim point. */
    public static double distance(Pose robot, double aimX, double aimY) {
        return Math.hypot(aimX - robot.getX(), aimY - robot.getY());
    }

    /** Launcher speed (ticks/sec) for a shot from this distance (inches). */
    public static double velocityForDistance(double inches) {
        double[][] t = SPEED_TABLE;
        if (inches <= t[0][0]) return clamp(t[0][1]);
        for (int i = 1; i < t.length; i++) {
            if (inches <= t[i][0]) {
                double fraction = (inches - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
                return clamp(t[i - 1][1] + fraction * (t[i][1] - t[i - 1][1]));
            }
        }
        return clamp(t[t.length - 1][1]);
    }

    /** Launcher speed (ticks/sec) for a shot from where the robot is now. */
    public static double velocityFor(Pose robot, double aimX, double aimY) {
        return velocityForDistance(distance(robot, aimX, aimY));
    }

    /**
     * Turret angle (degrees from its INIT direction) that points at the aim point.
     *
     * @param homeDeg  turret direction at INIT, relative to the robot front (0 = same way as intake)
     * @param limitDeg never ask for more than this many degrees either way (cable safety)
     */
    public static double turretAngleDeg(Pose robot, double aimX, double aimY,
                                        double homeDeg, double limitDeg) {
        double fieldAngle = Math.atan2(aimY - robot.getY(), aimX - robot.getX());
        double rel = Math.toDegrees(fieldAngle - robot.getHeading()) - homeDeg;
        rel = ((rel % 360) + 540) % 360 - 180; // wrap to [-180, 180)
        return Math.max(-limitDeg, Math.min(limitDeg, rel));
    }

    /** True when the launcher is close enough to its target speed to shoot. */
    public static boolean atSpeed(double actualVelocity, double targetVelocity) {
        return Math.abs(actualVelocity - targetVelocity) <= AT_SPEED_TOLERANCE;
    }

    private static double clamp(double v) {
        return Math.max(0, Math.min(MAX_VELOCITY, v));
    }
}
