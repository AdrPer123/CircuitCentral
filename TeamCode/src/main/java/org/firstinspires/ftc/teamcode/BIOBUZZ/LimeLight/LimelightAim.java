package org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/**
 * Uses the Limelight to see the HIVE AprilTag and correct the shot.
 *
 * Robot version of tools/LimelightPosition.java (the laptop tool). Same math: the tag's
 * position in CAMERA space ([right, down, forward], metres), corrected with the numbers the
 * laptop tool's --fit / --tagsize-mm gave you, turned into a ground distance and an angle (tx).
 *
 * It helps score in three ways:
 *   1. DISTANCE: launcher speed comes from the distance the camera measures to the HIVE, not
 *      from odometry, so speed stays right even after odometry drifts or the robot gets bumped.
 *   2. AIM: the turret still aims from odometry (fast, works when no tag is visible), but the
 *      camera learns how far off that aim is ("aim bias") and corrects it.
 *   3. DON'T WASTE SHOTS: aimed() is false while the tag is visibly off-centre, so the
 *      auto/TeleOp holds the stopper closed until the turret is on target.
 *
 * Assumes the Limelight is mounted ON THE TURRET, looking where the launcher shoots
 * (that's how Daryn's TurretTrackingLL works: it turns the turret until tx is 0).
 *
 * No Limelight in the config? Everything falls back to odometry, exactly like before.
 */
public class LimelightAim {

    // ---- Tune these -----------------------------------------------------------
    public static final String NAME = "limelight";
    /** AprilTag pipeline on the Limelight (8 = the one AprilTagLimelightPoseTest uses). */
    public static final int PIPELINE = 8;
    /** Only use these tag IDs. Empty = any tag the pipeline reports. Put the HIVE tag IDs here. */
    public static final int[] HIVE_TAG_IDS = {};
    /** Ignore a camera result older than this (ms). */
    public static final long MAX_STALENESS_MS = 150;

    // Distance correction, from the laptop tool (tools/LimelightPosition.java):
    //   --fit "actual:reported,..."  prints  "actual = (reported - OFFSET) / SLOPE"  -> copy both.
    //   Only a tag-size error (--tagsize-mm)? Set SLOPE = 165.1 / real tag mm, OFFSET = 0.
    public static final double FIT_SLOPE = 1.0;
    public static final double FIT_OFFSET_CM = 0.0;

    /**
     * Added to the camera distance (lens to tag) so it matches the distance you tuned shots
     * against, e.g. ShotDistanceTuner's robot-centre-to-goal distance. Park the robot, compare
     * the two numbers, and put (tuner distance - camera distance) here.
     */
    public static final double DISTANCE_OFFSET_IN = 0.0;

    /**
     * Direction of tx vs turret angle. tx > 0 means the tag is RIGHT of the crosshair. The turret
     * angle goes UP when it turns counter-clockwise, so turning toward the tag is -tx: -1.
     * If the turret swings AWAY from the tag when it sees it, change this to +1.
     */
    public static final double TX_SIGN = -1;
    /** tx when the launcher points exactly at the hole (not 0 if the camera sits beside the launcher). */
    public static final double TX_TARGET_DEG = 0.0;
    /** Shoot only when |tx - TX_TARGET_DEG| is below this. */
    public static final double AIM_TOLERANCE_DEG = 2.5;
    /** How fast the aim bias follows the camera (0..1 per frame). Lower = smoother. */
    public static final double BIAS_SMOOTHING = 0.25;
    /** The bias can't grow past this (stops one bad frame from throwing the turret around). */
    public static final double MAX_BIAS_DEG = 25;
    /** Only learn the bias while the turret turns slower than this (camera lags while it swings). */
    public static final double MAX_TURRET_SPEED_DEG_S = 40;
    // ----------------------------------------------------------------------------

    private Limelight3A limelight;
    private boolean hasTarget = false;
    private int tagId = -1;
    private double txDeg = 0;
    private double distanceIn = 0;
    private double aimBiasDeg = 0;

    /** Finds the Limelight. Returns false if it isn't in the config (then odometry is used). */
    public boolean init(HardwareMap hardwareMap) {
        limelight = hardwareMap.tryGet(Limelight3A.class, NAME);
        if (limelight == null) return false;
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        return true;
    }

    public void start() { if (limelight != null) limelight.start(); }
    public void stop()  { if (limelight != null) limelight.stop(); }

    public boolean found() { return limelight != null; }

    /** Call once per loop, before using any of the getters. */
    public void update() {
        hasTarget = false;
        if (limelight == null) return;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) return;

        // Several tags in view: use the one closest to where the launcher points.
        LLResultTypes.FiducialResult best = null;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (!wanted(tag.getFiducialId())) continue;
            if (best == null || Math.abs(tag.getTargetXDegrees() - TX_TARGET_DEG)
                    < Math.abs(best.getTargetXDegrees() - TX_TARGET_DEG)) {
                best = tag;
            }
        }
        if (best == null) return;

        Pose3D pose = best.getTargetPoseCameraSpace();
        if (pose == null) return;
        Position p = pose.getPosition().toUnit(DistanceUnit.CM);
        // Camera space: x = right, y = down, z = forward (same as the laptop tool).
        double rawRange = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        if (rawRange < 1) return; // all zeros = no 3D pose for this tag

        // Same correction as LimelightPosition: fix the range, scale the whole vector by it.
        double ratio = ((rawRange - FIT_OFFSET_CM) / FIT_SLOPE) / rawRange;
        double groundCm = Math.hypot(p.z * ratio, p.x * ratio);

        distanceIn = groundCm / 2.54 + DISTANCE_OFFSET_IN;
        txDeg = best.getTargetXDegrees();
        tagId = best.getFiducialId();
        hasTarget = true;
    }

    private static boolean wanted(int id) {
        if (HIVE_TAG_IDS.length == 0) return true;
        for (int wantedId : HIVE_TAG_IDS) if (wantedId == id) return true;
        return false;
    }

    /**
     * Turret angle to command: the odometry angle plus the bias the camera has learned.
     *
     * @param odometryDeg       turret angle odometry says points at the HIVE
     * @param turretNowDeg      where the turret is right now (encoder)
     * @param turretSpeedDegS   how fast the turret is turning right now
     * @param limitDeg          turret travel limit either way
     */
    public double turretTargetDeg(double odometryDeg, double turretNowDeg,
                                  double turretSpeedDegS, double limitDeg) {
        if (hasTarget && Math.abs(turretSpeedDegS) < MAX_TURRET_SPEED_DEG_S) {
            // Where the turret would point if it were exactly on the tag.
            double seenDeg = turretNowDeg + TX_SIGN * (txDeg - TX_TARGET_DEG);
            double error = wrap(seenDeg - odometryDeg) - aimBiasDeg;
            aimBiasDeg += BIAS_SMOOTHING * error;
            aimBiasDeg = clip(aimBiasDeg, MAX_BIAS_DEG);
        }
        return clip(odometryDeg + aimBiasDeg, limitDeg);
    }

    /** Distance to shoot from: the camera's when it sees the tag, otherwise odometry's. */
    public double shotDistanceIn(double odometryIn) {
        return hasTarget ? distanceIn : odometryIn;
    }

    /** True when it's OK to shoot: on target, or no tag in view (then trust odometry). */
    public boolean aimed() {
        return !hasTarget || Math.abs(txDeg - TX_TARGET_DEG) <= AIM_TOLERANCE_DEG;
    }

    public boolean hasTarget()  { return hasTarget; }
    public int tagId()          { return tagId; }
    public double txDeg()       { return txDeg; }
    public double distanceIn()  { return distanceIn; }
    public double aimBiasDeg()  { return aimBiasDeg; }

    private static double wrap(double deg) {
        return ((deg % 360) + 540) % 360 - 180;
    }

    private static double clip(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }
}
