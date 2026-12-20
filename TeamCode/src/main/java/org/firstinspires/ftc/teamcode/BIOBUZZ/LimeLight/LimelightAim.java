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
 * Uses the Limelight to TIP the HIVE: it finds which CELL of our HIVE faces up, aims at it,
 * and switches to the other CELL after each TIP (20 points each in AUTO).
 *
 * How the HIVE works (Competition Manual 9.6): each HIVE is a seesaw with two CELLS, one on
 * the AUDIENCE side and one on the FAR side. One CELL faces up; launch enough into it and the
 * HIVE TIPS, dumps it, and the OTHER CELL faces up. Each CELL has a 4-tag AprilTag cluster on
 * its bottom face, so the tags move with it: the RAISED cluster belongs to the upward CELL.
 *   red  FAR 30-33, red  AUDIENCE 34-37, blue AUDIENCE 38-41, blue FAR 42-45.
 *
 * Every loop this:
 *   1. measures the height of each visible tag of our HIVE -> which CELL is up (debounced),
 *      and counts a TIP whenever that flips;
 *   2. aims at the upward CELL's tags only: corrects the odometry turret aim with a smoothed
 *      bias from tx, and measures the distance for the launcher speed;
 *   3. says aimed() only when the turret is on that CELL, so no POLLEN is wasted.
 *
 * Distance math is the same as the laptop tool, tools/LimelightPosition.java: tag position in
 * CAMERA space ([right, down, forward], metres), corrected with the tool's --fit numbers.
 *
 * Assumes the Limelight is mounted ON THE TURRET, looking where the launcher shoots.
 * No Limelight in the config? Everything falls back to odometry.
 */
public class LimelightAim {

    /** Which CELL of a HIVE. AUDIENCE = the audience-side CELL (low y), FAR = the far one. */
    public enum Cell { AUDIENCE, FAR, UNKNOWN }

    // ---- Tune these -----------------------------------------------------------
    public static final String NAME = "limelight";
    /** AprilTag pipeline on the Limelight (8 = the one AprilTagLimelightPoseTest uses). */
    public static final int PIPELINE = 8;
    /** Ignore a camera result older than this (ms). */
    public static final long MAX_STALENESS_MS = 150;

    // AprilTag IDs per CELL (Competition Manual 9.9).
    public static final int[] RED_FAR_IDS       = {30, 31, 32, 33};
    public static final int[] RED_AUDIENCE_IDS  = {34, 35, 36, 37};
    public static final int[] BLUE_AUDIENCE_IDS = {38, 39, 40, 41};
    public static final int[] BLUE_FAR_IDS      = {42, 43, 44, 45};

    // Where the camera is, to turn a tag sighting into a height above the TILES. MEASURE THESE.
    /** Height of the Limelight lens above the TILES (inches). */
    public static final double CAMERA_HEIGHT_IN = 12.0;
    /** How far the Limelight is tilted UP from level (degrees). 0 = looking straight ahead. */
    public static final double CAMERA_PITCH_DEG = 20.0;
    /**
     * A tag higher than this (inches above the TILES) is on the RAISED (upward-facing) CELL.
     * Estimates from the manual drawings: raised cluster ~49 in, lowered ~34 in. Check telemetry
     * "tag height" on the real field with the HIVE each way, and put the middle here.
     */
    public static final double RAISED_ABOVE_IN = 41.0;
    /** Frames in a row that must agree before we believe the HIVE changed (stops flicker). */
    public static final int CELL_CONFIRM_FRAMES = 4;

    // Distance correction, from the laptop tool (tools/LimelightPosition.java):
    //   --fit "actual:reported,..."  prints  "actual = (reported - OFFSET) / SLOPE"  -> copy both.
    // BIOBUZZ tags are 82.55 mm (3.25 in). Best fix: set that tag size in the Limelight pipeline.
    // If the pipeline still says 165.1 mm, distances read 2x too far: then use SLOPE = 2.0.
    public static final double FIT_SLOPE = 1.0;
    public static final double FIT_OFFSET_CM = 0.0;

    /**
     * Added to the camera distance (lens to tag) so it matches the distance your shots were
     * tuned against (robot centre to the aim point). Park, compare the odometry and camera
     * distances in telemetry, and put (odometry - camera) here.
     */
    public static final double DISTANCE_OFFSET_IN = 0.0;

    /**
     * Direction of tx vs turret angle. tx > 0 means the tag is RIGHT of the crosshair. The turret
     * angle goes UP when it turns counter-clockwise, so turning toward the tag is -tx: -1.
     * If the turret swings AWAY from the tag when it sees it, change this to +1.
     */
    public static final double TX_SIGN = -1;
    /** tx when the launcher points exactly at the CELL (not 0 if the camera sits beside the launcher). */
    public static final double TX_TARGET_DEG = 0.0;
    /** Shoot only when |tx - TX_TARGET_DEG| is below this. */
    public static final double AIM_TOLERANCE_DEG = 2.5;
    /** How fast the aim bias follows the camera (0..1 per frame). Lower = smoother. */
    public static final double BIAS_SMOOTHING = 0.25;
    /** The bias can't grow past this (stops one bad frame from throwing the turret around). */
    public static final double MAX_BIAS_DEG = 25;
    /** Only learn the bias while the turret turns slower than this (camera lags while it swings). */
    public static final double MAX_TURRET_SPEED_DEG_S = 40;

    // Odometry aim points, used when no tag is in view (Pedro field coordinates, inches).
    /** Our HIVE's x for RED. BLUE uses 144 - this. */
    public static final double RED_HIVE_X = 59.0;
    /** The two CELLS sit this far either side of the field's middle (y = 72). Manual: ~18.8 in apart. */
    public static final double CELL_OFFSET_Y = 9.4;
    // ----------------------------------------------------------------------------

    private Limelight3A limelight;
    private boolean blue = false;

    // HIVE state
    private Cell upCell = Cell.UNKNOWN;
    private Cell candidate = Cell.UNKNOWN;
    private int candidateFrames = 0;
    private int tipsSeen = 0;
    private double lastTagHeightIn = Double.NaN;

    // Target (a tag on the upward CELL)
    private boolean hasTarget = false;
    private int tagId = -1;
    private double txDeg = 0;
    private double distanceIn = 0;
    private double aimBiasDeg = 0;

    /** Finds the Limelight. Returns false if it isn't in the config (then odometry is used). */
    public boolean init(HardwareMap hardwareMap, boolean isBlue) {
        blue = isBlue;
        limelight = hardwareMap.tryGet(Limelight3A.class, NAME);
        if (limelight == null) return false;
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        return true;
    }

    /** Call in init() too, so the HIVE state is already known when the match starts. */
    public void start() { if (limelight != null) limelight.start(); }
    public void stop()  { if (limelight != null) limelight.stop(); }

    public boolean found() { return limelight != null; }

    /** Change alliance (TeleOp picks it during INIT). */
    public void setBlue(boolean isBlue) {
        if (isBlue != blue) {
            blue = isBlue;
            upCell = Cell.UNKNOWN;
            candidate = Cell.UNKNOWN;
            candidateFrames = 0;
        }
    }

    /** Call once per loop (also in init_loop), before using any of the getters. */
    public void update() {
        hasTarget = false;
        if (limelight == null) return;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) return;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return;

        updateHiveState(tags);
        updateTarget(tags);
    }

    // ---- 1. Which CELL faces up --------------------------------------------------------------

    private void updateHiveState(List<LLResultTypes.FiducialResult> tags) {
        Cell seen = Cell.UNKNOWN;
        for (LLResultTypes.FiducialResult tag : tags) {
            Cell cell = ourCell(tag.getFiducialId());
            if (cell == Cell.UNKNOWN) continue;
            double[] p = correctedCameraPositionIn(tag);
            if (p == null) continue;
            double height = heightAboveTilesIn(p);
            lastTagHeightIn = height;
            // A raised tag means its CELL is up; a lowered tag means the OTHER CELL is up.
            Cell up = height >= RAISED_ABOVE_IN ? cell : other(cell);
            if (seen != Cell.UNKNOWN && seen != up) return; // tags disagree this frame: skip it
            seen = up;
        }
        if (seen == Cell.UNKNOWN) return;

        if (seen == candidate) candidateFrames++;
        else { candidate = seen; candidateFrames = 1; }

        if (candidateFrames >= CELL_CONFIRM_FRAMES && candidate != upCell) {
            if (upCell != Cell.UNKNOWN) tipsSeen++; // it flipped: that's a TIP
            upCell = candidate;
        }
    }

    /** Height of a tag above the TILES, from its camera-space position (inches). */
    private static double heightAboveTilesIn(double[] p) {
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        // Camera space: y points DOWN, z forward. Tilt the camera up by pitch to get true "up".
        double up = -p[1] * Math.cos(pitch) + p[2] * Math.sin(pitch);
        return CAMERA_HEIGHT_IN + up;
    }

    // ---- 2. Aim at the upward CELL -----------------------------------------------------------

    private void updateTarget(List<LLResultTypes.FiducialResult> tags) {
        if (upCell == Cell.UNKNOWN) return; // don't know which CELL yet: odometry aims between them

        // Several tags of that CELL in view: use the one closest to where the launcher points.
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (ourCell(tag.getFiducialId()) != upCell) continue;
            if (best == null || Math.abs(tag.getTargetXDegrees() - TX_TARGET_DEG)
                    < Math.abs(best.getTargetXDegrees() - TX_TARGET_DEG)) {
                best = tag;
            }
        }
        if (best == null) return;

        double[] p = correctedCameraPositionIn(best);
        if (p == null) return;
        distanceIn = Math.hypot(p[2], p[0]) + DISTANCE_OFFSET_IN; // ground distance
        txDeg = best.getTargetXDegrees();
        tagId = best.getFiducialId();
        hasTarget = true;
    }

    /**
     * Tag position in camera space, inches, {right, down, forward}, with the laptop tool's
     * correction applied to the whole vector. null if the tag has no 3D pose.
     */
    private static double[] correctedCameraPositionIn(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null) return null;
        Position p = pose.getPosition().toUnit(DistanceUnit.CM);
        double rawRange = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        if (rawRange < 1) return null; // all zeros = no 3D pose for this tag
        double ratio = ((rawRange - FIT_OFFSET_CM) / FIT_SLOPE) / rawRange / 2.54;
        return new double[] {p.x * ratio, p.y * ratio, p.z * ratio};
    }

    /** Which of OUR HIVE's CELLS a tag is on, or UNKNOWN (other HIVE / not a HIVE tag). */
    private Cell ourCell(int id) {
        if (contains(blue ? BLUE_AUDIENCE_IDS : RED_AUDIENCE_IDS, id)) return Cell.AUDIENCE;
        if (contains(blue ? BLUE_FAR_IDS : RED_FAR_IDS, id)) return Cell.FAR;
        return Cell.UNKNOWN;
    }

    private static Cell other(Cell cell) {
        return cell == Cell.AUDIENCE ? Cell.FAR : Cell.AUDIENCE;
    }

    private static boolean contains(int[] ids, int id) {
        for (int i : ids) if (i == id) return true;
        return false;
    }

    // ---- Used by the OpModes -----------------------------------------------------------------

    /** Odometry aim point x for our HIVE (Pedro field coordinates). */
    public double aimX() {
        return blue ? 144 - RED_HIVE_X : RED_HIVE_X;
    }

    /** Odometry aim point y: the upward CELL, or between the two if we don't know yet. */
    public double aimY() {
        if (upCell == Cell.AUDIENCE) return 72 - CELL_OFFSET_Y;
        if (upCell == Cell.FAR) return 72 + CELL_OFFSET_Y;
        return 72;
    }

    /**
     * Turret angle to command: the odometry angle plus the bias the camera has learned.
     *
     * @param odometryDeg       turret angle odometry says points at aimX(), aimY()
     * @param turretNowDeg      where the turret is right now (encoder)
     * @param turretSpeedDegS   how fast the turret is turning right now
     * @param limitDeg          turret travel limit either way
     */
    public double turretTargetDeg(double odometryDeg, double turretNowDeg,
                                  double turretSpeedDegS, double limitDeg) {
        if (hasTarget && Math.abs(turretSpeedDegS) < MAX_TURRET_SPEED_DEG_S) {
            // Where the turret would point if it were exactly on the CELL.
            double seenDeg = turretNowDeg + TX_SIGN * (txDeg - TX_TARGET_DEG);
            double error = wrap(seenDeg - odometryDeg) - aimBiasDeg;
            aimBiasDeg += BIAS_SMOOTHING * error;
            aimBiasDeg = clip(aimBiasDeg, MAX_BIAS_DEG);
        }
        return clip(odometryDeg + aimBiasDeg, limitDeg);
    }

    /** Distance to shoot from: the camera's when it sees the upward CELL, otherwise odometry's. */
    public double shotDistanceIn(double odometryIn) {
        return hasTarget ? distanceIn : odometryIn;
    }

    /** True when it's OK to shoot: on the upward CELL, or no tag in view (then trust odometry). */
    public boolean aimed() {
        return !hasTarget || Math.abs(txDeg - TX_TARGET_DEG) <= AIM_TOLERANCE_DEG;
    }

    public Cell upCell()          { return upCell; }
    public int tipsSeen()         { return tipsSeen; }
    public double lastTagHeightIn() { return lastTagHeightIn; }
    public boolean hasTarget()    { return hasTarget; }
    public int tagId()            { return tagId; }
    public double txDeg()         { return txDeg; }
    public double distanceIn()    { return distanceIn; }
    public double aimBiasDeg()    { return aimBiasDeg; }

    /** One telemetry line: HIVE state, tips, target. */
    public String status() {
        if (limelight == null) return "NOT FOUND (odometry only)";
        String hive = "up CELL " + upCell + ", tips " + tipsSeen
                + (Double.isNaN(lastTagHeightIn) ? "" : String.format(", tag height %.1f in", lastTagHeightIn));
        if (!hasTarget) return hive + " | no target tag";
        return hive + String.format(" | tag %d tx %.1f dist %.1f in bias %.1f %s",
                tagId, txDeg, distanceIn, aimBiasDeg, aimed() ? "AIMED" : "aiming");
    }

    private static double wrap(double deg) {
        return ((deg % 360) + 540) % 360 - 180;
    }

    private static double clip(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }
}
