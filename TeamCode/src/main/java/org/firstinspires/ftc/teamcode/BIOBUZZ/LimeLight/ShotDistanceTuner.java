package org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.FlowerOpener;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.OuttakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.Stopper;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Shot Distance Tuner: find the flywheel speed that scores at each distance from the goal,
 * and record (distance, speed) points for a regression in Desmos.
 *
 * Distance comes from Pinpoint odometry exactly as in PDTuningWithOdometry (DarynCode):
 * the robot starts at (8.875, 8.875, 0 deg) = flush in the corner (17.75 in robot), the goal ("hive") point is chosen by which quarter of
 * the field the robot is in, and distance = straight line from the robot to that point.
 * The turret auto-aims at the same point.
 *
 * SETUP: push the robot flush into the start corner (back and side against the walls), facing 0 deg, then INIT.
 *
 * EVERYTHING IS ON GAMEPAD 1. SHOOT mode only: SERVO TUNE (flower arms + stopper) is commented out in loop().
 * At START the stopper goes IN (blocks balls); the flower arms do not move until LB.
 * SERVO TUNE (safety: it spun nonstop before, probably continuous-rotation mode). It does not shoot yet.
 *
 * SHOOT mode
 *   Left stick / right stick X   drive (field-centric) / turn
 *   X                            flywheel ON / OFF
 *   D-pad up / down              flywheel speed + / - (by the step size)
 *   B                            step size: 100 / 25 / 5 ticks/sec
 *   Right bumper                 intake ON / OFF
 *   Left trigger (hold)          intake REVERSE to spit out NECTAR (back to normal on release)
 *   Y                            mark MIN speed (lowest speed where 3/3 shots score)
 *   A                            mark MAX speed (highest speed where 3/3 score) -> saves the row
 *   Back                         clear a marked MIN, or delete the last saved row
 *   Left bumper                  flower arms UP / DOWN
 *   Right trigger (hold)         stopper OUT so balls reach the flywheel (release = stopper IN)
 *
 * Y and A only work when the turret is aimed (|turret error| <= AIM_TOLERANCE) and the flywheel is
 * at speed, and A only if the robot is still within MAX_MOVE of where MIN was marked.
 * Each row saves min, max, the middle (the speed to use) and the window width.
 *
 * SERVO TUNE mode (COMMENTED OUT; was on the right stick button)
 *   Left bumper          flower arms UP / DOWN
 *   D-pad up / down      both flower arms + / - together
 *   B                    flower arm step size 0.05 / 0.01 / 0.005
 *   Right bumper         stopper IN / OUT
 *   D-pad right / left   stopper + / -
 *   X                    stopper step size 0.05 / 0.01 / 0.005
 *   Leaving tune mode puts the stopper back IN.
 *
 * Saved rows are shown on screen and written to
 * /sdcard/ShotWindowData.csv on the Control Hub (AppUtil.ROOT_FOLDER = /sdcard).
 * (The older single-speed data is in /sdcard/ShotDistanceData.csv and is not touched.)
 * The file is APPENDED to: points from earlier runs are kept, and new runs add to the end.
 * Back only deletes points saved in the current run. Delete the file to start fresh.
 */
@TeleOp(name = "Shot Distance Tuner", group = "Tuning")
public class ShotDistanceTuner extends OpMode {

    // ---- Same values as PDTuningWithOdometry ------------------------------------------------
    private final Pose startPose = new Pose(8.875, 8.875, Math.toRadians(0)); // half of 17.75 in = flush in corner
    private static final double TICKS_PER_TURRET_REV = 4.0 * 536.7; // gear ratio x motor ticks
    // -------------------------------------------------------------------------------------------

    private static final double[] SPEED_STEPS = {100, 25, 5};
    private static final double MAX_SPEED = 2400;   // goBILDA 6000 RPM cannot hold much more under load
    /** Within this many ticks/sec of the target counts as "ready to shoot". */
    private static final double READY_TOLERANCE = 30;
    /** Y/A only save when the turret is aimed within this many degrees. */
    private static final double AIM_TOLERANCE = 3.0;
    /** A (max) is refused if the robot moved more than this many inches since Y (min). */
    private static final double MAX_MOVE = 3.0;
    private static final int POINTS_SHOWN = 10;
    private static final String CSV_NAME = "ShotWindowData.csv";
    private static final String CSV_HEADER = "distance_in,min_speed,max_speed,mid_speed,window,"
            + "robot_x,robot_y,robot_heading_deg,cell_x,cell_y,angle_off_cell_front_deg";

    private Follower follower;
    private final OuttakeSetup outtake = new OuttakeSetup();
    private final IntakeSetup intake = new IntakeSetup();
    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();
    private final FlowerOpener flowerOpener = new FlowerOpener();
    private final Stopper stopper = new Stopper();

    private double hiveX = 60, hiveY = 60;
    private double targetSpeed = 1250;
    private int stepIndex = 0;
    private boolean flywheelOn = false;
    private boolean intakeOn = false;
    private boolean rtHeld = false;     // right trigger was held last loop (stopper open)
    private boolean tuneMode = false;   // right stick button toggles SERVO TUNE mode
    // this run: {distance, min, max, mid, window, x, y, heading, cellX, cellY, angleOffFront}
    private final List<double[]> points = new ArrayList<>();
    private boolean minMarked = false;       // Y pressed, waiting for A
    private double minSpeed, minX, minY;     // speed and robot position when MIN was marked
    private final List<String> earlierLines = new ArrayList<>(); // rows already in the file from earlier runs
    private String saveStatus = "";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);
        flowerOpener.init(hardwareMap);
        stopper.init(hardwareMap); // no motion at INIT; goes IN at START
        loadEarlierLines();
        telemetry.addLine("Push the robot flush into the start corner facing 0 deg, then press START.");
        telemetry.addData("Data file", csvFile().getPath());
        telemetry.addData("Rows already in file", "%d (kept, new rows are added after them)", earlierLines.size());
    }

    @Override
    public void start() {
        turret.start();
        follower.setPose(startPose);
        // flowerOpener.raise(); // NOT at START for now: arms only move when used in SERVO TUNE mode
        // Servo is in standard mode now (Dec 12), so it holds a position.
        stopper.close(); // stopper starts IN so pre-loaded balls stay put
        rtHeld = false;
        tuneMode = false;
        minMarked = false;
    }

    @Override
    public void loop() {
        // ---- Drive (same as PDTuningWithOdometry) ----
        double forward = -gamepad1.left_stick_y * 1.2;
        double strafe = -gamepad1.left_stick_x;
        double turn = -squareInputWithSign(gamepad1.right_stick_x);
        DrivePowers powers = ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading());
        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        // ---- Distance to the goal (same as PDTuningWithOdometry) ----
        Pose pose = follower.pose();
        hiveX = pose.x() <= 72 ? 59.0 : 85.0;
        hiveY = pose.y() <= 72 ? 56.0 : 90.0;
        double distance = Math.hypot(hiveX - pose.x(), hiveY - pose.y());

        // ---- Angle off the front of the cell ----
        // Bottom cells (y = 56) face the y = 0 wall; the flipped top cells (y = 90) face the y = 144 wall.
        // 0 deg = straight in front of the cell, + = robot is toward +x, - = toward -x.
        // About +-45 deg from a corner; over +-90 means the robot is behind the cell's front.
        double inFront = hiveY <= 72 ? hiveY - pose.y() : pose.y() - hiveY;
        double angleOffFront = Math.toDegrees(Math.atan2(pose.x() - hiveX, inFront));

        // ---- Turret auto-aim at the goal (same as PDTuningWithOdometry) ----
        double localTurretAngle = TurretMechanismAdvanced.turret.getCurrentPosition() * 360 / TICKS_PER_TURRET_REV;
        double globalTurretAngle = Math.toDegrees(pose.heading()) + localTurretAngle;
        double turretError = wrapDegrees(Math.toDegrees(Math.atan2(hiveY - pose.y(), hiveX - pose.x())) - globalTurretAngle);
        turret.update(true, turretError, localTurretAngle);

        // ---- Mode switch: right stick button -> SERVO TUNE (flower arms + stopper) ----
        // SERVO TUNE is commented out (arms and stopper are tuned). Uncomment this block and
        // the tune branch below to retune.
        // if (gamepad1.rightStickButtonWasPressed()) {
        //     tuneMode = !tuneMode;
        //     if (!tuneMode) stopper.close(); // back to SHOOT mode with the stopper blocking
        // }

        // if (tuneMode) {
        //     // ---- SERVO TUNE mode ----
        //     if (gamepad1.leftBumperWasPressed()) flowerOpener.toggle(); // arms UP / DOWN
        //     flowerOpener.handleTuningInput(gamepad1); // D-pad up/down (both arms), B
        //     stopper.handleTuningInput(gamepad1);      // RB, D-pad right/left, X
        //     // Read and discard so these presses don't fire after leaving tune mode
        //     gamepad1.backWasPressed();
        //     gamepad1.yWasPressed();
        //     gamepad1.aWasPressed();
        // } else {
        {

            // ---- Flower arms: LB = UP / DOWN ----
            if (gamepad1.leftBumperWasPressed()) flowerOpener.toggle();

            // ---- SHOOT mode: flywheel speed ----
            if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;
            if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % SPEED_STEPS.length;
            if (gamepad1.dpadUpWasPressed()) targetSpeed = Math.min(MAX_SPEED, targetSpeed + SPEED_STEPS[stepIndex]);
            if (gamepad1.dpadDownWasPressed()) targetSpeed = Math.max(0, targetSpeed - SPEED_STEPS[stepIndex]);

            // ---- Intake and stopper ----
            if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
            // Hold RIGHT TRIGGER: stopper OUT so balls reach the flywheel; release: stopper IN.
            // (No release/feeder servo on the robot. A is now MAX, so the trigger is used.)
            boolean rtNow = gamepad1.right_trigger > 0.5;
            if (rtNow && !rtHeld) stopper.open();
            if (!rtNow && rtHeld) stopper.close();
            rtHeld = rtNow;
        }

        outtake.setOuttakeVelocity(flywheelOn ? targetSpeed : 0);
        double actualSpeed = outtake.getOuttakeVelocity();
        boolean ready = flywheelOn && Math.abs(actualSpeed - targetSpeed) <= READY_TOLERANCE;
        // Hold LEFT TRIGGER to run the intake backward and spit out NECTAR (we only keep POLLEN).
        boolean intakeReverse = gamepad1.left_trigger > 0.5;
        intake.setIntakePow(intakeReverse ? -1.0 : (intakeOn ? 1.0 : 0.0));

        // ---- Record min/max scoring window (SHOOT mode only) ----
        boolean aimed = Math.abs(turretError) <= AIM_TOLERANCE;
        if (!tuneMode) {
            if (gamepad1.yWasPressed()) {
                if (!aimed || !ready) {
                    saveStatus = "MIN NOT MARKED: wait for turret aimed + Ready YES";
                } else {
                    minMarked = true;
                    minSpeed = targetSpeed;
                    minX = pose.x();
                    minY = pose.y();
                    saveStatus = String.format(Locale.US, "MIN marked at %.0f. Now find MAX and press A.", minSpeed);
                }
            }
            if (gamepad1.aWasPressed()) {
                double moved = Math.hypot(pose.x() - minX, pose.y() - minY);
                if (!minMarked) {
                    saveStatus = "NOT SAVED: press Y for MIN first";
                } else if (!aimed || !ready) {
                    saveStatus = "NOT SAVED: wait for turret aimed + Ready YES";
                } else if (targetSpeed < minSpeed) {
                    saveStatus = String.format(Locale.US, "NOT SAVED: max %.0f is below min %.0f", targetSpeed, minSpeed);
                } else if (moved > MAX_MOVE) {
                    saveStatus = String.format(Locale.US, "NOT SAVED: robot moved %.1f in since MIN. Press Back and redo.", moved);
                } else {
                    double maxSpeed = targetSpeed;
                    points.add(new double[]{distance, minSpeed, maxSpeed, (minSpeed + maxSpeed) / 2, maxSpeed - minSpeed,
                            pose.x(), pose.y(), Math.toDegrees(pose.heading()), hiveX, hiveY, angleOffFront});
                    minMarked = false;
                    saveCsv();
                }
            }
            if (gamepad1.backWasPressed()) {
                if (minMarked) {
                    minMarked = false;
                    saveStatus = "MIN cleared";
                } else if (!points.isEmpty()) {
                    points.remove(points.size() - 1);
                    saveCsv();
                    saveStatus = "last row deleted";
                }
            }
        }

        // ---- Telemetry ----
        telemetry.addData("MODE", "SHOOT");
        // telemetry.addData("MODE", tuneMode ? "SERVO TUNE - flower arms + stopper  (right stick = back to SHOOT)"
        //                                    : "SHOOT  (right stick = SERVO TUNE)");
        // old: telemetry.addData("MODE", tuneMode ? "SERVO TUNE - flower arms  (right stick = back to SHOOT)"
        //                                    : "SHOOT  (right stick = SERVO TUNE for flower arms)");
        telemetry.addData("DISTANCE TO GOAL", "%.1f in", distance);
        telemetry.addData("ANGLE OFF CELL FRONT", "%+.1f deg  (0 = straight in front)", angleOffFront);
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF  (X)");
        telemetry.addData("Target speed", "%.0f ticks/sec  (D-pad up/down, step %.0f with B)", targetSpeed, SPEED_STEPS[stepIndex]);
        telemetry.addData("Actual speed", "%.0f ticks/sec", actualSpeed);
        telemetry.addData("Ready to shoot", ready ? "YES" : "no");
        telemetry.addLine("-----------------------------");
        telemetry.addData("Robot", "x %.1f  y %.1f  heading %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Goal point", "(%.0f, %.0f)", hiveX, hiveY);
        telemetry.addData("Turret error", "%.1f deg  %s", turretError, aimed ? "(aimed)" : "(NOT aimed)");
        telemetry.addData("Intake", intakeReverse ? "REVERSE (spitting out)" : (intakeOn ? "ON  (hold LT = reverse)" : "OFF  (RB = on, hold LT = reverse)"));
        if (tuneMode) {
            flowerOpener.addTelemetry(telemetry);
            stopper.addTelemetry(telemetry);
        } else {
            telemetry.addData("Flower arms", "%s  (LB)", flowerOpener.isDown() ? "DOWN" : "UP");
            telemetry.addData("Stopper", "%s  (hold RT to shoot)", stopper.isIn() ? "IN (blocking)" : "OUT (feeding)");
        }
        telemetry.addLine("-----------------------------");
        telemetry.addData("MIN", minMarked ? String.format(Locale.US, "%.0f (now find MAX, press A)", minSpeed)
                                           : "not marked (press Y at the lowest speed where 3/3 score)");
        telemetry.addLine(saveStatus);
        telemetry.addLine(String.format(Locale.US, "SAVED ROWS this run: %d  (+%d from earlier runs in file)   (Back = undo)",
                points.size(), earlierLines.size()));
        telemetry.addLine("distance: min-max -> MID, at (x, y), angle off cell front");
        for (int i = Math.max(0, points.size() - POINTS_SHOWN); i < points.size(); i++) {
            double[] p = points.get(i);
            telemetry.addLine(String.format(Locale.US, "%.1f in: %.0f-%.0f -> %.0f, at (%.0f, %.0f), %+.0f deg",
                    p[0], p[1], p[2], p[3], p[5], p[6], p[10]));
        }
    }

    @Override
    public void stop() {
        stopper.stop();
        outtake.setOuttakeVelocity(0);
        intake.setIntakePow(0);
    }

    private static File csvFile() {
        return new File(AppUtil.ROOT_FOLDER, CSV_NAME);
    }

    /** Reads the rows already in the file (from earlier runs) so they are kept when we save. */
    private void loadEarlierLines() {
        earlierLines.clear();
        File file = csvFile();
        if (!file.exists()) return;
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            String line;
            while ((line = in.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty() || line.startsWith("distance_in")) continue; // skip blanks and the header
                earlierLines.add(line);
            }
        } catch (IOException e) {
            saveStatus = "(COULD NOT READ OLD FILE: " + e.getMessage() + ")";
        }
    }

    /** Writes the header, the earlier runs' rows, then this run's points, so Back can undo this run's points. */
    private void saveCsv() {
        try (FileWriter out = new FileWriter(csvFile(), false)) {
            out.write(CSV_HEADER + "\n");
            for (String line : earlierLines) {
                out.write(line + "\n");
            }
            for (double[] p : points) {
                out.write(String.format(Locale.US, "%.2f,%.0f,%.0f,%.1f,%.0f,%.1f,%.1f,%.1f,%.0f,%.0f,%.1f\n",
                        p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9], p[10]));
            }
            saveStatus = "row saved to file";
        } catch (IOException e) {
            saveStatus = "(FILE SAVE FAILED: " + e.getMessage() + ")";
        }
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }

    private static double squareInputWithSign(double input) {
        return Math.signum(input) * input * input;
    }
}
