package org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.FlowerOpener;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
// import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.NectarBlocker; // re-enable when nectar_blocker_servo is in the config
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.OuttakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.ShotFeeder;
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
 * EVERYTHING IS ON GAMEPAD 1. Click the RIGHT STICK to cycle modes: SHOOT -> KICK -> PIDF -> SERVO TUNE -> SHOOT.
 * At START the stopper goes IN (blocks balls) and the flower arms go UP.
 * Sticks drive in every mode; flywheel and intake keep their state when switching modes.
 *
 * SHOOT mode
 *   Left stick / right stick X   drive (field-centric) / turn
 *   X                            flywheel ON / OFF
 *   D-pad up / down              flywheel speed + / - (by the step size)
 *   B                            step size: 100 / 25 / 5 ticks/sec
 *   Left stick click             AUTO speed ON/OFF: speed = OuttakeSetup.speedForDistance(distance); D-pad turns it off
 *   Right bumper                 intake ON / OFF
 *   Left trigger (hold)          intake REVERSE to spit out NECTAR (back to normal on release)
 *   A                            save a row: this distance + the current speed (the one that scores)
 *   Back                         delete the last saved row
 *   Y                            target: RED hive (x 59, default) / BLUE hive (x 85) / NEAREST (by quadrant)
 *   Left bumper                  flower arms UP / DOWN
 *   Right trigger (hold)         shoot: stopper OUT + shot kick (ShotFeeder); release = stopper IN
 *
 * PIDF mode (tune the flywheel during real bursts; RT, X, RB, LT and LB work as in SHOOT)
 *   D-pad up / down              P + / -
 *   D-pad right / left           F + / -
 *   Y / A                        I + / -
 *   B                            step: 10 / 1 / 0.1 / 0.01
 *   Back                         reset to the values saved in OuttakeSetup
 *   Screen: "Last burst" = biggest speed drop, slowest recovery to READY, number of dips, max current.
 *   Values reset at START; copy good ones into OuttakeSetup.FLYWHEEL_P/I/F.
 *
 * KICK mode (tune the shot kick; RT, X, RB, LT and LB work as in SHOOT)
 *   D-pad up / down              back-up time + / - (by the time step)
 *   D-pad right / left           forward time + / - (REPEAT mode only)
 *   B                            time step: 25 / 10 / 50 / 100 ms
 *   Y                            kick mode: ONCE (default) / OFF (old shooting) / REPEAT
 *   A                            back-up power: 0.3 / 0.4 / 0.5 / 0.6 / 0.7 / 0.8 / 1.0 (starts at 0.6)
 *   Left stick click             feed (forward) power: 1.0 / 0.9 / 0.8 / 0.7 / 0.6 / 0.5 / 0.4 / 0.3
 *   Back                         second kick (ONCE): back up again after 400/450/500/600/OFF/200/250/300/350 ms of feeding
 *
 * A only saves when the turret is aimed (|turret error| <= AIM_TOLERANCE) and the flywheel is at speed.
 * Each row saves one speed per distance (Dec 12: finding both a MIN and a MAX was too slow).
 *
 * SERVO TUNE mode (intake/flywheel keep their state; sticks still drive)
 *   Left bumper          flower arms UP / DOWN
 *   D-pad up / down      both flower arms + / - together
 *   B                    flower arm step size 0.05 / 0.01 / 0.005
 *   Right bumper         stopper IN / OUT
 *   D-pad right / left   stopper + / -
 *   X                    stopper step size 0.05 / 0.01 / 0.005
 *   (commented out until the servo is plugged in:) (nectar_blocker_servo; skipped if not in the config)
 *   Back                 nectar blocker UP / DOWN
 *   Y / A                nectar blocker + / -
 *   Left stick click     nectar blocker step size 0.05 / 0.01 / 0.005
 *   Leaving tune mode puts the stopper back IN. No shooting in this mode.
 *
 * Saved rows are shown on screen and written to
 * /sdcard/ShotSpeedData.csv on the Control Hub (AppUtil.ROOT_FOLDER = /sdcard).
 * (Older files ShotDistanceData.csv and ShotWindowData.csv are not touched.)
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
    /** A only saves when the turret is aimed within this many degrees. */
    private static final double AIM_TOLERANCE = 3.0;
    private static final String CSV_NAME = "ShotSpeedData.csv";
    private static final String CSV_HEADER = "distance_in,speed,actual_speed,"
            + "robot_x,robot_y,robot_heading_deg,cell_x,cell_y,angle_off_cell_front_deg";

    private Follower follower;
    private final OuttakeSetup outtake = new OuttakeSetup();
    private final IntakeSetup intake = new IntakeSetup();
    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();
    private final FlowerOpener flowerOpener = new FlowerOpener();
    private final Stopper stopper = new Stopper();
    private final ShotFeeder shotFeeder = new ShotFeeder(stopper);
    // private final NectarBlocker nectarBlocker = new NectarBlocker(); // not plugged in yet (Dec 12)

    private double hiveX = 60, hiveY = 60;
    private static final double RED_CELL_X = 59.0, BLUE_CELL_X = 85.0;
    private enum Target { RED, BLUE, NEAREST }   // Y in SHOOT mode cycles them
    private Target target = Target.RED;
    private boolean autoSpeed = false;           // left stick click in SHOOT mode: speed from distance
    private double targetSpeed = 1250;
    private int stepIndex = 0;
    private boolean flywheelOn = false;
    private boolean intakeOn = false;
    private enum Mode { SHOOT, KICK, PIDF, SERVO }   // right stick click cycles them
    private Mode mode = Mode.SHOOT;
    // this run: {distance, speed, actualSpeed, x, y, heading, cellX, cellY, angleOffFront}
    private final List<double[]> points = new ArrayList<>();
    private final List<String> earlierLines = new ArrayList<>(); // rows already in the file from earlier runs
    private String saveStatus = "";

    // ---- PIDF mode: tune the flywheel while shooting real bursts ----
    private static final double[] PIDF_STEPS = {10, 1, 0.1, 0.01};
    /** After RT is released, keep measuring this long so the last ball's recovery is counted. */
    private static final double BURST_TAIL_MS = 1500;
    private double pidfP, pidfI, pidfF;
    private int pidfStepIndex = 0;
    // One RT hold = one burst. We record the biggest speed drop and the slowest recovery.
    private final ElapsedTime burstTailTimer = new ElapsedTime(); // time since RT was released
    private final ElapsedTime dipTimer = new ElapsedTime();       // time since speed fell below READY
    private boolean burstActive = false, dipping = false;
    private double burstLowest, burstSlowestMs, burstMaxAmps;
    private int burstDips;
    private String lastBurst = "";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);
        flowerOpener.init(hardwareMap);
        stopper.init(hardwareMap); // no motion at INIT; goes IN at START
        // nectarBlocker.init(hardwareMap); // optional: skipped if nectar_blocker_servo is not in the config
        loadEarlierLines();
        telemetry.addLine("Push the robot flush into the start corner facing 0 deg, then press START.");
        telemetry.addData("Data file", csvFile().getPath());
        telemetry.addData("Rows already in file", "%d (kept, new rows are added after them)", earlierLines.size());
    }

    @Override
    public void start() {
        turret.start();
        follower.setPose(startPose);
        flowerOpener.raise(); // arms go to the UP position at START
        // nectarBlocker.raise(); // nectar blocker UP at START
        // Servo is in standard mode now (Dec 12), so it holds a position.
        stopper.close(); // stopper starts IN so pre-loaded balls stay put
        shotFeeder.reset();
        mode = Mode.SHOOT;
        target = Target.RED;
        autoSpeed = false;
        pidfP = OuttakeSetup.FLYWHEEL_P;
        pidfI = OuttakeSetup.FLYWHEEL_I;
        pidfF = OuttakeSetup.FLYWHEEL_F;
        pidfStepIndex = 0;
        outtake.setPIDF(pidfP, pidfI, OuttakeSetup.FLYWHEEL_D, pidfF); // not motion, just the controller gains
        burstActive = false;
        lastBurst = "none yet (flywheel ON + READY, then hold RT)";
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
        // RED / BLUE: always that HIVE's cells (x 59 = red, x 85 = blue, as in TurretTrackingLL), so we can
        // shoot from across the field. NEAREST: the cell for the robot's quadrant (the old behavior).
        // The near/far cell (y 56 or 90) is still picked by which half the robot is in.
        if (target == Target.RED) hiveX = RED_CELL_X;
        else if (target == Target.BLUE) hiveX = BLUE_CELL_X;
        else hiveX = pose.x() <= 72 ? RED_CELL_X : BLUE_CELL_X;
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

        // ---- Mode switch: right stick click cycles SHOOT -> KICK -> PIDF -> SERVO TUNE -> SHOOT ----
        if (gamepad1.rightStickButtonWasPressed()) {
            mode = Mode.values()[(mode.ordinal() + 1) % Mode.values().length];
            if (mode == Mode.SHOOT) stopper.close(); // leaving SERVO TUNE: stopper blocking again
        }

        if (autoSpeed) targetSpeed = OuttakeSetup.speedForDistance(distance); // speed follows the distance
        outtake.setOuttakeVelocity(flywheelOn ? targetSpeed : 0);
        double actualSpeed = outtake.getOuttakeVelocity();
        boolean ready = flywheelOn && Math.abs(actualSpeed - targetSpeed) <= READY_TOLERANCE;
        boolean aimed = Math.abs(turretError) <= AIM_TOLERANCE;

        // ---- Buttons ----
        if (mode != Mode.SERVO) {
            // Same in SHOOT, KICK and PIDF, so you can keep shooting while tuning
            if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;
            if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
            if (gamepad1.leftBumperWasPressed()) flowerOpener.toggle();
        }
        switch (mode) {
            case SHOOT:
                if (gamepad1.yWasPressed()) target = Target.values()[(target.ordinal() + 1) % Target.values().length];
                if (gamepad1.leftStickButtonWasPressed()) autoSpeed = !autoSpeed;
                if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % SPEED_STEPS.length;
                // D-pad = manual speed again (turns AUTO off, starting from the current speed)
                if (gamepad1.dpadUpWasPressed()) { autoSpeed = false; targetSpeed = Math.min(MAX_SPEED, targetSpeed + SPEED_STEPS[stepIndex]); }
                if (gamepad1.dpadDownWasPressed()) { autoSpeed = false; targetSpeed = Math.max(0, targetSpeed - SPEED_STEPS[stepIndex]); }
                handleRecording(pose, distance, angleOffFront, aimed, ready, actualSpeed); // A, Back
                break;
            case KICK:
                if (gamepad1.dpadUpWasPressed()) shotFeeder.changeReverseMs(+1);
                if (gamepad1.dpadDownWasPressed()) shotFeeder.changeReverseMs(-1);
                if (gamepad1.dpadRightWasPressed()) shotFeeder.changeForwardMs(+1);
                if (gamepad1.dpadLeftWasPressed()) shotFeeder.changeForwardMs(-1);
                if (gamepad1.bWasPressed()) shotFeeder.nextTimeStep();
                if (gamepad1.yWasPressed()) shotFeeder.nextMode();
                if (gamepad1.aWasPressed()) shotFeeder.nextReversePower();
                if (gamepad1.leftStickButtonWasPressed()) shotFeeder.nextFeedPower();
                if (gamepad1.backWasPressed()) shotFeeder.nextSecondKick();
                break;
            case PIDF:
                handlePidfInput();
                break;
            case SERVO:
            default:
                if (gamepad1.leftBumperWasPressed()) flowerOpener.toggle(); // arms UP / DOWN
                flowerOpener.handleTuningInput(gamepad1); // D-pad up/down (both arms), B
                stopper.handleTuningInput(gamepad1);      // RB, D-pad right/left, X
                // nectarBlocker.handleTuningInput(gamepad1); // Back, Y/A, left stick click
                break;
        }
        discardPresses(); // presses not used in this mode must not fire after switching modes

        // ---- Shooting (RT) and intake ----
        // Hold RIGHT TRIGGER to shoot: ShotFeeder opens the stopper and does the kick; release: stopper IN.
        // Not in SERVO TUNE; entering it mid-shot ends the shot.
        boolean shootHeld = mode != Mode.SERVO && gamepad1.right_trigger > 0.5;
        double feedPower = shotFeeder.update(shootHeld, intakeOn ? 1.0 : 0.0);
        // Hold LEFT TRIGGER to run the intake backward and spit out NECTAR (we only keep POLLEN). Wins over shooting.
        boolean intakeReverse = gamepad1.left_trigger > 0.5;
        intake.setIntakePow(intakeReverse ? -1.0 : feedPower);

        // ---- Measure bursts (current is a separate hub read, so only in PIDF mode) ----
        double flywheelAmps = mode == Mode.PIDF ? outtake.getOuttakeCurrentAmps() : 0;
        updateBurst(shootHeld, actualSpeed, flywheelAmps);

        // ---- Telemetry: main values first, then this mode's buttons ----
        telemetry.addData("MODE", "%s   (right stick click: SHOOT > KICK > PIDF > SERVO TUNE)", mode == Mode.SERVO ? "SERVO TUNE" : mode);
        telemetry.addData("Flywheel", "%s | %s target %.0f | actual %.0f | %s | step %.0f",
                flywheelOn ? "ON" : "OFF", autoSpeed ? "AUTO" : "manual", targetSpeed, actualSpeed,
                ready ? "READY" : "not ready", SPEED_STEPS[stepIndex]);
        telemetry.addData("Kick", shotFeeder.summary());
        telemetry.addData("Distance", "%.1f in | target %s cell (%.0f, %.0f) | turret %s",
                distance, target, hiveX, hiveY, aimed ? "aimed" : "NOT aimed");
        telemetry.addData("Intake", "%s | stopper %s | arms %s",
                intakeReverse ? "REVERSE" : (intakeOn ? "ON" : "OFF"), stopper.isIn() ? "IN" : "OUT",
                flowerOpener.isDown() ? "DOWN" : "UP");
        telemetry.addLine("-----------------------------");
        switch (mode) {
            case SHOOT:
                telemetry.addLine("X flywheel | D-pad up/down speed | B speed step | L-stick click AUTO speed");
                telemetry.addLine("RT shoot | RB intake | LT spit out | LB arms");
                telemetry.addLine("A save this distance + speed | Back delete last row | Y target RED/BLUE/NEAREST");
                if (!saveStatus.isEmpty()) telemetry.addLine(saveStatus);
                telemetry.addData("Saved rows", "%d this run (+%d earlier)", points.size(), earlierLines.size());
                break;
            case KICK:
                telemetry.addLine("D-pad up/down = back time + / -");
                telemetry.addLine("D-pad right/left = forward time + / - (REPEAT only)");
                telemetry.addLine("B time step | Y kick mode | A back power | L-stick click feed power | Back 2nd kick time");
                telemetry.addLine("RT shoot | X flywheel | RB intake | LT spit out | LB arms");
                break;
            case PIDF:
                telemetry.addData("PIDF", "P %.2f | I %.3f | F %.2f | step %s",
                        pidfP, pidfI, pidfF, PIDF_STEPS[pidfStepIndex]);
                telemetry.addData("Flywheel current", "%.1f A", flywheelAmps);
                telemetry.addData("Last burst", burstActive ? "measuring..." : lastBurst);
                telemetry.addLine("D-pad up/down = P + / - | D-pad right/left = F + / -");
                telemetry.addLine("Y/A = I + / - | B step | Back = reset to saved values");
                telemetry.addLine("RT shoot | X flywheel | RB intake | LT spit out | LB arms");
                telemetry.addLine("Values reset at START: send the good P/I/F to save them.");
                break;
            case SERVO:
            default:
                flowerOpener.addTelemetry(telemetry);
                stopper.addTelemetry(telemetry);
                // nectarBlocker.addTelemetry(telemetry);
                // telemetry.addLine("Nectar blocker: Back UP/DOWN | Y/A + / - | left stick click step");
                break;
        }
    }

    /** A = save this distance + speed, Back = delete the last row. SHOOT mode only. */
    private void handleRecording(Pose pose, double distance, double angleOffFront, boolean aimed, boolean ready,
                                 double actualSpeed) {
        if (gamepad1.aWasPressed()) {
            if (!aimed || !ready) {
                saveStatus = "NOT SAVED: wait for turret aimed + READY";
            } else {
                points.add(new double[]{distance, targetSpeed, actualSpeed,
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()), hiveX, hiveY, angleOffFront});
                saveCsv();
                if (saveStatus.equals("row saved to file")) {
                    saveStatus = String.format(Locale.US, "SAVED: %.1f in @ %.0f", distance, targetSpeed);
                }
            }
        }
        if (gamepad1.backWasPressed()) {
            if (!points.isEmpty()) {
                points.remove(points.size() - 1);
                saveCsv();
                saveStatus = "last row deleted";
            }
        }
    }

    /** PIDF mode buttons. Changes are sent to the hub right away. */
    private void handlePidfInput() {
        double step = PIDF_STEPS[pidfStepIndex];
        boolean changed = false;
        if (gamepad1.dpadUpWasPressed()) { pidfP += step; changed = true; }
        if (gamepad1.dpadDownWasPressed()) { pidfP = Math.max(0, pidfP - step); changed = true; }
        if (gamepad1.dpadRightWasPressed()) { pidfF += step; changed = true; }
        if (gamepad1.dpadLeftWasPressed()) { pidfF = Math.max(0, pidfF - step); changed = true; }
        if (gamepad1.yWasPressed()) { pidfI += step; changed = true; }
        if (gamepad1.aWasPressed()) { pidfI = Math.max(0, pidfI - step); changed = true; }
        if (gamepad1.bWasPressed()) pidfStepIndex = (pidfStepIndex + 1) % PIDF_STEPS.length;
        if (gamepad1.backWasPressed()) {
            pidfP = OuttakeSetup.FLYWHEEL_P;
            pidfI = OuttakeSetup.FLYWHEEL_I;
            pidfF = OuttakeSetup.FLYWHEEL_F;
            changed = true;
        }
        if (changed) outtake.setPIDF(pidfP, pidfI, OuttakeSetup.FLYWHEEL_D, pidfF);
    }

    /**
     * One RT hold (with the flywheel on) = one burst. Records the lowest speed, how many times the
     * speed fell below READY (about one per ball), the slowest recovery back to READY, and the
     * highest motor current. Keeps measuring BURST_TAIL_MS after RT is released for the last ball.
     */
    private void updateBurst(boolean shootHeld, double actualSpeed, double amps) {
        if (!burstActive) {
            if (!shootHeld || !flywheelOn) return;
            burstActive = true;
            dipping = false;
            burstLowest = actualSpeed;
            burstSlowestMs = 0;
            burstMaxAmps = 0;
            burstDips = 0;
        }
        if (shootHeld) burstTailTimer.reset();
        burstLowest = Math.min(burstLowest, actualSpeed);
        burstMaxAmps = Math.max(burstMaxAmps, amps);

        boolean low = actualSpeed < targetSpeed - READY_TOLERANCE;
        if (low && !dipping) {
            dipping = true;
            dipTimer.reset();
            burstDips++;
        } else if (!low && dipping) {
            dipping = false;
            burstSlowestMs = Math.max(burstSlowestMs, dipTimer.milliseconds());
        }

        if (!flywheelOn || (!shootHeld && burstTailTimer.milliseconds() >= BURST_TAIL_MS)) {
            String recovery = dipping
                    ? String.format(Locale.US, "did NOT recover (still low after %.0f ms)", dipTimer.milliseconds())
                    : String.format(Locale.US, "slowest recovery %.0f ms", burstSlowestMs);
            lastBurst = String.format(Locale.US, "drop %.0f (lowest %.0f) | %s | dips %d | max %.1f A",
                    targetSpeed - burstLowest, burstLowest, recovery, burstDips, burstMaxAmps);
            burstActive = false;
        }
    }

    /** Clears every "was pressed" flag not already read this loop. */
    private void discardPresses() {
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();
        gamepad1.yWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.backWasPressed();
        gamepad1.leftStickButtonWasPressed();
    }

    @Override
    public void stop() {
        stopper.stop();
        // nectarBlocker.stop();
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
                out.write(String.format(Locale.US, "%.2f,%.0f,%.0f,%.1f,%.1f,%.1f,%.0f,%.0f,%.1f\n",
                        p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8]));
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
