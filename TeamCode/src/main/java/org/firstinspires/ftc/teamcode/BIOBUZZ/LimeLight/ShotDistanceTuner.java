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

import java.io.File;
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
 * the robot starts at (8, 8, 0 deg), the goal ("hive") point is chosen by which quarter of
 * the field the robot is in, and distance = straight line from the robot to that point.
 * The turret auto-aims at the same point.
 *
 * SETUP: place the robot at (8, 8) facing 0 deg (same start as PDTuningWithOdometry), then INIT.
 *
 * EVERYTHING IS ON GAMEPAD 1. Press the RIGHT STICK IN to switch SHOOT mode <-> SERVO TUNE mode.
 *
 * SHOOT mode
 *   Left stick / right stick X   drive (field-centric) / turn
 *   X                            flywheel ON / OFF
 *   D-pad up / down              flywheel speed + / - (by the step size)
 *   B                            step size: 100 / 25 / 5 ticks/sec
 *   D-pad left / right           hood - / +
 *   Right bumper                 intake ON / OFF
 *   A (hold)                     stopper OUT + feed a ball into the flywheel (release = stopper IN)
 *   Y                            SAVE a data point (distance, speed, hood)
 *   Back                         delete the last saved point
 *   Left bumper                  flower opener arms UP / DOWN
 *
 * SERVO TUNE mode (feeder off, intake/flywheel keep their current state; sticks still drive)
 *   Left bumper          flower arms UP / DOWN
 *   D-pad up / down      left flower arm + / -
 *   Y / A                right flower arm + / -
 *   B                    flower arm step size 0.05 / 0.01 / 0.005
 *   Right bumper         stopper IN / OUT
 *   D-pad right / left   stopper + / -
 *   X                    stopper step size 0.05 / 0.01 / 0.005
 *   Leaving tune mode puts the stopper back IN.
 *
 * Saved points are shown on screen as Desmos rows and written to
 * /sdcard/FIRST/ShotDistanceData.csv on the Control Hub.
 */
@TeleOp(name = "Shot Distance Tuner", group = "Tuning")
public class ShotDistanceTuner extends OpMode {

    // ---- Same values as PDTuningWithOdometry ------------------------------------------------
    private final Pose startPose = new Pose(8.0, 8.0, Math.toRadians(0));
    private static final double TICKS_PER_TURRET_REV = 4.0 * 536.7; // gear ratio x motor ticks
    // -------------------------------------------------------------------------------------------

    private static final double[] SPEED_STEPS = {100, 25, 5};
    private static final double HOOD_STEP = 0.01;
    private static final double MAX_SPEED = 2400;   // goBILDA 6000 RPM cannot hold much more under load
    /** Within this many ticks/sec of the target counts as "ready to shoot". */
    private static final double READY_TOLERANCE = 30;
    private static final int POINTS_SHOWN = 10;
    private static final String CSV_NAME = "ShotDistanceData.csv";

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
    private boolean tuneMode = false;   // right stick button toggles SERVO TUNE mode
    private final List<double[]> points = new ArrayList<>();   // {distance, targetSpeed, actualSpeed, hood}
    private String saveStatus = "";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);
        flowerOpener.init(hardwareMap);
        stopper.init(hardwareMap);
        telemetry.addLine("Place the robot at (8, 8) facing 0 deg, then press START.");
        telemetry.addData("Data file", csvFile().getPath());
    }

    @Override
    public void start() {
        turret.start();
        follower.setPose(startPose);
        flowerOpener.raise(); // arms start straight up
        stopper.close(); // stopper starts IN so pre-loaded balls stay put
        tuneMode = false;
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
        hiveY = pose.y() <= 72 ? 55.0 : 89.0;
        double distance = Math.hypot(hiveX - pose.x(), hiveY - pose.y());

        // ---- Turret auto-aim at the goal (same as PDTuningWithOdometry) ----
        double localTurretAngle = TurretMechanismAdvanced.turret.getCurrentPosition() * 360 / TICKS_PER_TURRET_REV;
        double globalTurretAngle = Math.toDegrees(pose.heading()) + localTurretAngle;
        double turretError = wrapDegrees(Math.toDegrees(Math.atan2(hiveY - pose.y(), hiveX - pose.x())) - globalTurretAngle);
        turret.update(true, turretError, localTurretAngle);

        // ---- Mode switch: right stick button ----
        if (gamepad1.rightStickButtonWasPressed()) {
            tuneMode = !tuneMode;
            if (!tuneMode) stopper.close(); // back to SHOOT mode with the stopper blocking
        }

        // Flower arms toggle on LB in both modes
        if (gamepad1.leftBumperWasPressed()) flowerOpener.toggle();

        if (tuneMode) {
            // ---- SERVO TUNE mode ----
            flowerOpener.handleTuningInput(gamepad1); // D-pad up/down, Y/A, B
            stopper.handleTuningInput(gamepad1);      // RB, D-pad right/left, X
            outtake.Servo_stop();                     // never feed while tuning
            // Read and discard so these presses don't fire after leaving tune mode
            gamepad1.backWasPressed();
            gamepad1.aWasReleased();
        } else {
            // ---- SHOOT mode: flywheel speed and hood ----
            if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;
            if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % SPEED_STEPS.length;
            if (gamepad1.dpadUpWasPressed()) targetSpeed = Math.min(MAX_SPEED, targetSpeed + SPEED_STEPS[stepIndex]);
            if (gamepad1.dpadDownWasPressed()) targetSpeed = Math.max(0, targetSpeed - SPEED_STEPS[stepIndex]);
            if (gamepad1.dpadRightWasPressed()) setHood(outtake.hood_position + HOOD_STEP);
            if (gamepad1.dpadLeftWasPressed()) setHood(outtake.hood_position - HOOD_STEP);

            // ---- Intake and feeder ----
            if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
            // Holding A opens the stopper and feeds; letting go closes the stopper again.
            if (gamepad1.aWasPressed()) stopper.open();
            if (gamepad1.aWasReleased()) stopper.close();
            if (gamepad1.a) outtake.Servo_release(); else outtake.Servo_stop();
        }

        outtake.setOuttakeVelocity(flywheelOn ? targetSpeed : 0);
        double actualSpeed = outtake.getOuttakeVelocity();
        boolean ready = flywheelOn && Math.abs(actualSpeed - targetSpeed) <= READY_TOLERANCE;
        intake.setIntakePow(intakeOn ? 1.0 : 0.0);

        // ---- Record data points (SHOOT mode only) ----
        if (!tuneMode) {
            if (gamepad1.yWasPressed()) {
                points.add(new double[]{distance, targetSpeed, actualSpeed, outtake.hood_position});
                saveCsv();
            }
            if (gamepad1.backWasPressed() && !points.isEmpty()) {
                points.remove(points.size() - 1);
                saveCsv();
            }
        }

        // ---- Telemetry ----
        telemetry.addData("MODE", tuneMode ? "SERVO TUNE  (right stick = back to SHOOT)"
                                           : "SHOOT  (right stick = SERVO TUNE)");
        telemetry.addData("DISTANCE TO GOAL", "%.1f in", distance);
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF  (X)");
        telemetry.addData("Target speed", "%.0f ticks/sec  (D-pad up/down, step %.0f with B)", targetSpeed, SPEED_STEPS[stepIndex]);
        telemetry.addData("Actual speed", "%.0f ticks/sec", actualSpeed);
        telemetry.addData("Ready to shoot", ready ? "YES" : "no");
        telemetry.addData("Hood", "%.2f  (D-pad left/right)", outtake.hood_position);
        telemetry.addLine("-----------------------------");
        telemetry.addData("Robot", "x %.1f  y %.1f  heading %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Goal point", "(%.0f, %.0f)", hiveX, hiveY);
        telemetry.addData("Turret error", "%.1f deg", turretError);
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF  (right bumper)");
        flowerOpener.addTelemetry(telemetry); // left bumper toggles
        stopper.addTelemetry(telemetry); // gp1 A opens while held; gp2 RB toggles
        telemetry.addLine("-----------------------------");
        telemetry.addLine(String.format(Locale.US, "SAVED POINTS: %d   (Y = save, Back = undo)  %s", points.size(), saveStatus));
        telemetry.addLine("distance, speed   [hood]");
        for (int i = Math.max(0, points.size() - POINTS_SHOWN); i < points.size(); i++) {
            double[] p = points.get(i);
            telemetry.addLine(String.format(Locale.US, "%.1f, %.0f   [%.2f]", p[0], p[1], p[3]));
        }
    }

    @Override
    public void stop() {
        outtake.setOuttakeVelocity(0);
        outtake.Servo_stop();
        intake.setIntakePow(0);
    }

    private void setHood(double position) {
        double clamped = Math.max(0, Math.min(1, position));
        outtake.hood_servo_adjust(clamped - outtake.hood_position);
    }

    private static File csvFile() {
        return new File(AppUtil.ROOT_FOLDER, CSV_NAME);
    }

    /** Rewrites the whole file each time, so an undo is reflected too. */
    private void saveCsv() {
        try (FileWriter out = new FileWriter(csvFile(), false)) {
            out.write("distance_in,target_speed,actual_speed,hood\n");
            for (double[] p : points) {
                out.write(String.format(Locale.US, "%.2f,%.0f,%.0f,%.3f\n", p[0], p[1], p[2], p[3]));
            }
            saveStatus = "(saved to file)";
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
