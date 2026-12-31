package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.MecanumDrive;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * In-person test 4: how far off does the Pinpoint's position get in 2 minutes of driving?
 * Start on a tape mark, drive for 2 minutes, come back to the same mark. Whatever the position says then
 * is the error. Do three runs. Each run is saved in its own file.
 *
 * KEEP THE ROBOT STILL DURING INIT: creating Pedro's PinpointLocalizer recalibrates the Pinpoint's IMU
 * (its default reset mode, which our Constants don't change).
 *
 * GAMEPAD 1
 *   Left stick / right stick X   drive / turn, robot-centric, same directions as the match TeleOp
 *   Left bumper                  half / full power (starts at half)
 *   A                            robot still on the mark: position = 0, 0, 0 degrees and start the 2 minutes
 *   Y                            robot back on the mark and still, after 2 minutes: save the errors
 *   B                            emergency stop
 */
@TeleOp(name = "4 Odometry Drift Test", group = InPersonTestBase.GROUP)
public class OdometryDriftTest extends InPersonTestBase {

    private static final double RUN_TIME_S = 120;
    private static final int RUNS_NEEDED = 3;
    private static final double HALF_POWER = 0.5;
    private static final double FULL_POWER = 1.0;
    private static final double SAMPLE_TIME_S = 0.1; // 10 rows a second
    /** Slower than this counts as standing still. */
    private static final double STILL_IN_PER_S = 1.0;
    private static final double STILL_DEG_PER_S = 5.0;
    private static final double STICK_DEADBAND = 0.05;
    /** If the position never got this far from the mark in x or y, a pod may not be measuring. */
    private static final double MIN_TRAVEL_IN = 12;

    private final MecanumDrive drive = new MecanumDrive();
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint; // only used to read its status

    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime sampleTimer = new ElapsedTime();
    private boolean fullPower = false;
    private boolean running = false;
    private int badStatusLoops = 0;
    private double farthestX = 0, farthestY = 0;
    private final List<String> results = new ArrayList<>();
    private String message = "";

    @Override
    protected void initTest() {
        requireDevice(DcMotor.class, "left_front_motor");
        requireDevice(DcMotor.class, "right_front_motor");
        requireDevice(DcMotor.class, "left_back_motor");
        requireDevice(DcMotor.class, "right_back_motor");
        requireDevice(IMU.class, "imu"); // MecanumDrive sets it up, but this program doesn't use it
        String pinpointName = Constants.localizerConfig.name.get();
        requireDevice(GoBildaPinpointDriver.class, pinpointName);
        if (isAnyDeviceMissing()) return;
        drive.init(hardwareMap);
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig); // recalibrates the IMU
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, pinpointName);
    }

    @Override
    protected void showBeforeStart() {
        telemetry.addLine("ODOMETRY DRIFT TEST: KEEP THE ROBOT STILL DURING INIT.");
        telemetry.addLine("The Pinpoint recalibrates now. If the robot was moved, press STOP and INIT again.");
        telemetry.addLine("Put the robot on the tape mark. Clear space to drive.");
        showButtons();
    }

    @Override
    protected void startTest() {
        fullPower = false;
    }

    @Override
    protected void loopTest() {
        localizer.update();
        Pose pose = localizer.state().pose();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        boolean pinpointOk = status == GoBildaPinpointDriver.DeviceStatus.READY;

        // ---- Buttons (before driving, so A and Y see the robot as it is now) ----
        if (gamepad1.leftBumperWasPressed()) fullPower = !fullPower;
        if (gamepad1.aWasPressed()) startRun(pinpointOk, status);
        if (gamepad1.yWasPressed()) saveRun(pose);

        // ---- Drive ----
        driveRobot();

        // ---- Record ----
        if (running) {
            pose = localizer.state().pose();
            farthestX = Math.max(farthestX, Math.abs(pose.x()));
            farthestY = Math.max(farthestY, Math.abs(pose.y()));
            if (!pinpointOk) badStatusLoops++;
            if (sampleTimer.seconds() >= SAMPLE_TIME_S) {
                sampleTimer.reset();
                addRow(pose);
            }
        }

        // ---- Screen ----
        if (!running) {
            telemetry.addLine(results.size() >= RUNS_NEEDED ? "All " + RUNS_NEEDED + " runs are done."
                    : "Robot on the tape mark, standing still, then press A.");
        } else if (runTimer.seconds() < RUN_TIME_S) {
            telemetry.addData("DRIVE AROUND", "%.0f s left", RUN_TIME_S - runTimer.seconds());
        } else {
            telemetry.addLine(">>> DRIVE BACK TO THE TAPE MARK, stop, then press Y <<<");
        }
        telemetry.addData("Position", "x %.2f in | y %.2f in | heading %.1f deg",
                pose.x(), pose.y(), wrapDegrees(Math.toDegrees(pose.heading())));
        telemetry.addData("Power", "%s | Pinpoint %s", fullPower ? "FULL" : "HALF", status);
        showResults();
        if (!message.isEmpty()) telemetry.addLine(message);
        showButtons();
    }

    @Override
    protected void showWhileLocked() {
        showResults();
    }

    @Override
    protected void cutPower() {
        cutMotor(drive.frontLeftMotor);
        cutMotor(drive.frontRightMotor);
        cutMotor(drive.backLeftMotor);
        cutMotor(drive.backRightMotor);
    }

    @Override
    protected void endRunEarly(String reason) {
        if (!running) return;
        running = false;
        log.addNote("result", "INCOMPLETE: " + reason);
    }

    private void startRun(boolean pinpointOk, GoBildaPinpointDriver.DeviceStatus status) {
        if (running) {
            message = "A run is already going. To give up on it, press STOP and start over.";
        } else if (!pinpointOk) {
            // A dead Pinpoint would read 0, 0, 0 the whole time and look like a perfect result.
            message = "NOT STARTED: the Pinpoint says " + status + ". Check its cables.";
        } else if (!isRobotStill()) {
            message = "NOT STARTED: the robot is moving. Let go of the sticks and wait.";
        } else {
            localizer.setPose(new Pose(0, 0, 0));
            running = true;
            farthestX = 0;
            farthestY = 0;
            badStatusLoops = 0;
            message = "";
            log = new TestLog("odometry_drift", "4 Odometry Drift Test", "time_s,x_in,y_in,heading_deg,battery_v");
            log.addNote("time_s", "seconds since A was pressed");
            log.addNote("run_time_s", RUN_TIME_S);
            log.addNote("half_power", HALF_POWER);
            log.addNote("full_power", FULL_POWER);
            runTimer.reset();
            sampleTimer.reset();
            addRow(localizer.state().pose());
        }
    }

    private void saveRun(Pose pose) {
        if (!running) {
            message = "Press A first to start a run";
        } else if (runTimer.seconds() < RUN_TIME_S) {
            message = "NOT SAVED: the 2 minutes are not over yet";
        } else if (!isRobotStill()) {
            message = "NOT SAVED: the robot is moving. Let go of the sticks and wait.";
        } else {
            running = false;
            addRow(pose);
            double headingError = wrapDegrees(Math.toDegrees(pose.heading()));
            String result = String.format(Locale.US, "x %.2f in | y %.2f in | straight line %.2f in | heading %.1f deg",
                    pose.x(), pose.y(), Math.hypot(pose.x(), pose.y()), headingError);
            log.addNote("result", result);
            log.addNote("farthest_from_mark", String.format(Locale.US, "x %.0f in | y %.0f in", farthestX, farthestY));
            log.addNote("loops_with_bad_pinpoint_status", badStatusLoops);
            if (farthestX < MIN_TRAVEL_IN || farthestY < MIN_TRAVEL_IN) {
                String warning = String.format(Locale.US, "farthest was only x %.0f in, y %.0f in: check the pods",
                        farthestX, farthestY);
                log.addNote("warning", warning);
                result += " | " + warning;
            }
            log.save();
            results.add(result);
            message = "Run saved";
        }
    }

    private void addRow(Pose pose) {
        log.addRow(String.format(Locale.US, "%.3f,%.3f,%.3f,%.2f,%s", runTimer.seconds(), pose.x(), pose.y(),
                wrapDegrees(Math.toDegrees(pose.heading())), TestLog.cell(readBatteryVolts(), 2)));
    }

    /** Same stick directions as AllianceTeleOpBase. */
    private void driveRobot() {
        double forward = -gamepad1.left_stick_y * 1.2;
        double strafe = gamepad1.left_stick_x;                      // + = right
        double turn = drive.squareWithSign(gamepad1.right_stick_x); // + = turn right

        // MecanumDrive scales down anything over 1, which would undo a simple "times 0.5". So do the same
        // scaling here first, then apply the power limit: no wheel can get more than the limit.
        double scale = Math.max(1.0, Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
        double limit = fullPower ? FULL_POWER : HALF_POWER;
        drive.drive(forward / scale * limit, strafe / scale * limit, turn / scale * limit);
    }

    private boolean isRobotStill() {
        boolean sticksReleased = Math.abs(gamepad1.left_stick_x) < STICK_DEADBAND
                && Math.abs(gamepad1.left_stick_y) < STICK_DEADBAND
                && Math.abs(gamepad1.right_stick_x) < STICK_DEADBAND;
        Velocity velocity = localizer.state().velocity();
        return sticksReleased && Math.hypot(velocity.vx, velocity.vy) < STILL_IN_PER_S
                && Math.abs(Math.toDegrees(velocity.omega)) < STILL_DEG_PER_S;
    }

    private void showResults() {
        telemetry.addData("Runs saved", "%d of %d", results.size(), RUNS_NEEDED);
        for (int i = 0; i < results.size(); i++) {
            telemetry.addData("  Error " + (i + 1), results.get(i));
        }
    }

    private void showButtons() {
        telemetry.addLine("-----------------------------");
        telemetry.addLine("Left stick drive | right stick turn | LB half/full power | B emergency stop");
        telemetry.addLine("A start a run (on the mark, still) | Y save the errors (back on the mark, still)");
    }

    /** Puts an angle in the range -180 to 180. */
    private static double wrapDegrees(double angle) {
        return Math.IEEEremainder(angle, 360);
    }
}
