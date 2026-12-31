package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.ShotFeeder;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.Stopper;

import java.util.Locale;

/**
 * In-person test 3: how much does the landing spot vary? The old robot stays still and fires 10 shots,
 * with one POLLEN loaded each time. A person marks and measures where each one lands.
 *
 * GAMEPAD 1
 *   X                 flywheel ON / OFF
 *   D-pad up / down   target speed + / - 50 RPM, only while the flywheel is OFF and before the first shot,
 *                     so all 10 shots use the same speed
 *   Right bumper      intake ON / OFF, to load one POLLEN. The stopper stays closed, so this never shoots.
 *   Right trigger     one shot per pull. Ignored unless the screen says READY.
 *   Back              mark the last shot as a misfire (void = 1). It doesn't count toward the 10.
 *   B                 emergency stop
 *
 * One pull runs the same feed for FEED_TIME_S every time, however long the trigger is held.
 * The drive and turret motors get no power. The turret is on BRAKE, so point it straight ahead by hand first.
 * distance_in and side_in stay empty in the file. Fill them in from the tape measure.
 */
@TeleOp(name = "3 Landing Test", group = InPersonTestBase.GROUP)
public class LandingTest extends InPersonTestBase {

    private static final double START_RPM = 2400;
    private static final double RPM_STEP = 50;
    private static final double MIN_RPM = 500;
    private static final double MAX_RPM = 3000;
    private static final double INTAKE_POWER = 1.0;
    private static final int SHOTS_NEEDED = 10;
    /** READY = within 64 RPM of the target for this long. */
    private static final double READY_TIME_S = 0.5;
    /** How long one shot feeds. ShotFeeder's two kicks take up the first 0.66 s of it. */
    private static final double FEED_TIME_S = 1.5;
    /** Keep watching for the lowest speed this long after feeding ends. */
    private static final double WATCH_AFTER_FEED_S = 0.5;

    private enum State { WAITING, FEEDING, WATCHING }

    private final FlywheelGuard flywheel = new FlywheelGuard(MAX_RPM);
    private final IntakeSetup intake = new IntakeSetup();
    private final Stopper stopper = new Stopper();
    private final ShotFeeder shotFeeder = new ShotFeeder(stopper);

    private final ElapsedTime atSpeedTimer = new ElapsedTime(); // time since the speed was last wrong
    private final ElapsedTime shotTimer = new ElapsedTime();
    private State state = State.WAITING;
    private double chosenRpm = START_RPM;
    private boolean flywheelOn = false;
    private boolean intakeOn = false;
    private boolean triggerWasHeld = false;

    private int goodShots = 0;
    private String message = "";

    // The newest shot. Kept until the next one, so Back can still mark it as a misfire.
    private boolean haveLastShot = false, lastShotIsVoid = false;
    private int shotNumber = 0;
    private double shotTimeS, shotTargetRpm, rpmAtTrigger, lowestRpmAfter, shotBatteryV;

    // Highest and lowest speed at the trigger, over the shots that count.
    private final double[] countedRpms = new double[SHOTS_NEEDED];

    @Override
    protected void initTest() {
        requireDevice(DcMotorEx.class, FlywheelGuard.MOTOR_NAME);
        requireDevice(DcMotor.class, "left_intake_motor");
        requireDevice(DcMotor.class, "right_intake_motor");
        requireDevice(Servo.class, "stopper_servo");
        requireDevice(DcMotorEx.class, "turret_motor");
        if (isAnyDeviceMissing()) return;
        flywheel.init(hardwareMap, false);
        intake.init(hardwareMap);
        stopper.init(hardwareMap); // doesn't move until START
        hardwareMap.get(DcMotorEx.class, "turret_motor").setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    protected void showBeforeStart() {
        telemetry.addLine("LANDING TEST: POINT THE TURRET STRAIGHT AHEAD BY HAND FIRST.");
        telemetry.addLine("Mark where the robot stands, so it can be put back if it moves.");
        telemetry.addLine("Safety glasses on, nobody in front of the shooter.");
        telemetry.addLine("At START the stopper closes. Nothing else moves by itself.");
        showButtons();
    }

    @Override
    protected void startTest() {
        stopper.close();
        shotFeeder.reset();
        atSpeedTimer.reset();
        log = new TestLog("landing", "3 Landing Test",
                "time_s,shot,target_rpm,rpm_at_trigger,lowest_rpm_after,battery_v,void,distance_in,side_in");
        log.addNote("speeds", "RPM of the MOTOR, not the wheel (belt ratio not checked)");
        log.addNote("max_rpm", MAX_RPM);
        log.addNote("ready", "within " + FlywheelGuard.READY_TOLERANCE_RPM + " RPM for " + READY_TIME_S + " s");
        log.addNote("feed_time_s", FEED_TIME_S);
        log.addNote("watch_after_feed_s", WATCH_AFTER_FEED_S);
        log.addNote("shot_feeder", shotFeeder.summary());
        log.addNote("void", "1 = misfire, doesn't count. The next shot reuses its number.");
        log.addNote("fill_in_by_hand", "distance_in and side_in");
    }

    @Override
    protected void loopTest() {
        if (!flywheelIsSafe(flywheel)) return;

        // ---- Buttons ----
        if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;
        if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        if (up || down) {
            if (flywheelOn || haveLastShot) {
                message = haveLastShot ? "Speed is locked after the first shot" : "Turn the flywheel OFF to change the speed";
            } else {
                chosenRpm = Math.max(MIN_RPM, Math.min(MAX_RPM, chosenRpm + (up ? RPM_STEP : -RPM_STEP)));
            }
        }
        if (gamepad1.backWasPressed()) markMisfire();

        flywheel.setTargetRpm(flywheelOn ? chosenRpm : 0);
        if (!flywheel.isAtSpeed()) atSpeedTimer.reset();
        boolean ready = state == State.WAITING && goodShots < SHOTS_NEEDED && atSpeedTimer.seconds() >= READY_TIME_S;

        // ---- One shot per trigger pull ----
        boolean triggerHeld = isTriggerHeld();
        if (triggerHeld && !triggerWasHeld && state == State.WAITING) {
            if (ready) {
                beginShot();
            } else {
                message = goodShots >= SHOTS_NEEDED ? "All " + SHOTS_NEEDED + " shots are done"
                        : "Not READY: let go, wait for READY, pull again";
            }
        }
        triggerWasHeld = triggerHeld;

        if (state != State.WAITING) {
            lowestRpmAfter = Math.min(lowestRpmAfter, flywheel.getMeasuredRpm());
            if (!flywheelOn) {
                finishShot(true, "flywheel turned off during the shot");
            } else if (state == State.FEEDING && shotTimer.seconds() >= FEED_TIME_S) {
                state = State.WATCHING;
            } else if (state == State.WATCHING && shotTimer.seconds() >= FEED_TIME_S + WATCH_AFTER_FEED_S) {
                finishShot(false, null);
            }
        }
        // During a shot ShotFeeder uses its own feed power, so RB doesn't change how a shot is fed.
        intake.setIntakePow(shotFeeder.update(state == State.FEEDING, intakeOn ? INTAKE_POWER : 0));

        // ---- Screen ----
        telemetry.addLine(state != State.WAITING ? ">>> SHOOTING <<<" : ready ? ">>> READY <<<" : "not ready");
        telemetry.addData("Flywheel MOTOR", "%s | target %.0f RPM | measured %.0f",
                flywheelOn ? "ON" : "OFF", chosenRpm, flywheel.getMeasuredRpm());
        telemetry.addData("Intake", "%s | stopper %s", intakeOn ? "ON" : "OFF", stopper.isIn() ? "closed" : "OPEN");
        showSummary();
        if (!message.isEmpty()) telemetry.addLine(message);
        showButtons();
    }

    @Override
    protected void showWhileLocked() {
        flywheel.update();
        telemetry.addData("Flywheel MOTOR", "%.0f RPM", flywheel.getMeasuredRpm());
        showSummary();
    }

    @Override
    protected void cutPower() {
        flywheel.stopWheel();
        cutMotor(intake.intakeMotorLeft);
        cutMotor(intake.intakeMotorRight);
        stopper.stop(); // the servo goes limp
    }

    @Override
    protected void endRunEarly(String reason) {
        if (state != State.WAITING) finishShot(true, reason);
    }

    private void beginShot() {
        state = State.FEEDING;
        shotTimer.reset();
        haveLastShot = true;
        lastShotIsVoid = false;
        shotNumber = goodShots + 1;
        shotTimeS = programTimer.seconds();
        shotTargetRpm = chosenRpm;
        rpmAtTrigger = flywheel.getMeasuredRpm();
        lowestRpmAfter = rpmAtTrigger;
        shotBatteryV = readBatteryVolts();
        message = "";
    }

    private void finishShot(boolean isVoid, String problem) {
        state = State.WAITING;
        lastShotIsVoid = isVoid;
        if (!isVoid) {
            countedRpms[goodShots] = rpmAtTrigger;
            goodShots++;
        }
        log.addRow(shotRow());
        log.save(); // one short row per shot, so saving here is fine
        message = isVoid ? "Shot " + shotNumber + " is void: " + problem
                : "Shot " + shotNumber + " saved. Mark where it landed. No ball came out? Press Back.";
    }

    private void markMisfire() {
        if (state != State.WAITING) {
            message = "Wait until the shot is finished, then press Back";
        } else if (!haveLastShot || lastShotIsVoid) {
            message = "There is no shot to mark as a misfire";
        } else {
            lastShotIsVoid = true;
            goodShots--; // its number and its place in countedRpms are used again
            log.replaceLastRow(shotRow());
            log.save();
            message = "Shot " + shotNumber + " is marked as a misfire. Shoot number " + shotNumber + " again.";
        }
    }

    private String shotRow() {
        return String.format(Locale.US, "%.3f,%d,%.0f,%.0f,%.0f,%s,%d,,", shotTimeS, shotNumber, shotTargetRpm,
                rpmAtTrigger, lowestRpmAfter, TestLog.cell(shotBatteryV, 2), lastShotIsVoid ? 1 : 0);
    }

    private void showSummary() {
        telemetry.addData("Good shots", "%d of %d%s", goodShots, SHOTS_NEEDED,
                goodShots >= SHOTS_NEEDED ? " | DONE: press X to stop the flywheel" : "");
        if (goodShots == 0) return;
        double lowest = countedRpms[0], highest = countedRpms[0];
        for (int i = 1; i < goodShots; i++) {
            lowest = Math.min(lowest, countedRpms[i]);
            highest = Math.max(highest, countedRpms[i]);
        }
        telemetry.addData("Speed at the trigger", "lowest %.0f | highest %.0f RPM", lowest, highest);
    }

    private void showButtons() {
        telemetry.addLine("-----------------------------");
        telemetry.addLine("X flywheel | D-pad up/down speed (flywheel OFF) | B emergency stop");
        telemetry.addLine("RB intake | RT one shot when READY | Back = last shot was a misfire");
    }
}
