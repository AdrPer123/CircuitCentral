package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.ShotFeeder;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.Stopper;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Locale;

/**
 * In-person test 2: how much does the flywheel slow down during four quick shots?
 * For the old robot, with four POLLEN loaded. Do it three times. Each burst is saved in its own file.
 *
 * GAMEPAD 1
 *   X                     flywheel ON / OFF
 *   D-pad up / down       target speed + / - 50 RPM (not while recording)
 *   Right bumper          intake ON / OFF
 *   Right trigger (hold)  shoot, with the kick and stopper positions saved in ShotFeeder and Stopper
 *   B                     emergency stop
 *
 * It records from 0.5 s before the trigger until 2 s after it is let go. All speeds are the MOTOR's RPM:
 * the old robot's belt ratio has not been checked, so the wheel may turn at another speed.
 * The turret and the drive motors get no power.
 */
@TeleOp(name = "2 Flywheel Burst Log", group = InPersonTestBase.GROUP)
public class FlywheelBurstLog extends InPersonTestBase {

    private static final double START_RPM = 2400;  // what the match formula gives at 50 in
    private static final double RPM_STEP = 50;
    private static final double MIN_RPM = 500;
    private static final double MAX_RPM = 3000;
    private static final double INTAKE_POWER = 1.0;
    private static final double RECORD_BEFORE_S = 0.5;
    private static final double RECORD_AFTER_S = 2.0;
    private static final int BURSTS_NEEDED = 3;
    private static final int SHOTS_PER_BURST = 4;
    /** A slowdown only counts as a dip if it gets this deep. The hub reports speed in jumps of about
     *  43 RPM, so a smaller limit would count noise as shots. */
    private static final double DIP_MIN_DEPTH_RPM = 110;

    /** One loop's readings, kept for the summary. */
    private static class Sample {
        double timeS, targetRpm, measuredRpm, batteryV;
        String row; // already formatted, so the loop that ends a run isn't slowed down by thousands of rows
    }

    private final FlywheelGuard flywheel = new FlywheelGuard(MAX_RPM);
    private final IntakeSetup intake = new IntakeSetup();
    private final Stopper stopper = new Stopper();
    private final ShotFeeder shotFeeder = new ShotFeeder(stopper);

    private double chosenRpm = START_RPM;
    private boolean flywheelOn = false;
    private boolean intakeOn = false;

    private final Deque<Sample> beforeTrigger = new ArrayDeque<>(); // the last RECORD_BEFORE_S seconds
    private final List<Sample> beforeSamples = new ArrayList<>();   // this burst, before the trigger
    private final List<Sample> burstSamples = new ArrayList<>();    // this burst, from the trigger on
    private boolean recording = false;
    private double lastTriggerTimeS = 0;
    private int burstCount = 0;
    private List<String> summary = new ArrayList<>();

    @Override
    protected void initTest() {
        requireDevice(DcMotorEx.class, FlywheelGuard.MOTOR_NAME);
        requireDevice(DcMotor.class, "left_intake_motor");
        requireDevice(DcMotor.class, "right_intake_motor");
        requireDevice(Servo.class, "stopper_servo");
        if (isAnyDeviceMissing()) return;
        flywheel.init(hardwareMap, false);
        intake.init(hardwareMap);
        stopper.init(hardwareMap); // doesn't move until START
    }

    @Override
    protected void showBeforeStart() {
        telemetry.addLine("FLYWHEEL BURST LOG: load four POLLEN.");
        telemetry.addLine("Safety glasses on, nobody in front of the shooter.");
        telemetry.addLine("At START the stopper closes. Nothing else moves by itself.");
        showButtons();
    }

    @Override
    protected void startTest() {
        stopper.close(); // blocks the balls
        shotFeeder.reset();
    }

    @Override
    protected void loopTest() {
        if (!flywheelIsSafe(flywheel)) return;

        // ---- Buttons ----
        if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;
        if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        if (!recording) {
            if (up) chosenRpm = Math.min(MAX_RPM, chosenRpm + RPM_STEP);
            if (down) chosenRpm = Math.max(MIN_RPM, chosenRpm - RPM_STEP);
        }

        // ---- Flywheel, stopper and intake ----
        flywheel.setTargetRpm(flywheelOn ? chosenRpm : 0);
        boolean shooting = isTriggerHeld() && flywheelOn; // never push balls into a stopped wheel
        boolean wasAtSpeed = flywheel.isAtSpeed();
        intake.setIntakePow(shotFeeder.update(shooting, intakeOn ? INTAKE_POWER : 0));

        // ---- Record ----
        Sample sample = takeSample(shooting);
        if (shooting && !recording) startRecording(wasAtSpeed);
        if (recording) {
            burstSamples.add(sample);
            log.addRow(sample.row);
            if (shooting) lastTriggerTimeS = sample.timeS;
            if (!flywheelOn) {
                finishRecording("flywheel was turned off");
            } else if (sample.timeS - lastTriggerTimeS >= RECORD_AFTER_S) {
                finishRecording(null);
            } else if (log.isFull()) {
                finishRecording("too many rows");
            }
        } else {
            beforeTrigger.addLast(sample);
            while (sample.timeS - beforeTrigger.peekFirst().timeS > RECORD_BEFORE_S) beforeTrigger.removeFirst();
        }

        // ---- Screen ----
        telemetry.addData("Flywheel MOTOR", "%s | target %.0f RPM | measured %.0f | %s", flywheelOn ? "ON" : "OFF",
                chosenRpm, flywheel.getMeasuredRpm(), flywheel.isAtSpeed() ? "READY" : "not ready");
        telemetry.addData("Intake", "%s | stopper %s | battery %.2f V", intakeOn ? "ON" : "OFF",
                stopper.isIn() ? "closed" : "OPEN", sample.batteryV);
        telemetry.addData("Bursts saved", "%d of %d%s", burstCount, BURSTS_NEEDED, recording ? " | RECORDING..." : "");
        showSummary();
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
        if (recording) finishRecording(reason);
    }

    private Sample takeSample(boolean shooting) {
        Sample sample = new Sample();
        sample.timeS = programTimer.seconds();
        sample.targetRpm = flywheel.getTargetRpm();
        sample.measuredRpm = flywheel.getMeasuredRpm();
        sample.batteryV = readBatteryVolts();
        double amps = readFlywheelAmps(flywheel);
        sample.row = String.format(Locale.US, "%.3f,%.0f,%.0f,%d,%s,%s,%d,%d", sample.timeS, sample.targetRpm,
                sample.measuredRpm, flywheel.getEncoderTicks(), TestLog.cell(amps, 2), TestLog.cell(sample.batteryV, 2),
                shooting ? 1 : 0, stopper.isIn() ? 0 : 1);
        return sample;
    }

    private void startRecording(boolean wasAtSpeed) {
        recording = true;
        beforeSamples.clear();
        beforeSamples.addAll(beforeTrigger);
        beforeTrigger.clear();
        burstSamples.clear();
        summary = new ArrayList<>();

        log = new TestLog("flywheel_burst", "2 Flywheel Burst Log",
                "time_s,target_rpm,measured_rpm,encoder_ticks,current_amps,battery_v,trigger_held,stopper_open");
        log.addNote("speeds", "RPM of the MOTOR, not the wheel (belt ratio not checked)");
        log.addNote("max_rpm", MAX_RPM);
        log.addNote("record_before_s", RECORD_BEFORE_S);
        log.addNote("record_after_s", RECORD_AFTER_S);
        log.addNote("dip_min_depth_rpm", DIP_MIN_DEPTH_RPM);
        log.addNote("recovered_within_rpm", FlywheelGuard.READY_TOLERANCE_RPM);
        log.addNote("shot_feeder", shotFeeder.summary());
        log.addNote("intake_on", intakeOn);
        if (!wasAtSpeed) log.addNote("warning", "the flywheel was not at speed when the trigger was pulled");
        for (Sample sample : beforeSamples) log.addRow(sample.row);
    }

    /** @param problem why the run ended early, or null if it ended normally */
    private void finishRecording(String problem) {
        recording = false;
        summary = summarize(beforeSamples, burstSamples);
        if (problem == null) {
            burstCount++;
        } else {
            summary.add("INCOMPLETE, not counted: " + problem);
        }
        for (String line : summary) log.addNote("result", line);
        log.save();
    }

    /**
     * A dip starts when the speed falls more than READY_TOLERANCE_RPM below the target and ends when it is
     * back within it. It only counts if it got at least DIP_MIN_DEPTH_RPM deep. Two shots so close together
     * that the wheel can't recover between them look like one dip, so the count can be under four.
     */
    private static List<String> summarize(List<Sample> before, List<Sample> burst) {
        double speedBefore = 0;
        for (Sample sample : before) speedBefore += sample.measuredRpm / before.size();

        double lowestRpm = Double.NaN, lowestVolts = Double.NaN;
        int dips = 0;
        StringBuilder recoveries = new StringBuilder();
        boolean reachedSpeed = false; // don't count a wheel that is still speeding up as a dip
        boolean below = false;
        double belowSinceS = 0, deepestRpm = 0;

        for (Sample sample : burst) {
            if (Double.isNaN(lowestVolts) || sample.batteryV < lowestVolts) lowestVolts = sample.batteryV;
            if (sample.targetRpm == 0) continue; // the wheel was turned off here
            double shortfall = sample.targetRpm - sample.measuredRpm;
            boolean low = shortfall > FlywheelGuard.READY_TOLERANCE_RPM;
            if (!low) reachedSpeed = true;
            if (!reachedSpeed) continue;

            if (Double.isNaN(lowestRpm) || sample.measuredRpm < lowestRpm) lowestRpm = sample.measuredRpm;
            if (low && !below) {
                below = true;
                belowSinceS = sample.timeS;
                deepestRpm = 0;
            }
            if (low) {
                deepestRpm = Math.max(deepestRpm, shortfall);
            } else if (below) {
                below = false;
                if (deepestRpm >= DIP_MIN_DEPTH_RPM) {
                    dips++;
                    recoveries.append(String.format(Locale.US, "%s%.2f s", dips > 1 ? ", " : "", sample.timeS - belowSinceS));
                }
            }
        }
        if (below && deepestRpm >= DIP_MIN_DEPTH_RPM) {
            dips++;
            recoveries.append(dips > 1 ? ", " : "").append("did not recover");
        }

        List<String> lines = new ArrayList<>();
        lines.add(before.isEmpty() ? "Speed before the first shot: no data"
                : String.format(Locale.US, "Speed before the first shot: %.0f RPM", speedBefore));
        lines.add(reachedSpeed ? String.format(Locale.US, "Lowest speed: %.0f RPM", lowestRpm)
                : "The flywheel never reached its target speed");
        lines.add(String.format(Locale.US, "Dips found: %d%s", dips, dips == SHOTS_PER_BURST ? ""
                : " (expected " + SHOTS_PER_BURST + ", so check the file)"));
        lines.add("Time to recover after each dip: " + (dips == 0 ? "-" : recoveries.toString()));
        lines.add(Double.isNaN(lowestVolts) ? "Lowest battery: no reading"
                : String.format(Locale.US, "Lowest battery: %.2f V", lowestVolts));
        return lines;
    }

    private void showSummary() {
        if (summary.isEmpty()) return;
        telemetry.addLine("--------- LAST BURST ---------");
        for (String line : summary) telemetry.addLine(line);
    }

    private void showButtons() {
        telemetry.addLine("-----------------------------");
        telemetry.addLine("X flywheel | D-pad up/down speed | RB intake | B emergency stop");
        telemetry.addLine("Hold RT to shoot when it says READY. It works only while the flywheel is ON.");
    }
}
