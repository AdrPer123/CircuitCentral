package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * In-person test 5: which batteries hold their voltage best?
 * For the old robot, with the wheels off the floor and NO POLLEN loaded. Only the flywheel motor gets power.
 *
 * GAMEPAD 1
 *   D-pad up / down   battery number, 1 to 20 (written on the battery with tape). Pick it before starting.
 *   Y                 start. The test then runs by itself for up to about 3 minutes.
 *   B                 emergency stop
 *
 * It measures the resting voltage for 3 s, then does 10 runs: speed up to 3000 RPM, hold for 1 s, and coast
 * until under 200 RPM. One motor is only a light load, so passing the 9 V check doesn't prove that a battery is
 * good enough for matches. Fully charge every battery first, test them all, and compare their lowest voltages.
 */
@TeleOp(name = "5 Battery Test", group = InPersonTestBase.GROUP)
public class BatteryTest extends InPersonTestBase {

    private static final double MAX_RPM = 3000;
    private static final double TARGET_RPM = 3000;
    private static final int RUNS = 10;
    private static final double REST_TIME_S = 3.0;
    private static final double HOLD_TIME_S = 1.0;
    private static final double SPEED_UP_LIMIT_S = 4.0;
    private static final double COAST_LIMIT_S = 15.0;
    private static final double COAST_UNTIL_RPM = 200;
    private static final double PRACTICE_ONLY_BELOW_V = 9.0;
    private static final int LAST_BATTERY_NUMBER = 20;
    /** Rows while resting and coasting, when little changes. Speeding up and holding log every loop.
     *  Otherwise 10 long coasts could fill the log before the test ends. */
    private static final double SLOW_SAMPLE_TIME_S = 0.05;

    private enum Phase { CHOOSE_BATTERY, REST, SPEED_UP, HOLD, COAST, DONE }

    private final FlywheelGuard flywheel = new FlywheelGuard(MAX_RPM);
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime sampleTimer = new ElapsedTime();
    private Phase phase = Phase.CHOOSE_BATTERY;
    private int batteryNumber = 1;
    private int run = 0;

    private double restSumV = 0;
    private int restReadings = 0;
    private double lowestV = Double.NaN;
    private double shortestSpeedUpS = Double.NaN, longestSpeedUpS = Double.NaN;
    private int speedUpTimeouts = 0, coastTimeouts = 0;
    private String endedEarly = null;

    @Override
    protected void initTest() {
        requireDevice(DcMotorEx.class, FlywheelGuard.MOTOR_NAME);
        if (isAnyDeviceMissing()) return;
        flywheel.init(hardwareMap, false);
    }

    @Override
    protected void showBeforeStart() {
        telemetry.addLine("BATTERY TEST: wheels off the floor, NO POLLEN loaded.");
        telemetry.addLine("Nothing moves at START. Pick the battery number first, then press Y.");
        showButtons();
    }

    @Override
    protected void startTest() { }

    @Override
    protected void loopTest() {
        if (!flywheelIsSafe(flywheel)) return;
        double volts = Double.NaN;

        if (phase == Phase.CHOOSE_BATTERY) {
            if (gamepad1.dpadUpWasPressed()) batteryNumber = Math.min(LAST_BATTERY_NUMBER, batteryNumber + 1);
            if (gamepad1.dpadDownWasPressed()) batteryNumber = Math.max(1, batteryNumber - 1);
            if (gamepad1.yWasPressed()) beginTest();
        } else if (phase != Phase.DONE) {
            volts = readBatteryVolts();
            if (Double.isNaN(lowestV) || volts < lowestV) lowestV = volts;
            addSample(volts);
            runPhase(volts);
        }

        telemetry.addData("BATTERY NUMBER", batteryNumber);
        switch (phase) {
            case CHOOSE_BATTERY:
                telemetry.addLine("Is the number right? Then press Y to start.");
                break;
            case DONE:
                telemetry.addLine("DONE. Write down the result, then press STOP.");
                break;
            default:
                telemetry.addData("Running", "run %d of %d | %s", run, RUNS, phase);
                telemetry.addData("Flywheel MOTOR", "target %.0f RPM | measured %.0f",
                        flywheel.getTargetRpm(), flywheel.getMeasuredRpm());
                telemetry.addData("Battery now", "%.2f V", volts);
                break;
        }
        showResults();
        showButtons();
    }

    @Override
    protected void showWhileLocked() {
        flywheel.update();
        telemetry.addData("BATTERY NUMBER", batteryNumber);
        telemetry.addData("Flywheel MOTOR", "%.0f RPM", flywheel.getMeasuredRpm());
        showResults();
    }

    @Override
    protected void cutPower() {
        flywheel.stopWheel();
    }

    @Override
    protected void endRunEarly(String reason) {
        if (phase == Phase.CHOOSE_BATTERY || phase == Phase.DONE) return;
        endedEarly = reason;
        finishTest();
    }

    private void beginTest() {
        log = new TestLog(String.format(Locale.US, "battery_%02d", batteryNumber), "5 Battery Test",
                "time_s,run,phase,target_rpm,measured_rpm,current_amps,battery_v");
        log.addNote("battery_number", batteryNumber);
        log.addNote("max_rpm", MAX_RPM);
        log.addNote("test_rpm", TARGET_RPM);
        log.addNote("runs", RUNS);
        log.addNote("rest_time_s", REST_TIME_S);
        log.addNote("hold_time_s", HOLD_TIME_S);
        log.addNote("speed_up_limit_s", SPEED_UP_LIMIT_S);
        log.addNote("coast_limit_s", COAST_LIMIT_S);
        log.addNote("coast_until_rpm", COAST_UNTIL_RPM);
        log.addNote("practice_only_below_v", PRACTICE_ONLY_BELOW_V);
        log.addNote("rest_and_coast_sample_time_s", SLOW_SAMPLE_TIME_S);
        enter(Phase.REST);
    }

    private void enter(Phase next) {
        phase = next;
        phaseTimer.reset();
        sampleTimer.reset();
    }

    private void runPhase(double volts) {
        double seconds = phaseTimer.seconds();
        switch (phase) {
            case REST:
                if (!Double.isNaN(volts)) {
                    restSumV += volts;
                    restReadings++;
                }
                if (seconds >= REST_TIME_S) beginRun();
                break;
            case SPEED_UP:
                if (flywheel.isAtSpeed()) {
                    if (Double.isNaN(shortestSpeedUpS) || seconds < shortestSpeedUpS) shortestSpeedUpS = seconds;
                    if (Double.isNaN(longestSpeedUpS) || seconds > longestSpeedUpS) longestSpeedUpS = seconds;
                    enter(Phase.HOLD);
                } else if (seconds >= SPEED_UP_LIMIT_S) {
                    speedUpTimeouts++;
                    log.addNote("timed_out", "run " + run + " did not reach speed in " + SPEED_UP_LIMIT_S + " s");
                    beginCoast();
                }
                break;
            case HOLD:
                if (seconds >= HOLD_TIME_S) beginCoast();
                break;
            case COAST:
                boolean slowEnough = flywheel.getMeasuredRpm() < COAST_UNTIL_RPM;
                if (!slowEnough && seconds < COAST_LIMIT_S) break;
                if (!slowEnough) {
                    coastTimeouts++;
                    log.addNote("timed_out", "run " + run + " did not coast down in " + COAST_LIMIT_S + " s");
                }
                if (run >= RUNS) {
                    finishTest();
                } else {
                    beginRun();
                }
                break;
            default:
                break;
        }
    }

    private void beginRun() {
        run++;
        flywheel.setTargetRpm(TARGET_RPM);
        enter(Phase.SPEED_UP);
    }

    private void beginCoast() {
        flywheel.stopWheel();
        enter(Phase.COAST);
    }

    private void addSample(double volts) {
        boolean slowPhase = phase == Phase.REST || phase == Phase.COAST;
        if (slowPhase && sampleTimer.seconds() < SLOW_SAMPLE_TIME_S) return;
        sampleTimer.reset();
        log.addRow(String.format(Locale.US, "%.3f,%d,%s,%.0f,%.0f,%s,%s", programTimer.seconds(), run,
                phase.name().toLowerCase(Locale.US), flywheel.getTargetRpm(), flywheel.getMeasuredRpm(),
                TestLog.cell(readFlywheelAmps(flywheel), 2), TestLog.cell(volts, 2)));
    }

    private void finishTest() {
        flywheel.stopWheel();
        phase = Phase.DONE;
        log.addNote("result", verdict());
        log.addNote("resting_v", TestLog.cell(restingVolts(), 2));
        log.addNote("lowest_v", TestLog.cell(lowestV, 2));
        log.addNote("shortest_speed_up_s", TestLog.cell(shortestSpeedUpS, 2));
        log.addNote("longest_speed_up_s", TestLog.cell(longestSpeedUpS, 2));
        log.addNote("runs_that_did_not_reach_speed", speedUpTimeouts);
        log.addNote("runs_that_did_not_coast_down", coastTimeouts);
        log.save();
    }

    private String verdict() {
        if (lowestV < PRACTICE_ONLY_BELOW_V) return "PRACTICE ONLY"; // true even if the test was cut short
        if (endedEarly != null) return "INCOMPLETE, test again: " + endedEarly;
        if (Double.isNaN(lowestV)) return "NO VOLTAGE READING, test again";
        if (speedUpTimeouts > 0) return "TEST AGAIN: " + speedUpTimeouts + " runs did not reach speed";
        return "PASSED 9 V CHECK: compare with the other batteries";
    }

    private double restingVolts() {
        return restReadings == 0 ? Double.NaN : restSumV / restReadings;
    }

    private void showResults() {
        if (phase == Phase.CHOOSE_BATTERY) return;
        if (phase == Phase.DONE) telemetry.addLine(">>> " + verdict() + " <<<");
        telemetry.addData("Resting voltage", "%s V", TestLog.cell(restingVolts(), 2));
        telemetry.addData("Lowest voltage", "%s V", TestLog.cell(lowestV, 2));
        telemetry.addData("Time to reach speed", "shortest %s s | longest %s s",
                TestLog.cell(shortestSpeedUpS, 2), TestLog.cell(longestSpeedUpS, 2));
        if (speedUpTimeouts + coastTimeouts > 0) {
            telemetry.addData("TIMED OUT", "%d runs didn't reach speed | %d didn't coast down",
                    speedUpTimeouts, coastTimeouts);
        }
    }

    private void showButtons() {
        telemetry.addLine("-----------------------------");
        telemetry.addLine("D-pad up/down battery number | Y start | B emergency stop");
    }
}
