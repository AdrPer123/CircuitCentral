package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * In-person test 1: which gearbox does the turret motor have, and does the flywheel encoder work?
 * NO MOTOR GETS POWER. Both motors are set to FLOAT so they can be turned by hand.
 *
 * GAMEPAD 1
 *   A   set both counts to 0 (only in this program, the hub's count is not changed)
 *   Y   save the turret count after turning the turret 90 degrees by hand. Do it three times:
 *       turret at the start mark, A, turn 90 degrees, Y.
 *   X   save the flywheel motor's count after 10 turns by hand: A, 10 turns, X.
 *   B   emergency stop
 *
 * Either motor may be missing from the configuration. The program runs if there is at least one.
 */
@TeleOp(name = "1 Encoder Readout", group = InPersonTestBase.GROUP)
public class EncoderReadout extends InPersonTestBase {

    private static final String TURRET_NAME = "turret_motor";
    private static final String FLYWHEEL_NAME = FlywheelGuard.MOTOR_NAME;

    // The turret is geared 4:1, so 90 degrees of turret = 1 full turn of the motor's output shaft.
    // Each gearbox has its own count for that turn.
    private static final String[] GEARBOX_NAMES = {"3.7", "13.7", "19.2"};
    private static final double[] GEARBOX_TICKS_PER_TURN = {104, 384, 538};
    private static final double GEARBOX_MAX_ERROR = 0.10; // more than 10% off = "no match"
    private static final int TURRET_SAVES_NEEDED = 3;

    private static final int FLYWHEEL_HAND_TURNS = 10;
    private static final double FLYWHEEL_EXPECTED_TICKS = FLYWHEEL_HAND_TURNS * FlywheelGuard.TICKS_PER_MOTOR_TURN;
    private static final double FLYWHEEL_MAX_ERROR = 0.10;
    /** Fewer ticks than this after 10 turns = the count isn't really moving. */
    private static final int NOT_MOVING_TICKS = 10;

    private DcMotorEx turret = null;   // null = not in the configuration
    private DcMotorEx flywheel = null;
    private int turretZero = 0, flywheelZero = 0;
    private int turretTicks = 0, flywheelTicks = 0;
    private final List<String> turretResults = new ArrayList<>();
    private String flywheelResult = "not saved yet";

    @Override
    protected void initTest() {
        turret = hardwareMap.tryGet(DcMotorEx.class, TURRET_NAME);
        flywheel = hardwareMap.tryGet(DcMotorEx.class, FLYWHEEL_NAME);
        if (turret == null && flywheel == null) {
            requireDevice(DcMotorEx.class, TURRET_NAME); // shows both names on the screen
            requireDevice(DcMotorEx.class, FLYWHEEL_NAME);
            return;
        }
        if (turret != null) turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (flywheel != null) flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    protected void showBeforeStart() {
        telemetry.addLine("ENCODER READOUT: no motor gets power.");
        telemetry.addLine("Check that the turret's cables are clear, so it can turn 90 degrees by hand.");
        telemetry.addData(TURRET_NAME, turret == null ? "NOT IN THE CONFIGURATION" : "found");
        telemetry.addData(FLYWHEEL_NAME, flywheel == null ? "NOT IN THE CONFIGURATION" : "found");
        showButtons();
    }

    @Override
    protected void startTest() {
        log = new TestLog("encoder_readout", "1 Encoder Readout",
                "time_s,saved_item,turret_ticks,flywheel_ticks,result");
        log.addNote("turret_ticks_for_90_deg", "3.7 gearbox = 104, 13.7 = 384, 19.2 = 538");
        log.addNote("flywheel_ticks_for_" + FLYWHEEL_HAND_TURNS + "_turns", FLYWHEEL_EXPECTED_TICKS);
        log.addNote("max_error", GEARBOX_MAX_ERROR);
        readTicks();
        setZero();
    }

    @Override
    protected void loopTest() {
        readTicks();
        if (gamepad1.aWasPressed()) setZero();
        if (gamepad1.yWasPressed() && turret != null) saveTurret();
        if (gamepad1.xWasPressed() && flywheel != null) saveFlywheel();

        telemetry.addData(TURRET_NAME, turret == null ? "NOT IN THE CONFIGURATION" : turretCount() + " counts");
        telemetry.addData(FLYWHEEL_NAME, flywheel == null ? "NOT IN THE CONFIGURATION" : flywheelCount() + " counts");
        telemetry.addLine("-----------------------------");
        showResults();
        showButtons();
    }

    @Override
    protected void showWhileLocked() {
        showResults();
    }

    @Override
    protected void cutPower() {
        cutMotor(turret);
        cutMotor(flywheel);
    }

    private void readTicks() {
        if (turret != null) turretTicks = turret.getCurrentPosition();
        if (flywheel != null) flywheelTicks = flywheel.getCurrentPosition();
    }

    private void setZero() {
        turretZero = turretTicks;
        flywheelZero = flywheelTicks;
    }

    private int turretCount() {
        return turretTicks - turretZero;
    }

    private int flywheelCount() {
        return flywheelTicks - flywheelZero;
    }

    private void saveTurret() {
        String result = matchGearbox(turretCount());
        turretResults.add(turretCount() + " counts = " + result);
        saveRow("turret_90_deg", result);
    }

    private void saveFlywheel() {
        int count = Math.abs(flywheelCount());
        String verdict;
        if (count < NOT_MOVING_TICKS) {
            verdict = "NOT COUNTING: bad plug or encoder";
        } else if (Math.abs(count - FLYWHEEL_EXPECTED_TICKS) <= FLYWHEEL_MAX_ERROR * FLYWHEEL_EXPECTED_TICKS) {
            verdict = "GOOD encoder";
        } else {
            verdict = String.format(Locale.US, "UNEXPECTED (should be about %.0f): press A and count the turns again",
                    FLYWHEEL_EXPECTED_TICKS);
        }
        flywheelResult = flywheelCount() + " counts = " + verdict;
        saveRow("flywheel_" + FLYWHEEL_HAND_TURNS + "_turns", verdict);
    }

    /** One row per button press, so saving right away is fine. */
    private void saveRow(String item, String result) {
        log.addRow(String.format(Locale.US, "%.3f,%s,%s,%s,%s", programTimer.seconds(), item,
                turret == null ? "" : String.valueOf(turretCount()),
                flywheel == null ? "" : String.valueOf(flywheelCount()), result));
        log.save();
    }

    /** The gearbox with the closest count, or "no match". The sign doesn't matter. */
    static String matchGearbox(int count) {
        int closest = 0;
        double smallestError = Double.MAX_VALUE;
        for (int i = 0; i < GEARBOX_TICKS_PER_TURN.length; i++) {
            double error = Math.abs(Math.abs(count) / GEARBOX_TICKS_PER_TURN[i] - 1);
            if (error < smallestError) {
                smallestError = error;
                closest = i;
            }
        }
        if (smallestError > GEARBOX_MAX_ERROR) return "no match";
        return String.format(Locale.US, "%s gearbox (%.1f%% off)", GEARBOX_NAMES[closest], smallestError * 100);
    }

    private void showResults() {
        telemetry.addData("Turret saves", "%d (need %d)", turretResults.size(), TURRET_SAVES_NEEDED);
        for (int i = 0; i < turretResults.size(); i++) {
            telemetry.addData("  Turret " + (i + 1), turretResults.get(i));
        }
        telemetry.addData("Flywheel motor", flywheelResult);
    }

    private void showButtons() {
        telemetry.addLine("-----------------------------");
        telemetry.addLine("A set counts to 0 | B emergency stop");
        telemetry.addLine("Y save turret: at the start mark press A, turn 90 degrees, press Y (3 times)");
        telemetry.addLine("X save flywheel: press A, turn the MOTOR 10 turns, press X");
    }
}
