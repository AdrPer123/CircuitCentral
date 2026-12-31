package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * In-person test 6: the new shooter clamped to the table, with nothing else running.
 * The spare 6000 RPM motor plugs into the old robot's flywheel port, so its name stays flywheel_motor.
 * THIS PROGRAM MUST NEVER LOOK UP ANY OTHER MOTOR OR SERVO.
 *
 * A mentor must be there. Safety glasses on, covers on, main switch in reach, and nobody in front of,
 * behind or above the shooter.
 *
 * GAMEPAD 1
 *   Right trigger (hold)   spin. Letting go cuts the power and the wheel coasts.
 *   D-pad up / down        next / previous speed: 500, 1000, 2000, 3000 RPM. Always starts at 500.
 *   A                      save the measured speed for the next shot. Write the landing distance next to
 *                          that shot number in the file afterward.
 *   B                      emergency stop
 */
@TeleOp(name = "6 Shooter Table Test", group = InPersonTestBase.GROUP)
public class ShooterTableTest extends InPersonTestBase {

    /** The hard limit. Nothing on the gamepad can change it. */
    private static final double MAX_RPM = 3000;
    private static final double[] SPEEDS_RPM = {500, 1000, 2000, 3000};
    /** Set to true if the motor sits the other way around on the table and the wheel turns backward. */
    private static final boolean REVERSE_DIRECTION = false;
    /** While the power is off, one row this often is enough. */
    private static final double COAST_SAMPLE_TIME_S = 0.1;
    /** Below this speed with the power off, the wheel counts as stopped and nothing is logged. */
    private static final double STOPPED_RPM = 50;
    private static final int SHOTS_ON_SCREEN = 5;

    private final FlywheelGuard flywheel = new FlywheelGuard(MAX_RPM);
    private final ElapsedTime atSpeedTimer = new ElapsedTime(); // time since the speed was last wrong
    private final ElapsedTime coastSampleTimer = new ElapsedTime();
    private int speedIndex = 0;
    private boolean wasSpinning = false;
    private int shotNumber = 0;
    private double batteryV = Double.NaN;
    private final List<String> shots = new ArrayList<>();
    private String message = "";

    @Override
    protected void initTest() {
        requireDevice(DcMotorEx.class, FlywheelGuard.MOTOR_NAME);
        if (isAnyDeviceMissing()) return;
        flywheel.init(hardwareMap, REVERSE_DIRECTION);
    }

    @Override
    protected void showBeforeStart() {
        telemetry.addLine("SHOOTER TABLE TEST. DO NOT PRESS START UNTIL ALL OF THIS IS TRUE:");
        telemetry.addLine("  [ ] A mentor is here");
        telemetry.addLine("  [ ] Safety glasses are on");
        telemetry.addLine("  [ ] The covers are on");
        telemetry.addLine("  [ ] Someone can reach the main switch");
        telemetry.addLine("  [ ] Nobody is in front of, behind or above the shooter");
        showButtons();
    }

    @Override
    protected void startTest() {
        speedIndex = 0;
        log = new TestLog("shooter_table", "6 Shooter Table Test",
                "time_s,target_rpm,measured_rpm,encoder_ticks,current_amps,battery_v,shot");
        log.addNote("max_rpm", MAX_RPM);
        log.addNote("reverse_direction", REVERSE_DIRECTION);
        log.addNote("at_speed_within_rpm", FlywheelGuard.READY_TOLERANCE_RPM);
        log.addNote("coast_sample_time_s", COAST_SAMPLE_TIME_S);
        log.addNote("shot_column", "the shot number, only in the row where A was pressed");
    }

    @Override
    protected void loopTest() {
        if (!flywheelIsSafe(flywheel)) return;

        if (gamepad1.dpadUpWasPressed()) speedIndex = Math.min(SPEEDS_RPM.length - 1, speedIndex + 1);
        if (gamepad1.dpadDownWasPressed()) speedIndex = Math.max(0, speedIndex - 1);
        double chosenRpm = SPEEDS_RPM[speedIndex];

        boolean spinning = isTriggerHeld();
        flywheel.setTargetRpm(spinning ? chosenRpm : 0);
        if (!flywheel.isAtSpeed()) atSpeedTimer.reset();

        batteryV = readBatteryVolts();
        String shotCell = "";
        if (gamepad1.aWasPressed()) {
            if (spinning) {
                shotCell = String.valueOf(saveShot(chosenRpm));
            } else {
                message = "Hold the right trigger first: A saves the speed of a spinning wheel";
            }
        }
        record(spinning, shotCell);
        if (wasSpinning && !spinning) log.save(); // the power is already off here
        wasSpinning = spinning;

        showSpeed();
        telemetry.addData("Target", "%.0f RPM | %s", chosenRpm, spinning ? "SPINNING" : "power off");
        telemetry.addData("Seconds at this speed", "%.1f", flywheel.isAtSpeed() ? atSpeedTimer.seconds() : 0.0);
        telemetry.addData("Encoder count", flywheel.getEncoderTicks());
        telemetry.addData("Battery", "%.2f V", batteryV);
        showShots();
        if (!message.isEmpty()) telemetry.addLine(message);
        showButtons();
    }

    @Override
    protected void showWhileLocked() {
        flywheel.update();
        showSpeed(); // the wheel may still be coasting
        showShots();
    }

    @Override
    protected void cutPower() {
        flywheel.stopWheel();
    }

    private int saveShot(double chosenRpm) {
        shotNumber++;
        String shot = String.format(Locale.US, "Shot %d: measured %.0f RPM, target %.0f", shotNumber,
                flywheel.getMeasuredRpm(), chosenRpm);
        shots.add(shot);
        log.addNote("shot", shot + ", landing distance (in) = ");
        message = "";
        return shotNumber;
    }

    /** Every loop while spinning, less often while the wheel coasts, nothing once it has stopped. */
    private void record(boolean spinning, String shotCell) {
        if (!spinning) {
            if (Math.abs(flywheel.getMeasuredRpm()) < STOPPED_RPM) return;
            if (coastSampleTimer.seconds() < COAST_SAMPLE_TIME_S) return;
        }
        coastSampleTimer.reset();
        log.addRow(String.format(Locale.US, "%.3f,%.0f,%.0f,%d,%s,%s,%s", programTimer.seconds(),
                flywheel.getTargetRpm(), flywheel.getMeasuredRpm(), flywheel.getEncoderTicks(),
                TestLog.cell(readFlywheelAmps(flywheel), 2), TestLog.cell(batteryV, 2), shotCell));
    }

    /** Always the first line on the screen. */
    private void showSpeed() {
        telemetry.addData("MEASURED RPM", "%.0f", flywheel.getMeasuredRpm());
    }

    private void showShots() {
        for (int i = Math.max(0, shots.size() - SHOTS_ON_SCREEN); i < shots.size(); i++) {
            telemetry.addLine(shots.get(i));
        }
    }

    private void showButtons() {
        telemetry.addLine("-----------------------------");
        telemetry.addLine("Hold RT spin, let go = power off | D-pad up/down speed (one step at a time)");
        telemetry.addLine("A save the speed for the next shot | B emergency stop");
    }
}
