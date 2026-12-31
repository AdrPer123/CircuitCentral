package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import android.text.TextUtils;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.List;

/**
 * Safety and small helpers shared by all the in-person test programs, so they work the same in each one:
 *   - B on gamepad 1 cuts all motor power and locks the program until it is restarted.
 *   - A button tapped between INIT and START does nothing after START.
 *   - A device missing from the configuration is shown by name instead of crashing.
 *   - If the program itself fails (even halfway through INIT), the motors are cut and the reason is shown.
 *   - stop() cuts the motors first, then saves the data.
 *
 * It looks up no motors or servos itself: each program asks only for the ones it uses.
 */
public abstract class InPersonTestBase extends OpMode {

    /** All in-person tests are listed under this name on the Driver Station. */
    protected static final String GROUP = "In-person tests";

    private static final double TRIGGER_PRESSED = 0.5;
    /** If the average loop takes longer than this, motor current is only read on every third loop. */
    private static final double SLOW_LOOP_MS = 20;
    private static final int LOOPS_TO_AVERAGE = 50;

    /** Seconds since START. */
    protected final ElapsedTime programTimer = new ElapsedTime();
    /** The file of the current (or last) run, or null if there is none yet. */
    protected TestLog log = null;

    private final List<String> missingDevices = new ArrayList<>();
    private final List<VoltageSensor> voltageSensors = new ArrayList<>();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private int loopCount = 0;
    private double averageLoopMs = 0;
    private boolean loopIsSlow = false;
    private boolean triggerReleasedOnce = false;
    private String lockReason = null;

    // ---- What each program fills in ----

    /** Look up the hardware. Nothing may move and nothing may get power. */
    protected abstract void initTest();

    /** The screen before START. */
    protected abstract void showBeforeStart();

    /** Runs once at START. */
    protected abstract void startTest();

    /** Runs every loop, but never after an emergency stop. */
    protected abstract void loopTest();

    /** Cut every motor and servo this program uses. Must work even if initTest() stopped halfway, and never throw. */
    protected abstract void cutPower();

    /** The run is ending early (emergency stop, error or STOP button): note that in the log. */
    protected void endRunEarly(String reason) { }

    /** Values that stay useful on the screen after an emergency stop, such as the wheel's speed. */
    protected void showWhileLocked() { }

    // ---- OpMode lifecycle ----

    @Override
    public final void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO); // one bulk read per loop = faster loops
        }
        voltageSensors.addAll(hardwareMap.getAll(VoltageSensor.class));
        try {
            initTest();
        } catch (RuntimeException e) {
            lockAfterError("INIT", e);
        }
        if (!missingDevices.isEmpty() && lockReason == null) {
            // TextUtils, because String.join() doesn't exist on the Control Hub's Android 7
            lock("NOT IN THE CONFIGURATION: " + TextUtils.join(", ", missingDevices));
        }
    }

    @Override
    public final void init_loop() {
        if (lockReason != null) {
            showLocked();
        } else {
            showBeforeStart();
        }
    }

    @Override
    public final void start() {
        forgetEarlyPresses();
        programTimer.reset();
        loopTimer.reset();
        if (lockReason != null) return;
        try {
            startTest();
        } catch (RuntimeException e) {
            lockAfterError("START", e);
        }
    }

    @Override
    public final void loop() {
        measureLoopTime();
        if (gamepad1.right_trigger < TRIGGER_PRESSED) triggerReleasedOnce = true;

        // bWasPressed() also catches a tap that was shorter than one loop
        if (lockReason == null && (gamepad1.b || gamepad1.bWasPressed())) lock("EMERGENCY STOP (B)");

        if (lockReason == null) {
            try {
                loopTest();
            } catch (RuntimeException e) {
                lockAfterError("the program", e);
            }
        }
        if (lockReason != null) {
            cutPower(); // again every loop, in case one message to the hub was lost
            showLocked();
        }
        if (log != null) telemetry.addData("File", log.status());
    }

    @Override
    public final void stop() {
        cutPower(); // always first
        if (lockReason == null) finishRun("STOP was pressed");
        if (log != null) log.save();
    }

    // ---- Helpers for the programs ----

    /** Emergency stop: cuts the power now, saves the data, and blocks the program until it is restarted. */
    protected final void lock(String reason) {
        lockReason = reason;
        cutPower();
        finishRun(reason);
        if (log != null) log.save();
    }

    protected final boolean isLocked() {
        return lockReason != null;
    }

    /** Reads the flywheel and checks it. Returns false, with everything cut, if the guard tripped. */
    protected final boolean flywheelIsSafe(FlywheelGuard flywheel) {
        flywheel.update();
        if (flywheel.isTripped()) lock(flywheel.getTripReason());
        return !isLocked();
    }

    /** True if the device is in the configuration. If not, its name goes on the screen and the program won't run. */
    protected final boolean requireDevice(Class<?> type, String name) {
        boolean found = hardwareMap.tryGet(type, name) != null;
        if (!found) missingDevices.add(name);
        return found;
    }

    protected final boolean isAnyDeviceMissing() {
        return !missingDevices.isEmpty();
    }

    /** Right trigger held. A trigger that was already held when START was pressed doesn't count until it is let go. */
    protected final boolean isTriggerHeld() {
        return triggerReleasedOnce && gamepad1.right_trigger >= TRIGGER_PRESSED;
    }

    /** Lowest battery reading of all hubs, or NaN if none could be read. Each hub is a separate message. */
    protected final double readBatteryVolts() {
        double lowest = Double.NaN;
        for (VoltageSensor sensor : voltageSensors) {
            double volts = sensor.getVoltage();
            if (volts > 0 && (Double.isNaN(lowest) || volts < lowest)) lowest = volts; // 0 = failed reading
        }
        return lowest;
    }

    /** Flywheel current in amps, or NaN (an empty cell) on the loops skipped because the loop is slow. */
    protected final double readFlywheelAmps(FlywheelGuard flywheel) {
        if (loopIsSlow && loopCount % 3 != 0) return Double.NaN;
        return flywheel.readCurrentAmps();
    }

    /** Sets one motor to 0 power. Does nothing if the motor was never found, and never throws. */
    protected static void cutMotor(DcMotor motor) {
        if (motor == null) return;
        try {
            motor.setPower(0);
        } catch (RuntimeException e) {
            RobotLog.ee("InPersonTests", e, "could not cut a motor");
        }
    }

    // ---- Private ----

    /**
     * The SDK remembers a tap until ...WasPressed() is called, so a tap during INIT could start something after
     * START. Reading each one here clears it. Don't use resetEdgeDetection() for this: it also forgets which
     * buttons are down, so a button held while START is pressed would count as a new press.
     * If a program starts using another ...WasPressed() button, add it here.
     */
    private void forgetEarlyPresses() {
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();
        gamepad1.yWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.backWasPressed();
    }

    private void lockAfterError(String where, RuntimeException e) {
        RobotLog.ee("InPersonTests", e, "error in " + where);
        lock("ERROR in " + where + ": " + e);
    }

    /** A failure here must never keep stop() or lock() from finishing. */
    private void finishRun(String reason) {
        try {
            endRunEarly(reason);
        } catch (RuntimeException e) {
            RobotLog.ee("InPersonTests", e, "could not finish the run");
        }
    }

    private void showLocked() {
        try {
            showWhileLocked();
        } catch (RuntimeException e) {
            RobotLog.ee("InPersonTests", e, "could not show the last values");
        }
        telemetry.addLine("*** STOPPED: ALL MOTORS OFF ***");
        telemetry.addData("Why", lockReason);
        telemetry.addLine("Fix the problem, then press STOP and INIT to run again.");
    }

    private void measureLoopTime() {
        loopCount++;
        if (loopCount % LOOPS_TO_AVERAGE != 0) return;
        averageLoopMs = loopTimer.milliseconds() / LOOPS_TO_AVERAGE;
        loopTimer.reset();
        if (averageLoopMs > SLOW_LOOP_MS) loopIsSlow = true; // stays on, or it would switch back and forth
    }
}
