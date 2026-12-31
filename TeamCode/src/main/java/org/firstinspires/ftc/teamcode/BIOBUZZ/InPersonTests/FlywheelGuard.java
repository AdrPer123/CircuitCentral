package org.firstinspires.ftc.teamcode.BIOBUZZ.InPersonTests;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.OuttakeSetup;

import java.util.Locale;

/**
 * The only way the in-person tests spin the flywheel. It works in RPM of the MOTOR and cuts the power
 * for good (until the program is restarted) if:
 *   - dead encoder at the start: told to spin, but the encoder moved fewer than 5 ticks in the first 0.2 s.
 *   - loose encoder plug: told to spin, but under 100 RPM for 0.5 s. The speed is signed, so a backward
 *     reading trips it too. It also catches a plug that comes loose while the wheel is spinning.
 *     Without these two checks a loose plug means full power, up to 6000 RPM.
 *   - too fast: more than 500 RPM over the target for 0.3 s.
 *   - bad target: any code asks for more than this program's maximum.
 *
 * Stopping always means coasting: the motor goes to RUN_WITHOUT_ENCODER + FLOAT + 0 power. A speed target
 * of 0 could make the hub brake a heavy wheel hard. For the same reason, when the target drops far below
 * the current speed, the wheel coasts down first and speed control takes over again near the new target.
 *
 * Call update() exactly once at the start of every loop, then read the values from here.
 */
public class FlywheelGuard {

    public static final String MOTOR_NAME = "flywheel_motor";
    public static final double TICKS_PER_MOTOR_TURN = 28.0; // goBILDA 6000 RPM motor, no gearbox
    /** Within this many RPM of the target counts as "at speed" (30 ticks/s, same as the match code). */
    public static final double READY_TOLERANCE_RPM = 64;

    /** A working encoder counts at least this many ticks (either way) in the first START_CHECK_TIME_S. */
    private static final int START_CHECK_MIN_TICKS = 5;
    private static final double START_CHECK_TIME_S = 0.2;
    private static final double LOOSE_PLUG_MIN_RPM = 100;
    private static final double LOOSE_PLUG_TIME_S = 0.5;
    private static final double TOO_FAST_MARGIN_RPM = 500;
    private static final double TOO_FAST_TIME_S = 0.3;
    /** After coasting down, speed control takes over again this close above the new target. */
    private static final double TAKE_OVER_MARGIN_RPM = 100;

    private enum State { STOPPED, COASTING_DOWN, DRIVING, TRIPPED }

    private final OuttakeSetup outtake = new OuttakeSetup();
    private final double maxRpm;
    private final ElapsedTime lowSpeedTimer = new ElapsedTime();  // time since the speed was last above the minimum
    private final ElapsedTime tooFastTimer = new ElapsedTime();   // time since the speed was last not too fast
    private final ElapsedTime startCheckTimer = new ElapsedTime(); // time since the motor was told to spin
    private boolean startCheckPending = false; // true until the encoder has shown that it counts
    private int startCheckTicks = 0;           // the encoder count when the motor was told to spin
    private State state = State.STOPPED;
    private double targetRpm = 0;
    private double measuredRpm = 0;
    private int encoderTicks = 0;
    private String tripReason = "";

    public FlywheelGuard(double maxRpm) {
        this.maxRpm = maxRpm;
    }

    /** Finds and sets up the motor. Gives it no power. */
    public void init(HardwareMap hwMap, boolean reverseDirection) {
        outtake.init(hwMap);
        if (reverseDirection) outtake.outtakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        stopWheel();
    }

    /** Reads the encoder and checks for trouble. Call once at the start of every loop. */
    public void update() {
        if (outtake.outtakeMotor == null) return;
        encoderTicks = outtake.outtakeMotor.getCurrentPosition();
        measuredRpm = ticksPerSecondToRpm(outtake.getOuttakeVelocity());

        switch (state) {
            case DRIVING:
                if (measuredRpm >= LOOSE_PLUG_MIN_RPM) lowSpeedTimer.reset();
                if (measuredRpm <= targetRpm + TOO_FAST_MARGIN_RPM) tooFastTimer.reset();
                if (Math.abs(encoderTicks - startCheckTicks) >= START_CHECK_MIN_TICKS) startCheckPending = false;
                if (startCheckPending && startCheckTimer.seconds() >= START_CHECK_TIME_S) {
                    trip(String.format(Locale.US, "LOOSE ENCODER PLUG or jammed wheel: target %.0f RPM, but the encoder "
                            + "moved only %d ticks in %.1f s. Check the %s encoder cable.", targetRpm,
                            Math.abs(encoderTicks - startCheckTicks), START_CHECK_TIME_S, MOTOR_NAME));
                } else if (lowSpeedTimer.seconds() >= LOOSE_PLUG_TIME_S) {
                    trip(String.format(Locale.US, "LOOSE ENCODER PLUG or jammed wheel: target %.0f RPM, but measured %.0f. "
                            + "Check the %s encoder cable.", targetRpm, measuredRpm, MOTOR_NAME));
                } else if (tooFastTimer.seconds() >= TOO_FAST_TIME_S) {
                    trip(String.format(Locale.US, "TOO FAST: target %.0f RPM, but measured %.0f", targetRpm, measuredRpm));
                }
                break;
            case COASTING_DOWN:
                if (measuredRpm <= targetRpm + TAKE_OVER_MARGIN_RPM) drive();
                break;
            case STOPPED:
            case TRIPPED:
            default:
                outtake.setOuttakePow(0);
                break;
        }
    }

    /** Sets the speed to hold, in motor RPM. 0 = let the wheel coast. Ignored after a trip. */
    public void setTargetRpm(double rpm) {
        if (state == State.TRIPPED || rpm == targetRpm) return;
        if (!(rpm >= 0 && rpm <= maxRpm)) { // written this way so NaN is caught too
            trip(String.format(Locale.US, "BAD TARGET: %.0f RPM was asked for, the limit is %.0f", rpm, maxRpm));
            return;
        }
        if (rpm == 0) {
            stopWheel();
            return;
        }
        targetRpm = rpm;
        if (measuredRpm > targetRpm + TOO_FAST_MARGIN_RPM) {
            coast();
            state = State.COASTING_DOWN;
        } else {
            drive();
        }
    }

    /** Cuts the power and lets the wheel coast. Safe to call at any time, even if init() failed. */
    public void stopWheel() {
        targetRpm = 0;
        coast();
        if (state != State.TRIPPED) state = State.STOPPED;
    }

    public boolean isTripped() {
        return state == State.TRIPPED;
    }

    public String getTripReason() {
        return tripReason;
    }

    /** True while the wheel has been told to spin. */
    public boolean isOn() {
        return targetRpm > 0;
    }

    /** True while the motor is on and within READY_TOLERANCE_RPM of the target. */
    public boolean isAtSpeed() {
        return state == State.DRIVING && Math.abs(measuredRpm - targetRpm) <= READY_TOLERANCE_RPM;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Measured speed of the motor. Below 0 = turning backward. */
    public double getMeasuredRpm() {
        return measuredRpm;
    }

    /** Raw encoder count, which also keeps counting while the motor is off. */
    public int getEncoderTicks() {
        return encoderTicks;
    }

    /** Motor current. This is a separate message to the hub, so call it at most once per loop. */
    public double readCurrentAmps() {
        return outtake.getOuttakeCurrentAmps();
    }

    public static double ticksPerSecondToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / TICKS_PER_MOTOR_TURN;
    }

    public static double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_MOTOR_TURN / 60.0;
    }

    /** Speed control at targetRpm. */
    private void drive() {
        boolean takingOver = state != State.DRIVING;
        state = State.DRIVING;
        tooFastTimer.reset();
        if (takingOver) {
            lowSpeedTimer.reset();
            outtake.outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        // Send the speed right after the mode change: until then the hub's target is 0, which would brake a
        // wheel that is still coasting. That is why the PIDF values come last.
        outtake.setOuttakeVelocity(rpmToTicksPerSecond(Math.min(targetRpm, maxRpm)));
        if (takingOver) {
            startCheckTicks = encoderTicks;
            startCheckPending = true;
            startCheckTimer.reset();
            outtake.setPIDF(OuttakeSetup.FLYWHEEL_P, OuttakeSetup.FLYWHEEL_I,
                    OuttakeSetup.FLYWHEEL_D, OuttakeSetup.FLYWHEEL_F);
        }
    }

    private void trip(String reason) {
        targetRpm = 0;
        tripReason = reason;
        state = State.TRIPPED;
        coast();
    }

    /**
     * No power, free to spin. The mode change must come first: the SDK remembers the last setPower() value
     * for half a second and skips a repeated 0, and setVelocity() does not update that memory. So a lone
     * setPower(0) could be skipped, but changing the mode always sends the 0. Each step is tried even if
     * the one before it failed.
     */
    private void coast() {
        final DcMotor motor = outtake.outtakeMotor;
        if (motor == null) return;
        tryStep(() -> motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER));
        tryStep(() -> motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT));
        tryStep(() -> motor.setPower(0));
    }

    private static void tryStep(Runnable step) {
        try {
            step.run();
        } catch (RuntimeException e) {
            RobotLog.ee("FlywheelGuard", e, "a step of stopping the flywheel failed");
        }
    }
}
