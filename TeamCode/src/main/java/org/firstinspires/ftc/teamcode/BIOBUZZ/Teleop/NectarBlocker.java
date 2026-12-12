package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * NECTAR blocker: one servo that swings UP and DOWN (like the flower arms).
 * Driver Station config name: nectar_blocker_servo.
 *
 * If the servo is not in the active configuration yet, this class does nothing and telemetry
 * says so, so OpModes using it still run.
 *
 * Live tuning (ShotDistanceTuner SERVO TUNE mode) adjusts whichever position it is at now:
 *   Back               UP / DOWN
 *   Y / A              position + / -
 *   Left stick click   step size 0.05 / 0.01 / 0.005
 * Tuned values reset when the OpMode restarts, so copy the final numbers into the DEFAULT_ constants.
 */
public class NectarBlocker {
    private static final String SERVO_NAME = "nectar_blocker_servo";

    // PLACEHOLDERS, copied from the flower arms (lower number = up on those). Tune on the robot:
    // this servo may be mounted differently, so UP and DOWN might be swapped.
    private static final double DEFAULT_UP = 0.230;
    private static final double DEFAULT_DOWN = 0.730;
    private static final boolean REVERSE = false;

    private static final double[] TUNING_STEPS = {0.05, 0.01, 0.005};

    private Servo servo; // null if not in the configuration
    private double up = DEFAULT_UP, down = DEFAULT_DOWN;
    private int stepIndex = 0;
    private boolean isDown = false;

    public void init(HardwareMap hwMap) {
        servo = hwMap.tryGet(Servo.class, SERVO_NAME);
        if (servo != null) {
            servo.setDirection(REVERSE ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        }
        // No setPosition() here: it does not move until START (no motion after INIT).
    }

    public boolean isConfigured() {
        return servo != null;
    }

    public void raise() {
        isDown = false;
        apply();
    }

    public void lower() {
        isDown = true;
        apply();
    }

    public void toggle() {
        if (isDown) raise(); else lower();
    }

    public boolean isDown() {
        return isDown;
    }

    /** Call every loop in a tuning mode. Uses Back, Y, A and the left stick click. */
    public void handleTuningInput(Gamepad gamepad) {
        if (gamepad.leftStickButtonWasPressed()) stepIndex = (stepIndex + 1) % TUNING_STEPS.length;
        if (gamepad.backWasPressed()) toggle();
        if (gamepad.yWasPressed()) adjust(TUNING_STEPS[stepIndex]);
        if (gamepad.aWasPressed()) adjust(-TUNING_STEPS[stepIndex]);
    }

    /** Nudges the current position (UP or DOWN, whichever it is at). */
    public void adjust(double delta) {
        if (isDown) {
            down = clamp(down + delta);
        } else {
            up = clamp(up + delta);
        }
        apply();
    }

    /** Cuts the servo signal (call in the OpMode's stop()). */
    public void stop() {
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmDisable();
    }

    public void addTelemetry(Telemetry telemetry) {
        if (servo == null) {
            telemetry.addData("Nectar blocker", "NOT IN CONFIG: add a servo named " + SERVO_NAME);
            return;
        }
        telemetry.addData("Nectar blocker", "%s %.3f | step %.3f | saved UP %.3f DOWN %.3f",
                isDown ? "DOWN" : "UP", isDown ? down : up, TUNING_STEPS[stepIndex], up, down);
    }

    private void apply() {
        if (servo == null) return;
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable(); // in case stop() ran
        servo.setPosition(isDown ? down : up);
    }

    private static double clamp(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }
}
