package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Ball stopper: a servo turning a spur gear on a short rack.
 *   Counterclockwise = rack slides IN  (blocks balls from reaching the flywheel)
 *   Clockwise        = rack slides OUT (lets balls through to shoot)
 *
 * The rack is short, so IN and OUT start close together. Widen them carefully: if the
 * servo buzzes at either end, the rack is hitting its stop and the value is too far.
 *
 * Live tuning on GAMEPAD 2 (adjusts whichever position the stopper is at now, IN or OUT):
 *   Right bumper         stopper IN / OUT (so OUT can be tuned without feeding)
 *   D-pad right / left   position + / -
 *   X                    step size 0.05 / 0.01 / 0.005
 * Tuned values reset when the OpMode restarts, so copy the final numbers into the
 * DEFAULT_ constants below.
 */
public class Stopper {
    // Driver Station config name
    private static final String SERVO_NAME = "stopper";

    // Starting values. TUNE ON THE ROBOT.
    private static final double DEFAULT_IN = 0.55;
    private static final double DEFAULT_OUT = 0.45;

    // If IN turns the gear clockwise (rack goes out), set this to true.
    private static final boolean REVERSE = false;

    private static final double[] TUNING_STEPS = {0.05, 0.01, 0.005};

    private Servo servo;
    private double inPosition = DEFAULT_IN;
    private double outPosition = DEFAULT_OUT;
    private int stepIndex = 1;
    private boolean isIn = true;

    public void init(HardwareMap hwMap) {
        servo = hwMap.get(Servo.class, SERVO_NAME);
        servo.setDirection(REVERSE ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        // No setPosition() here: nothing moves until START (no motion after INIT).
    }

    /** Rack in: blocks balls. */
    public void close() {
        isIn = true;
        apply();
    }

    /** Rack out: balls can pass to the flywheel. */
    public void open() {
        isIn = false;
        apply();
    }

    public void toggle() {
        if (isIn) {
            open();
        } else {
            close();
        }
    }

    public boolean isIn() {
        return isIn;
    }

    /** Call every loop to allow live position tuning from a gamepad (normally gamepad2). */
    public void handleTuningInput(Gamepad gamepad) {
        if (gamepad.rightBumperWasPressed()) toggle();
        if (gamepad.xWasPressed()) stepIndex = (stepIndex + 1) % TUNING_STEPS.length;
        double step = TUNING_STEPS[stepIndex];
        if (gamepad.dpadRightWasPressed()) adjust(step);
        if (gamepad.dpadLeftWasPressed()) adjust(-step);
    }

    /** Nudges the current position (IN or OUT, whichever the stopper is at). */
    public void adjust(double delta) {
        if (isIn) {
            inPosition = clamp(inPosition + delta);
        } else {
            outPosition = clamp(outPosition + delta);
        }
        apply();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Stopper", isIn ? "IN (blocking)" : "OUT (open)");
        telemetry.addData("  Positions (tune: RB, D-pad L/R)", "in %.3f  out %.3f", inPosition, outPosition);
        telemetry.addData("  Stopper step (tune: X)", "%.3f", TUNING_STEPS[stepIndex]);
    }

    private void apply() {
        servo.setPosition(isIn ? inPosition : outPosition);
    }

    private static double clamp(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }
}
