package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Two arms at intake height that start pointing straight up and swing clockwise down
 * to just above the floor to open a FLOWER. They must never touch the ground.
 *
 * Live tuning on GAMEPAD 2 (adjusts whichever position the arms are at now, UP or DOWN):
 *   D-pad up / down   both arms + / - together
 *   B                 step size 0.05 / 0.01 / 0.005
 * (adjustLeft / adjustRight still exist if one arm ever needs its own nudge.)
 * Tuned values are shown in telemetry. They reset when the OpMode restarts, so copy the
 * final numbers into the DEFAULT_ constants below.
 */
public class FlowerOpener {
    // Driver Station config names
    private static final String LEFT_NAME = "left_flower_servo";
    private static final String RIGHT_NAME = "right_flower_servo";

    // DOWN must stop the arms slightly ABOVE the floor. Retune if the arms or servo horns are moved.
    // On this robot a LOWER number moves the arms UP (Dec 12: UP/DOWN were swapped before).
    // 0.115 swung the arms past straight up; 0.650 was practically down; 0.700 = down (OK).
    // Fine-tune in ShotDistanceTuner SERVO TUNE mode (right stick).
    private static final double DEFAULT_LEFT_UP = 0.230;
    private static final double DEFAULT_LEFT_DOWN = 0.730;
    private static final double DEFAULT_RIGHT_UP = 0.230;
    private static final double DEFAULT_RIGHT_DOWN = 0.730;

    // If one arm swings the wrong way (counterclockwise), flip its direction here.
    private static final boolean REVERSE_LEFT = false;
    private static final boolean REVERSE_RIGHT = false;

    private static final double[] TUNING_STEPS = {0.05, 0.01, 0.005};

    private Servo leftServo, rightServo;
    private double leftUp = DEFAULT_LEFT_UP, leftDown = DEFAULT_LEFT_DOWN;
    private double rightUp = DEFAULT_RIGHT_UP, rightDown = DEFAULT_RIGHT_DOWN;
    private int stepIndex = 0; // start at 0.05 so presses are easy to see
    private boolean isDown = false;

    public void init(HardwareMap hwMap) {
        leftServo = hwMap.get(Servo.class, LEFT_NAME);
        rightServo = hwMap.get(Servo.class, RIGHT_NAME);
        leftServo.setDirection(REVERSE_LEFT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        rightServo.setDirection(REVERSE_RIGHT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        // No setPosition() here: the arms do not move until START (no motion after INIT).
    }

    /** Arms straight up (stowed). */
    public void raise() {
        isDown = false;
        apply();
    }

    /** Arms swung down to just above the floor (open FLOWER). */
    public void lower() {
        isDown = true;
        apply();
    }

    public void toggle() {
        if (isDown) {
            raise();
        } else {
            lower();
        }
    }

    public boolean isDown() {
        return isDown;
    }

    /** Call every loop to allow live position tuning from a gamepad (normally gamepad2). */
    public void handleTuningInput(Gamepad gamepad) {
        double step = TUNING_STEPS[stepIndex];
        if (gamepad.bWasPressed()) stepIndex = (stepIndex + 1) % TUNING_STEPS.length;
        // Both arms move together by the same amount
        if (gamepad.dpadUpWasPressed()) adjustBoth(step);
        if (gamepad.dpadDownWasPressed()) adjustBoth(-step);
    }

    /** Nudges both arms' current position (UP or DOWN, whichever they are at) by the same amount. */
    public void adjustBoth(double delta) {
        if (isDown) {
            leftDown = clamp(leftDown + delta);
            rightDown = clamp(rightDown + delta);
        } else {
            leftUp = clamp(leftUp + delta);
            rightUp = clamp(rightUp + delta);
        }
        apply();
    }

    /** Nudges the left arm's current position (UP or DOWN, whichever it is at). */
    public void adjustLeft(double delta) {
        if (isDown) {
            leftDown = clamp(leftDown + delta);
        } else {
            leftUp = clamp(leftUp + delta);
        }
        apply();
    }

    /** Nudges the right arm's current position (UP or DOWN, whichever it is at). */
    public void adjustRight(double delta) {
        if (isDown) {
            rightDown = clamp(rightDown + delta);
        } else {
            rightUp = clamp(rightUp + delta);
        }
        apply();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flower arms", "%s  (LB switches; D-pad tunes THIS position)", isDown ? "DOWN" : "UP");
        telemetry.addData("  Left arm now", "%.3f", isDown ? leftDown : leftUp);
        telemetry.addData("  Right arm now", "%.3f", isDown ? rightDown : rightUp);
        telemetry.addData("  Step (B)", "%.3f", TUNING_STEPS[stepIndex]);
        telemetry.addData("  Saved", "UP L %.3f R %.3f | DOWN L %.3f R %.3f", leftUp, rightUp, leftDown, rightDown);
    }

    private void apply() {
        leftServo.setPosition(isDown ? leftDown : leftUp);
        rightServo.setPosition(isDown ? rightDown : rightUp);
    }

    private static double clamp(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }
}
