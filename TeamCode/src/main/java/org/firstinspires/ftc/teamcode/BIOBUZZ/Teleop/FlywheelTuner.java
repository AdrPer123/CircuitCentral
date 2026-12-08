package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Flywheel tuner. Uses OuttakeSetup, so the motor name, direction, feeder and hood are exactly
 * what the TeleOp and autos use: the numbers you find here work there unchanged.
 *
 * GAMEPAD 1
 *   X              flywheel ON / OFF (starts OFF)
 *   Y              next target speed (900 / 1100 / 1250 / 1500 ticks/sec)
 *   B              next step size (10 / 1 / 0.1 / 0.01)
 *   D-pad up/down  P + / -
 *   D-pad L/R      F + / -
 *   A (hold)       feed a ball (release_servo)
 *   Right stick Y  hood up / down
 *   Back           reset the "lowest speed" reading
 *
 * When done, copy P and F into OuttakeSetup.java: new PIDFCoefficients(P, 0, 0, F).
 */
@TeleOp(name = "Flywheel Tuner", group = "Tuning")
public class FlywheelTuner extends OpMode {

    private static final double[] TARGETS = {900, 1100, 1250, 1500};
    private static final double[] STEPS = {10.0, 1.0, 0.1, 0.01};
    /** Within this many ticks/sec of the target counts as "ready to shoot". */
    private static final double READY_TOLERANCE = 30;

    private final OuttakeSetup outtake = new OuttakeSetup();
    private DcMotorEx flywheel;

    // Start from the values OuttakeSetup uses today, so you tune from where the robot is now.
    private double P, F;
    private int targetIndex = TARGETS.length - 1;   // 1500
    private int stepIndex = 1;                       // step 1.0
    private boolean running = false;
    private double lowestSinceReset = Double.NaN;

    @Override
    public void init() {
        outtake.init(hardwareMap);
        flywheel = outtake.outtakeMotor;
        PIDFCoefficients current = flywheel.getPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER);
        P = current.p;
        F = current.f;
        telemetry.addLine("Flywheel Tuner ready. Press START, then X to spin up.");
        telemetry.addData("Starting P / F", "%.3f / %.3f (from OuttakeSetup)", P, F);
    }

    @Override
    public void loop() {
        double step = STEPS[stepIndex];

        if (gamepad1.xWasPressed()) { running = !running; lowestSinceReset = Double.NaN; }
        if (gamepad1.yWasPressed()) { targetIndex = (targetIndex + 1) % TARGETS.length; lowestSinceReset = Double.NaN; }
        if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % STEPS.length;
        if (gamepad1.dpadUpWasPressed())    P += step;
        if (gamepad1.dpadDownWasPressed())  P = Math.max(0, P - step);
        if (gamepad1.dpadLeftWasPressed())  F += step;
        if (gamepad1.dpadRightWasPressed()) F = Math.max(0, F - step);
        if (gamepad1.backWasPressed()) lowestSinceReset = Double.NaN;

        // Hood: small steps while the right stick is pushed (stick up = higher position value).
        if (Math.abs(gamepad1.right_stick_y) > 0.2) {
            double next = outtake.hood_position - gamepad1.right_stick_y * 0.005;
            outtake.hood_servo_adjust(Math.max(0, Math.min(1, next)) - outtake.hood_position);
        }

        double target = TARGETS[targetIndex];
        flywheel.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));
        outtake.setOuttakeVelocity(running ? target : 0);

        if (gamepad1.a) outtake.Servo_release(); else outtake.Servo_stop();

        double velocity = outtake.getOuttakeVelocity();
        if (running && (Double.isNaN(lowestSinceReset) || velocity < lowestSinceReset)) lowestSinceReset = velocity;
        boolean ready = running && Math.abs(velocity - target) <= READY_TOLERANCE;

        telemetry.addData("Flywheel", running ? "ON" : "OFF  (press X)");
        telemetry.addData("Target", "%.0f ticks/sec  (Y to change)", target);
        telemetry.addData("Current", "%.0f ticks/sec", velocity);
        telemetry.addData("Error", "%.0f", velocity - target);
        telemetry.addData("Ready to shoot", ready ? "YES" : "no");
        telemetry.addData("Lowest since reset", Double.isNaN(lowestSinceReset) ? "-" : String.format("%.0f  (Back to reset)", lowestSinceReset));
        telemetry.addLine("-------------------------------");
        telemetry.addData("P", "%.3f   (D-pad up/down)", P);
        telemetry.addData("F", "%.3f   (D-pad left/right)", F);
        telemetry.addData("Step size", "%s   (B to change)", step);
        telemetry.addData("Hood", "%.3f   (right stick)", outtake.hood_position);
        telemetry.addLine("-------------------------------");
        telemetry.addData("Copy into OuttakeSetup", "new PIDFCoefficients(%.3f, 0, 0, %.3f)", P, F);
    }

    @Override
    public void stop() {
        outtake.setOuttakeVelocity(0);
        outtake.Servo_stop();
    }
}
