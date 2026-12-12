package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Flywheel PIDF tuner (flywheel only, no shooting).
 * Starts from the values in OuttakeSetup and spins the same direction, so the numbers you find
 * here can be copied straight into OuttakeSetup.FLYWHEEL_P / I / D / F.
 *
 *   Y                   switch target: high / low velocity
 *   D-pad up / down     P + / -
 *   D-pad left / right  F + / -
 *   LB / LT             I + / -   (one change per press)
 *   RB / RT             D + / -   (one change per press)
 *   B                   step size 10 / 1 / 0.1 / 0.01 / 0.001 / 0.0001
 *   Back                reset to the OuttakeSetup values
 */
@TeleOp
public class FlywheelTuner extends OpMode {

    public DcMotorEx outtakeMotor;
    public double highVelocity = 1500;
    public double lowVelocity = 900;
    // public Servo turretServo; // unused here; removed so the tuner does not need turret_servo in the config

    double curTargetVelocity = highVelocity;

    double F = OuttakeSetup.FLYWHEEL_F;
    double P = OuttakeSetup.FLYWHEEL_P;
    double I = OuttakeSetup.FLYWHEEL_I;
    double D = OuttakeSetup.FLYWHEEL_D;
    double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001};

    int stepIndex = 0;
    private boolean ltWasHeld = false, rtWasHeld = false; // triggers are analog: track presses ourselves
    // Old values from earlier tuning: F 14.26, P 4.11 (and 4.91, 16.26)

    @Override
    public void init() {
        outtakeMotor = hardwareMap.get(DcMotorEx.class, "flywheel_motor");
        outtakeMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setDirection(DcMotorEx.Direction.FORWARD); // same as OuttakeSetup (was REVERSE)
        applyPidf();
        // turretServo = hardwareMap.get(Servo.class, "turret_servo");
    }

    @Override
    public void start() {
        curTargetVelocity = highVelocity;
        ltWasHeld = false;
        rtWasHeld = false;
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            curTargetVelocity = curTargetVelocity == highVelocity ? lowVelocity : highVelocity;
        }
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        double step = stepSizes[stepIndex];
        boolean changed = false;

        if (gamepad1.dpadUpWasPressed()) { P += step; changed = true; }
        if (gamepad1.dpadDownWasPressed()) { P = Math.max(0, P - step); changed = true; }
        if (gamepad1.dpadLeftWasPressed()) { F += step; changed = true; }
        if (gamepad1.dpadRightWasPressed()) { F = Math.max(0, F - step); changed = true; }

        boolean ltHeld = gamepad1.left_trigger > 0.5;
        boolean rtHeld = gamepad1.right_trigger > 0.5;
        if (gamepad1.leftBumperWasPressed()) { I += step; changed = true; }
        if (ltHeld && !ltWasHeld) { I = Math.max(0, I - step); changed = true; }
        if (gamepad1.rightBumperWasPressed()) { D += step; changed = true; }
        if (rtHeld && !rtWasHeld) { D = Math.max(0, D - step); changed = true; }
        ltWasHeld = ltHeld;
        rtWasHeld = rtHeld;

        if (gamepad1.backWasPressed()) {
            P = OuttakeSetup.FLYWHEEL_P;
            I = OuttakeSetup.FLYWHEEL_I;
            D = OuttakeSetup.FLYWHEEL_D;
            F = OuttakeSetup.FLYWHEEL_F;
            changed = true;
        }
        if (changed) applyPidf(); // only send to the hub when a value changes

        outtakeMotor.setVelocity(curTargetVelocity);
        double curVelocity = outtakeMotor.getVelocity();
        double error = curVelocity - curTargetVelocity;
        telemetry.addData("Target Velocity", "%.0f  (Y = high/low)", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addLine("-------------------------------");
        telemetry.addData("P", "%.4f  (D-pad up/down)", P);
        telemetry.addData("F", "%.4f  (D-pad left/right)", F);
        telemetry.addData("I", "%.4f  (LB + / LT -)", I);
        telemetry.addData("D", "%.4f  (RB + / RT -)", D);
        telemetry.addData("Step", "%s  (B)   Back = reset to OuttakeSetup values", stepSizes[stepIndex]);
        telemetry.addLine("Send the final P/I/D/F to copy into OuttakeSetup.");
    }

    @Override
    public void stop() {
        outtakeMotor.setVelocity(0);
    }

    private void applyPidf() {
        outtakeMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
    }
}
