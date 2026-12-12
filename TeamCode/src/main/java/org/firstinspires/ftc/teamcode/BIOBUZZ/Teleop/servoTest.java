package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class servoTest extends OpMode {
    double pos = 0.5;
    boolean lastUp = false, lastDown = false;
    DcMotor flywheel;

    Servo turretServo;
    @Override
    public void init() {
        turretServo = hardwareMap.get(Servo.class, "turret_servo");
        flywheel = hardwareMap.get(DcMotor.class, "flywheel_motor");
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
    }
    @Override
    public void loop() {
            // Fine: D-pad, one step per press
        flywheel.setPower(0.8);
        if (gamepad1.dpad_up && !lastUp) {     pos += 0.01;}
        if (gamepad1.dpad_down && !lastDown) pos -= 0.01;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

            // Coarse: hold bumpers to sweep

        pos = Math.max(0, Math.min(1, pos));
        turretServo.setPosition(pos);
        telemetry.addData("Position", "%.3f", pos);
        telemetry.update();

        }
    }
