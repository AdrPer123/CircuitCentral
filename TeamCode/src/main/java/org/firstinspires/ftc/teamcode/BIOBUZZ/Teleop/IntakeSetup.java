package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

public class IntakeSetup {
    public DcMotor intakeMotorRight,intakeMotorLeft;
    private Servo intake_lift_servo, hood_servo;

    public double hood_position = 0.3;

    public void init(HardwareMap hwMap) {
            // Initialize motors
        //intake_lift_servo = hwMap.get(Servo.class, "lift_servo");
        //intake_lift_servo.setDirection(Servo.Direction.FORWARD);
        //intake_lift_servo.scaleRange(0.0, 1.0); //SET RANGE AFTER TESTING
        intakeMotorLeft = hwMap.get(DcMotor.class, "intake_motor_left");
        intakeMotorRight = hwMap.get(DcMotor.class, "intake_motor_right");
        intakeMotorLeft.setDirection(DcMotor.Direction.REVERSE);
        intakeMotorRight.setDirection(DcMotor.Direction.FORWARD);
        intakeMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }
    public void setIntakePow(double power) {
        intakeMotorLeft.setPower(power);
        intakeMotorRight.setPower(power);
    }
    /*
    public void intakeLift() {
        intake_lift_servo.setPosition(1.0);
    }

    public void intakeLower() {
        intake_lift_servo.setPosition(0.0);
    }

     */

}

