package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

public class OuttakeSetup {
    public DcMotorEx outtakeMotor;
    private Servo hood_servo;
    private CRServo release_servo;

    public double hood_position = 0.3;

    public void init(HardwareMap hwMap) {
        // Initialize motors
        //release_servo = hwMap.get(CRServo.class, "release_servo");
        //hood_servo = hwMap.get(Servo.class, "hood_servo");
        //hood_servo.scaleRange(0.0, 1.0); //SET VALUES WHEN WE HAVE TESTED
        //release_servo.setDirection(CRServo.Direction.REVERSE);
        outtakeMotor = hwMap.get(DcMotorEx.class, "flywheel_motor");
        outtakeMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setDirection(DcMotorEx.Direction.FORWARD);
        PIDFCoefficients pidf = new PIDFCoefficients(100.0, 0, 0, 16.4);
        outtakeMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
    }

    public void setOuttakePow(double power) {
        outtakeMotor.setPower(power);
    }

    public void setOuttakeVelocity(double ticksPerSecond) {
        outtakeMotor.setVelocity(ticksPerSecond);
    }
    /*
    public void Servo_release() {
        release_servo.setPower(1.0);
    }
    public void Servo_stop() {
        release_servo.setPower(0.0);
    }


    public void hood_servo_max() {
        hood_servo.setPosition(1.0);
    }
    public void hood_servo_min() {
        hood_servo.setPosition(0.0);
    }
    public void hood_servo_adjust(double position_change) {
        hood_position = hood_position + position_change;
        hood_servo.setPosition(hood_position);
    }


    //extra
    public void hood_reset() { // If adjustable hood not working
        hood_servo.setPosition(0.67); //FIND CORRECT VALUE LATER
    }

     */

    public double getOuttakeVelocity() {
        return outtakeMotor.getVelocity();
    }
}
