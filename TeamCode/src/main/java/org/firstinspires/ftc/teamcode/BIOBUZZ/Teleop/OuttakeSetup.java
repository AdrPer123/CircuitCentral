package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class OuttakeSetup {
    public DcMotorEx outtakeMotor;
    private Servo hood_servo;
    private CRServo release_servo;

    public double hood_position = 0.3;

    // Flywheel velocity PIDF (hub's built-in controller, RUN_USING_ENCODER). Order is P, I, D, F.
    // Tune in ShotDistanceTuner PIDF mode, then copy the values here.
    public static final double FLYWHEEL_P = 325.0;
    public static final double FLYWHEEL_I = 0;
    public static final double FLYWHEEL_D = 0;
    public static final double FLYWHEEL_F = 15.2; // Dec 12: 0 error at the high target

    // Flywheel speed from distance to the cell (Dec 12 fit of 5 scoring points, NEAR + FAR together:
    // the sides differed by ~9 ticks/s, within tuning noise). Data covers 43.5-57.6 in only.
    public static final double SPEED_PER_INCH = 3.2169;
    public static final double SPEED_OFFSET = 959.70;
    public static final double MIN_AUTO_SPEED = 1085;  // clamp ~ 39 in
    public static final double MAX_AUTO_SPEED = 1155;  // clamp ~ 61 in: farther shots will fall short until re-fit

    /** Flywheel target (ticks/s) for a distance (inches) to the cell, clamped to the safe range. */
    public static double speedForDistance(double distanceInches) {
        double speed = SPEED_PER_INCH * distanceInches + SPEED_OFFSET;
        return Math.max(MIN_AUTO_SPEED, Math.min(MAX_AUTO_SPEED, speed));
    }

    public void init(HardwareMap hwMap) {
        // Initialize motors
        //release_servo = hwMap.get(CRServo.class, "release_servo");
        //hood_servo = hwMap.get(Servo.class, "hood_servo");
        //hood_servo.scaleRange(0.0, 1.0); //SET VALUES WHEN WE HAVE TESTED
        //release_servo.setDirection(CRServo.Direction.REVERSE);
        outtakeMotor = hwMap.get(DcMotorEx.class, "flywheel_motor");
        outtakeMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setDirection(DcMotorEx.Direction.FORWARD);
        setPIDF(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
    }

    /** Changes the flywheel velocity PIDF while running (used for tuning). */
    public void setPIDF(double p, double i, double d, double f) {
        outtakeMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, i, d, f));
    }

    /** Flywheel motor current in amps (a separate hub read, so only call it when needed). */
    public double getOuttakeCurrentAmps() {
        return outtakeMotor.getCurrent(CurrentUnit.AMPS);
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
