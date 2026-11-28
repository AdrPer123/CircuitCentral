package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.DECODE_Archive.Teleop.MecanumDrive;
@TeleOp
public class TeleopTest extends OpMode {
    private MecanumDrive drive = new MecanumDrive();
    //private IntakeSetup intake = new IntakeSetup();
    //private OuttakeSetup outtake = new OuttakeSetup();
    public DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private boolean isIntakeRunning = true;
    private boolean lf, lb, rf, rb;

    private final double[] outtakePowers = {0.0, 1100.0, 1250.0, 1500.0};
    private int powerIndex = 0;
    private double currentTargetPower;
    private double intakePower = 1.0;
    private boolean isIntakeOn, isIntakeRaised;

    @Override
    public void init() {
        drive.init(hardwareMap);
       // intake.init(hardwareMap);
        //outtake.init(hardwareMap);
    }
/*
    public void start() {
        drive.getImu().resetYaw();
    }
*/
    @Override
    public void loop() {
        /*if (gamepad1.left_bumper) {
            outtake.Servo_release();
        }
        else {
            outtake.Servo_stop();
        }
        outtake.setOuttakeVelocity(currentTargetPower);
         */
       double forward = -gamepad1.left_stick_y;
       double strafe = gamepad1.left_stick_x;
       double rotate = gamepad1.right_stick_x;
        drive.drive(forward, strafe, rotate);


        /*
        telemetry.addData("target power: ", outtakePowers[powerIndex]);
        currentTargetPower = outtakePowers[powerIndex];
        outtake.setOuttakeVelocity(currentTargetPower);
         */
        /*
        if (gamepad1.xWasPressed()) {
            isIntakeRaised = !isIntakeRaised;
        }
        if (isIntakeRaised) {
            intake.intakeLift();
        }
        else {
            intake.intakeLower();
        }
         */
        /*
        if (gamepad1.rightBumperWasPressed()) {
            isIntakeOn = !isIntakeOn;
        }
        if (gamepad1.aWasPressed()) {
            intakePower = -intakePower;
        }
        if (isIntakeOn) {
            intake.setIntakePow(intakePower);
        }
        else {
            intake.setIntakePow(0.0);
        }
        */
        /*
        if (gamepad1.yWasPressed()) {
            powerIndex = (powerIndex + 1) % outtakePowers.length;
        }
         */
        /*
        if (gamepad1.dpadUpWasPressed()) {
            outtake.hood_servo_adjust(0.1);
        }
        if (gamepad1.dpadDownWasPressed()) {
            outtake.hood_servo_adjust(-0.1);
        }
         */
    }

}
