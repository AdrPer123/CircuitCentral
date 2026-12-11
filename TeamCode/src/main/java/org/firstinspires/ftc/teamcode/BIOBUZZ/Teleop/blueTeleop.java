package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight.TurretMechanismAdvanced;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

@TeleOp
public class blueTeleop extends OpMode {

    private Limelight3A limelight;
    private MecanumDrive drive = new MecanumDrive();
    private Follower follower;
    private DcMotor flywheel;
    private IntakeSetup intake = new IntakeSetup();
    private double intakePower = 1.0;
    private boolean isIntakeOn;
    double pos = 0.5;
    boolean lastUp = false, lastDown = false;

    private double robotX, robotY, globalTurretAngle, robotAngle, pinpointTx, LLTx;
    // UPDATE HIVE X AND Y
    private double hiveX = 59;
    private double hiveY = 55; // position for red hive further from wall
    private Servo releaseServo;
    //60, 82
    //60, 60

    //80, 60

    //80,82
    double[] stepSizes = {0.1, 0.001, 0.0001, 0.00001};

    int stepIndex = 2;
    private final double ticksPerRevolution = 536.7; // filler value

    private final double gearRatio = 4.0; //gear teeth of turret gear/motor gear

    public final double ticksPerTurretRevolution = gearRatio*ticksPerRevolution;

    private static final double MAX_STALENESS_MS = 100;

    private final com.pedropathing.math.Pose startPose = new com.pedropathing.math.Pose(8.0, 8.0, Math.toRadians(0)); //NOT UPDATED

    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();

    private double getGlobalTurretAngle (double robotAngle, double LocalturretAngle) {
        return robotAngle+LocalturretAngle;
    }
    private double getPinpointTx (double robotX, double robotY, double globalTurretAngle) {

        return wrapDegrees(Math.toDegrees(Math.atan2((hiveY-robotY),(hiveX-robotX))) - globalTurretAngle);
    }
    private double deadband(double v, double t) {
        return Math.abs(v) < t ? 0.0 : v;
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }

    private static double squareInputWithSign(double input) {
        if (input > 0) {
            return input*input;
        }
        if (input < 0) {
            return -input*input;
        }
        else {
            return 0;
        }
    }

    @Override
    public void init() {
        releaseServo = hardwareMap.get(Servo.class, "releaseServo");
        turret.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        drive.init(hardwareMap);
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.init(hardwareMap);
    }

    @Override
    public void start() {
        turret.start();
        follower.setPose(startPose);
    }

    @Override
    public void loop() {
        follower.update();
        flywheel.setPower(1.0);
        /*
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        drive.drive(forward, strafe, rotate);
         */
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
        if (follower.pose().x() <= 72) {
            hiveX=59.0;
        }
        else {
            hiveX=85.0;
        }
        if (follower.pose().y() <=72) {
            hiveY=55.0;
        }
        else {
            hiveY=89.0;
        }
        double forward = -gamepad1.left_stick_y;
        double strafe  = -gamepad1.left_stick_x;
        double turn    = -squareInputWithSign(gamepad1.right_stick_x);

        DrivePowers powers = ManualDrive.fieldCentric(
                forward, strafe, turn, follower.pose().heading());
        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        double localTurretAngle = TurretMechanismAdvanced.turret.getCurrentPosition() * 360 / ticksPerTurretRevolution;
        robotX = follower.pose().x();
        robotY = follower.pose().y();
        robotAngle = Math.toDegrees(follower.pose().heading());
        globalTurretAngle = getGlobalTurretAngle(robotAngle, localTurretAngle);
        pinpointTx = getPinpointTx(robotX, robotY, globalTurretAngle);
        turret.update(true, pinpointTx, localTurretAngle);

        if (gamepad1.dpad_up && !lastUp) {     pos += 0.01;}
        if (gamepad1.dpad_down && !lastDown) pos -= 0.01;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // Coarse: hold bumpers to sweep

        pos = Math.max(0, Math.min(1, pos));
        releaseServo.setPosition(pos);
        telemetry.addData("Servo Position", "%.3f", pos);
        telemetry.update();
        telemetry.addData("Turret State", turret.getState());
        telemetry.addData("Turret Encoder Pos", turret.getCurrentPosition());
        telemetry.addData("Robot X", follower.pose().x());
        telemetry.addData("ROBOT Y", follower.pose().y());
        telemetry.addData("ROBOT ANGLE", robotAngle);
        telemetry.addData("LOCAL TURRET ANGLE", localTurretAngle);
        telemetry.addData("GLOBAL TURRET ANGLE", globalTurretAngle);
        telemetry.addData("pinpointTX", pinpointTx);
    }
}
