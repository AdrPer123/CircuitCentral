package org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight;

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

import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.FlowerOpener;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.MecanumDrive;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.Stopper;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

@TeleOp
public class PDTuningWithOdometry extends OpMode {

    private Limelight3A limelight;
    private MecanumDrive drive = new MecanumDrive();
    private Follower follower;
    private DcMotor flywheel;
    private IntakeSetup intake = new IntakeSetup();
    private FlowerOpener flowerOpener = new FlowerOpener(); // X toggles arms up/down
    private Stopper stopper = new Stopper(); // B toggles ball stopper in/out
    private double intakePower = 1.0;
    private boolean isIntakeOn;
    private static final double FLYWHEEL_SHOOT_POWER = 1.0;
    double pos = 0.5;
    boolean lastUp = false, lastDown = false;

    private double robotX, robotY, globalTurretAngle, robotAngle, pinpointTx, LLTx;
    // UPDATE HIVE X AND Y
    private double hiveX = 60;
    private double hiveY = 60; // position for red hive further from wall
    private Servo turretServo;
    //60, 82
    //60, 60

    //80, 60

    //80,82
    double[] stepSizes = {0.1, 0.001, 0.0001, 0.00001};

    int stepIndex = 2;
    private double ticksPerRevolution = 536.7; // filler value

    private double gearRatio = 4.0; //gear teeth of turret gear/motor gear

    public double ticksPerTurretRevolution = gearRatio*ticksPerRevolution;

    private static final double MAX_STALENESS_MS = 100;

    private boolean LLtracking;

    private final com.pedropathing.math.Pose startPose = new com.pedropathing.math.Pose(8.875, 8.875, Math.toRadians(0)); // half of 17.75 in = flush in corner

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
        turretServo = hardwareMap.get(Servo.class, "turret_servo");
        turret.init(hardwareMap);
        follower = Constants.create(hardwareMap);
        drive.init(hardwareMap);
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel_motor");
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.init(hardwareMap);
        flowerOpener.init(hardwareMap);
        stopper.init(hardwareMap);
    }

    @Override
    public void start() {
        turret.start();
        follower.setPose(startPose);
        flowerOpener.raise(); // arms start straight up
        stopper.close(); // stopper starts IN so pre-loaded balls stay put
    }

    @Override
    public void loop() {
        follower.update();
        flywheel.setPower(FLYWHEEL_SHOOT_POWER);
        /*
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        drive.drive(forward, strafe, rotate);
         */
        if (gamepad1.xWasPressed()) {
            flowerOpener.toggle();
        }
        flowerOpener.handleTuningInput(gamepad2);
        if (gamepad1.bWasPressed()) {
            stopper.toggle();
        }
        stopper.handleTuningInput(gamepad2);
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
        double forward = -gamepad1.left_stick_y*1.2;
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
        /*
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            turret.setkP(turret.getkP() - stepSizes[stepIndex]);
        }
        if (gamepad1.dpadRightWasPressed()) {
            turret.setkP(turret.getkP() + stepSizes[stepIndex]);
        }

        if (gamepad1.dpadUpWasPressed()) {
            turret.setkD(turret.getkD() + stepSizes[stepIndex]);
        }
        if (gamepad1.dpadDownWasPressed()) {
            turret.setkD(turret.getkD() - stepSizes[stepIndex]);
        }
         */
        if (gamepad1.dpad_up && !lastUp) {     pos += 0.01;}
        if (gamepad1.dpad_down && !lastDown) pos -= 0.01;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // Coarse: hold bumpers to sweep

        pos = Math.max(0, Math.min(1, pos));
        turretServo.setPosition(pos);
        telemetry.addData("Position", "%.3f", pos);
        telemetry.update();

        telemetry.addLine("-----------------------------");

        telemetry.addData("Tuning P", "%.5f (D-Pad L/R)", turret.getkP());
        telemetry.addData("Tuning D", "%.5f (D-Pad U/D)", turret.getkD());
        telemetry.addData("Step Size", "%.5f (B Button)", stepSizes[stepIndex]);

        telemetry.addLine("-----------------------------");

        telemetry.addData("Flywheel power", "%.2f", FLYWHEEL_SHOOT_POWER);
        flowerOpener.addTelemetry(telemetry); // X toggles; gamepad2 tunes positions
        stopper.addTelemetry(telemetry); // B toggles; gamepad2 D-pad L/R tunes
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
