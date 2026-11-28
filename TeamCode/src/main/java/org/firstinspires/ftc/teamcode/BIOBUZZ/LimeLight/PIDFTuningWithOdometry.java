package org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

@TeleOp
public class PIDFTuningWithOdometry extends OpMode {

    private Limelight3A limelight;
    private Follower follower;

    private double robotX, robotY, globalTurretAngle, robotAngle, pinpointTx, LLTx;
    // UPDATE HIVE X AND Y
    private double hiveX = 60;
    private double hiveY = 60; // position for red hive further from wall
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

    private final com.pedropathing.math.Pose startPose = new com.pedropathing.math.Pose(8.0, 8.0, Math.toRadians(0)); //NOT UPDATED

    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();

    private double getGlobalTurretAngle (double robotAngle, double LocalturretAngle) {
        return robotAngle+LocalturretAngle;
    }
    private double getPinpointTx (double robotX, double robotY, double globalTurretAngle) {

        return wrapDegrees(globalTurretAngle-Math.toDegrees(Math.atan2((hiveY-robotY),(hiveX-robotX))));
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }

    @Override
    public void init() {
        turret.init(hardwareMap);
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void start() {
        turret.start();
        follower.setPose(startPose);
    }

    @Override
    public void loop() {
        double localTurretAngle = TurretMechanismAdvanced.turret.getCurrentPosition() * 360 / ticksPerTurretRevolution;
        robotX = follower.pose().x();
        robotY = follower.pose().y();
        robotAngle = Math.toDegrees(follower.pose().heading());
        globalTurretAngle = getGlobalTurretAngle(robotAngle, localTurretAngle);
        pinpointTx = getPinpointTx(robotX, robotY, globalTurretAngle);
        turret.update(true, pinpointTx, localTurretAngle);
        follower.update();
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

        telemetry.addLine("-----------------------------");

        telemetry.addData("Tuning P", "%.5f (D-Pad L/R)", turret.getkP());
        telemetry.addData("Tuning D", "%.5f (D-Pad U/D)", turret.getkD());
        telemetry.addData("Step Size", "%.5f (B Button)", stepSizes[stepIndex]);

        telemetry.addLine("-----------------------------");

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
