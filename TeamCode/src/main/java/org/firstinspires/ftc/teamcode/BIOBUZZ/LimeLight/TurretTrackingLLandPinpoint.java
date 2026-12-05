package org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight.TurretMechanismAdvanced;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

@TeleOp
public class TurretTrackingLLandPinpoint extends OpMode {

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

    private double ticksPerRevolution = 536.7; // filler value

    private double gearRatio = 4.0; //gear teeth of turret gear/motor gear

    public double ticksPerTurretRevolution = gearRatio*ticksPerRevolution;

    private static final double MAX_STALENESS_MS = 300;

    private boolean LLtracking;

    private final com.pedropathing.math.Pose startPose = new com.pedropathing.math.Pose(8, 8, Math.toRadians(90)); //NOT UPDATED

    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();

    private double getGlobalTurretAngle (double robotAngle, double LocalturretAngle) {
        return robotAngle+LocalturretAngle;
    }
    private double getPinpointTx (double robotX, double robotY, double globalTurretAngle) {

        return wrapDegrees(Math.toDegrees(Math.atan2((hiveY-robotY),(hiveX-robotX))) - globalTurretAngle);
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
        turret.init(hardwareMap);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void start() {
        limelight.start();
        turret.start();
        follower.setPose(startPose);
        turret.resetTurret();
    }

    @Override
    public void loop() {
        follower.update();
        LLResult result = limelight.getLatestResult();
        boolean LLhasTarget = result != null
                && result.isValid()
                && result.getStaleness() < MAX_STALENESS_MS;
        double tx = LLhasTarget ? result.getTx() : 0;
        double localTurretAngle = TurretMechanismAdvanced.turret.getCurrentPosition() * 360 / ticksPerTurretRevolution;
        if (LLhasTarget) {
            turret.update(LLhasTarget, tx, localTurretAngle);
            telemetry.addData("limelight tracking", true);
        }
        else  {
            robotX = follower.pose().x();
            robotY = follower.pose().y();
            robotAngle = Math.toDegrees(follower.pose().heading());
            globalTurretAngle = getGlobalTurretAngle(robotAngle, localTurretAngle);
            pinpointTx = getPinpointTx(robotX, robotY, globalTurretAngle);
            telemetry.addData("pinpoint tracking", true);
            turret.update(true, pinpointTx, localTurretAngle);
        }
        if (follower.pose().x() <= 72 && follower.pose().y() <=72) {
            hiveX=59.0;
            hiveY=55.0;
            limelight.pipelineSwitch(3);
            telemetry.addData("red", true);
        }
        if (follower.pose().y() <=72 && follower.pose().x()>=72) {
            hiveY=55.0;
            hiveX=85.0;
            limelight.pipelineSwitch(2);
            telemetry.addData("blue", true);
        }
        if (follower.pose().y() >=72 && follower.pose().x()>=72) {
            hiveY=89.0;
            hiveX=85.0;
            limelight.pipelineSwitch(1);
            telemetry.addData("far blue", true);
        }
        if (follower.pose().y() >=72 && follower.pose().x()<=72) {
            hiveY=89.0;
            hiveX=59.0;
            limelight.pipelineSwitch(0);
            telemetry.addData("far red", true);
        }
        double forward = -gamepad1.left_stick_y*1.2;
        double strafe  = -gamepad1.left_stick_x;
        double turn    = -squareInputWithSign(gamepad1.right_stick_x);

        DrivePowers powers = ManualDrive.fieldCentric(
                forward, strafe, turn, follower.pose().heading());
        ManualDrive.driveOrHold(follower, powers);
        telemetry.addData("Turret State", turret.getState());

        telemetry.addData("Turret Encoder Pos", turret.getCurrentPosition());
        telemetry.addData("Robot X", follower.pose().x());
        telemetry.addData("ROBOT Y", follower.pose().y());
        telemetry.addData("ROBOT ANGLE", robotAngle);
        telemetry.addData("LOCAL TURRET ANGLE", localTurretAngle);
        telemetry.addData("GLOBAL TURRET ANGLE", globalTurretAngle);
        telemetry.addData("pinpointTX", pinpointTx);
        follower.update();
    }

}
