package org.firstinspires.ftc.teamcode.BIOBUZZ.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.OuttakeSetup;

/**
 * BIOBUZZ autonomous: leave the wall, launch into the upward-facing CELL to TIP the
 * HIVE, then park.
 *
 * Scoring this targets: AUTO LEAVE 3, HIVE TIP 20, AUTO PARK 5.
 *
 * Aiming uses the AprilTag cluster on the underside of the CELL. The cluster origin
 * is at the centre of the CELL opening, so pointing at the tag pose is pointing at
 * the hole. Tags move with the HIVE, so there is no field localisation here.
 *
 * Everything in the TUNE block below is a starting guess and must be set on a real
 * field before this scores.
 */
@Autonomous(name = "BIOBUZZ Auto - Tip Hive", group = "Auto")
public class TipHiveAuto extends OpMode {

    // ===================== TUNE =====================
    private static final int LIMELIGHT_PIPELINE = 8;

    /** Flywheel speed for a CELL shot, in encoder ticks per second. */
    private static final double SHOT_VELOCITY_TPS = 1500.0;
    private static final double VELOCITY_TOLERANCE_TPS = 60.0;

    /** How many ARTIFACTS to launch before giving up on the TIP and parking. */
    private static final int SHOTS_TO_ATTEMPT = 3;
    private static final double RELEASE_HOLD_SEC = 0.35;
    private static final double RECOVER_SEC = 0.45;

    /** Hood position at two known ranges; anything between is interpolated. */
    private static final double NEAR_RANGE_IN = 24.0;
    private static final double NEAR_HOOD = 0.15;
    private static final double FAR_RANGE_IN = 96.0;
    private static final double FAR_HOOD = 0.55;

    /** Give up on a vision lock after this long and shoot on the path heading. */
    private static final double AIM_TIMEOUT_SEC = 2.0;
    private static final double AIM_TOLERANCE_DEG = 2.0;

    // Field poses. Replace with values measured on your field.
    private final Pose startPose = new Pose(9.0, 60.0, Math.toRadians(0));
    private final Pose shootPose = new Pose(36.0, 60.0, Math.toRadians(0));
    private final Pose parkPose = new Pose(60.0, 36.0, Math.toRadians(0));
    // ================== END OF TUNE ==================

    private enum State { DRIVE_TO_SHOOT, AIM, SHOOT, RECOVER, DRIVE_TO_PARK, DONE }

    private Follower follower;
    private OuttakeSetup outtake;
    private IntakeSetup intake;
    private Limelight3A limelight;
    private Timer stateTimer, opModeTimer;

    private Path toShoot, toPark;
    /** Heading (radians) the robot is turning to while aiming, or NaN when not turning. */
    private double turnTarget = Double.NaN;
    private State state;
    private int shotsFired;
    private double lastRangeIn = -1;
    private double lastTxDeg = 0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        outtake = new OuttakeSetup();
        outtake.init(hardwareMap);
        intake = new IntakeSetup();
        intake.init(hardwareMap);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);

        stateTimer = new Timer();
        opModeTimer = new Timer();

        buildPaths();
        telemetry.addLine("BIOBUZZ auto ready");
    }

    private void buildPaths() {
        toShoot = Paths.line(startPose, shootPose).linear(startPose, shootPose);
        toPark = Paths.line(shootPose, parkPose).linear(shootPose, parkPose);
    }

    @Override
    public void start() {
        opModeTimer.reset();
        limelight.start();
        follower.follow(toShoot);
        setState(State.DRIVE_TO_SHOOT);
    }

    @Override
    public void loop() {
        // Pedro only moves the drivetrain when this is called, every single loop.
        follower.update();
        runStateMachine();
        report();
    }

    private void runStateMachine() {
        switch (state) {
            case DRIVE_TO_SHOOT:
                // Spin up while still driving so the flywheel is ready on arrival.
                outtake.setOuttakeVelocity(SHOT_VELOCITY_TPS);
                if (follower.atParametricEnd()) {
                    setState(State.AIM);
                }
                break;

            case AIM:
                outtake.setOuttakeVelocity(SHOT_VELOCITY_TPS);
                boolean haveTarget = updateAimFromLimelight();
                boolean aimed = haveTarget && Math.abs(lastTxDeg) <= AIM_TOLERANCE_DEG;
                boolean timedOut = stateTimer.seconds() > AIM_TIMEOUT_SEC;

                if (haveTarget && !aimed && !isTurning()) {
                    // Pedro 3 has no turnTo: hold this spot at the new heading.
                    turnTarget = follower.pose().heading() + Math.toRadians(lastTxDeg);
                    follower.hold(follower.pose().withHeading(turnTarget));
                }
                if ((aimed || timedOut) && atShotSpeed() && !isTurning()) {
                    outtake.Servo_release();
                    setState(State.SHOOT);
                }
                break;

            case SHOOT:
                if (stateTimer.seconds() > RELEASE_HOLD_SEC) {
                    outtake.Servo_stop();
                    shotsFired++;
                    setState(State.RECOVER);
                }
                break;

            case RECOVER:
                outtake.setOuttakeVelocity(SHOT_VELOCITY_TPS);
                if (stateTimer.seconds() > RECOVER_SEC) {
                    if (shotsFired >= SHOTS_TO_ATTEMPT) {
                        follower.follow(Paths.line(follower.pose(), parkPose).linear(follower.pose(), parkPose));
                        setState(State.DRIVE_TO_PARK);
                    } else {
                        setState(State.AIM);
                    }
                }
                break;

            case DRIVE_TO_PARK:
                outtake.setOuttakeVelocity(0);
                intake.setIntakePow(0);
                if (follower.atParametricEnd()) {
                    setState(State.DONE);
                }
                break;

            case DONE:
            default:
                outtake.setOuttakeVelocity(0);
                intake.setIntakePow(0);
                break;
        }
    }

    /** Points the hood at the CELL. Returns false when no tag is visible. */
    private boolean updateAimFromLimelight() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getFiducialResults().isEmpty()) {
            return false;
        }

        LLResultTypes.FiducialResult tag = result.getFiducialResults().get(0);
        // Camera space is x = right, y = down, z = forward.
        Position p = tag.getTargetPoseRobotSpace().getPosition().toUnit(DistanceUnit.INCH);
        lastRangeIn = Math.hypot(p.z, p.x);
        lastTxDeg = result.getTx();

        // OuttakeSetup has no absolute setter: adjust by the difference to land on the target.
        outtake.hood_servo_adjust(hoodForRange(lastRangeIn) - outtake.hood_position);
        return true;
    }

    private double hoodForRange(double rangeIn) {
        double t = (rangeIn - NEAR_RANGE_IN) / (FAR_RANGE_IN - NEAR_RANGE_IN);
        t = Math.max(0.0, Math.min(1.0, t));
        return NEAR_HOOD + t * (FAR_HOOD - NEAR_HOOD);
    }

    private boolean atShotSpeed() {
        // This robot has one flywheel motor (OuttakeSetup.outtakeMotor).
        return Math.abs(outtake.getOuttakeVelocity() - SHOT_VELOCITY_TPS) <= VELOCITY_TOLERANCE_TPS;
    }

    /** True while the robot is still rotating toward turnTarget (within 1.5 degrees counts as done). */
    private boolean isTurning() {
        if (Double.isNaN(turnTarget)) return false;
        double err = Math.atan2(Math.sin(turnTarget - follower.pose().heading()),
                Math.cos(turnTarget - follower.pose().heading()));
        if (Math.abs(Math.toDegrees(err)) <= 1.5) { turnTarget = Double.NaN; return false; }
        return true;
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }

    private void report() {
        telemetry.addData("state", state);
        telemetry.addData("auto time", "%.1f s", opModeTimer.seconds());
        telemetry.addData("shots", "%d / %d", shotsFired, SHOTS_TO_ATTEMPT);
        telemetry.addData("pose", "x %.1f y %.1f h %.1f",
                follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        telemetry.addData("flywheel", "%.0f (target %.0f)",
                outtake.getOuttakeVelocity(), SHOT_VELOCITY_TPS);
        if (lastRangeIn >= 0) {
            telemetry.addData("target", "range %.1f in | tx %.1f deg", lastRangeIn, lastTxDeg);
        } else {
            telemetry.addLine("target: no tag seen yet");
        }
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}
