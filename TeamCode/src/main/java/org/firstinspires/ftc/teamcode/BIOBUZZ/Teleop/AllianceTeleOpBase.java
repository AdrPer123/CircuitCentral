package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight.TurretMechanismAdvanced;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

/**
 * Competition TeleOp shared by RedAllianceTeleOp and BlueAllianceTeleOp. No tuning: it uses the
 * values tuned in ShotDistanceTuner (flywheel PIDF and speed formula in OuttakeSetup, kick in
 * ShotFeeder, stopper positions in Stopper).
 *
 * The turret always aims at OUR alliance's HIVE (red x 59, blue x 85; near/far cell by the robot's y),
 * and the flywheel speed follows the distance (OuttakeSetup.speedForDistance).
 *
 * Start pose: the pose AUTO left in PoseStorage, or else our alliance's start corner.
 *
 * Drive is ROBOT-CENTRIC with plain motor powers (MecanumDrive), no Pedro path following or hold
 * (Dec 13: Pedro's hold made the robot turn/wobble on its own after AUTO). The Pinpoint is still read
 * every loop (Pedro's PinpointLocalizer, same coordinates as AUTO) so the turret can aim.
 *
 * GAMEPAD 1
 *   Left stick / right stick X   drive / turn. Robot-centric (stick forward = robot's front) in "Red/Blue
 *                                TeleOp"; field-centric (stick forward = away from us) in the "Field Centric" ones
 *   X                            flywheel ON / OFF (starts ON at START; speed is automatic)
 *   Right trigger (hold)         shoot (stopper opens + kick; release = stopper closes)
 *   Right bumper                 intake ON / OFF (starts ON at START)
 *   Left trigger (hold)          intake reverse (spit out NECTAR)
 *   (Left bumper: flower arms UP / DOWN, commented out until the arms are back on the robot)
 *   Back                         reset position: only with the robot flush in our start corner
 */
public abstract class AllianceTeleOpBase extends OpMode {

    private static final double TICKS_PER_TURRET_REV = 4.0 * 536.7; // gear ratio x motor ticks
    private static final double READY_TOLERANCE = 30;              // same as ShotDistanceTuner
    private static final double AIM_TOLERANCE = 3.0;               // degrees, for telemetry only
    private static final double NEAR_CELL_Y = 56.0, FAR_CELL_Y = 90.0;

    private final MecanumDrive drive = new MecanumDrive();
    private PinpointLocalizer localizer;
    private final OuttakeSetup outtake = new OuttakeSetup();
    private final IntakeSetup intake = new IntakeSetup();
    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();
    // private final FlowerOpener flowerOpener = new FlowerOpener(); // no flower arms on the robot (Dec 12)
    private final Stopper stopper = new Stopper();
    private final ShotFeeder shotFeeder = new ShotFeeder(stopper);

    private boolean flywheelOn = false;
    private boolean intakeOn = false;
    private String startPoseSource = "";

    /** "RED" or "BLUE", for telemetry. */
    protected abstract String allianceName();

    /** x of our HIVE's cells. */
    protected abstract double hiveX();

    /** Our start corner pose, used when AUTO left no pose (and by the Back reset). */
    protected abstract Pose cornerStartPose();

    /** true = field-centric drive (the "Field Centric" TeleOps); false = robot-centric (default). */
    protected boolean fieldCentric() {
        return false;
    }

    /** Field-centric only: field direction of "stick forward" (radians), so forward is away from OUR drivers. */
    protected abstract double driverHeadingOffsetRadians();

    @Override
    public void init() {
        drive.init(hardwareMap);
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig); // odometry only, no driving
        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);
        // flowerOpener.init(hardwareMap);
        stopper.init(hardwareMap); // no motion at INIT; goes IN at START
        telemetry.addData("Alliance", allianceName());
        telemetry.addData("Start pose", PoseStorage.currentPose != null
                ? "from AUTO" : "start corner: robot must be flush in our corner");
    }

    @Override
    public void start() {
        turret.start();
        if (PoseStorage.currentPose != null) {
            localizer.setPose(PoseStorage.currentPose);
            startPoseSource = "from AUTO";
            PoseStorage.currentPose = null; // use it once
        } else {
            localizer.setPose(cornerStartPose());
            startPoseSource = "start corner";
        }
        // flowerOpener.raise();
        stopper.close();
        shotFeeder.reset();
        flywheelOn = true; // spins up automatically at START (never at INIT: no motion before START)
        intakeOn = true; // runs from START; RB turns it off (watch G407: max 4 held, G408: no opponent NECTAR)
    }

    @Override
    public void loop() {
        // ---- Drive ----
        localizer.update(); // first, so field-centric uses this loop's heading

        // ---- Drive: plain powers, no Pedro hold (same stick mapping as TeleopTest) ----
        double forward = -gamepad1.left_stick_y * 1.2;
        double strafe = gamepad1.left_stick_x;                      // + = right
        double turn = squareInputWithSign(gamepad1.right_stick_x);  // + = turn right
        if (fieldCentric()) {
            // Sticks are in the drivers' frame; turn them into the robot's frame using the Pinpoint heading.
            double a = localizer.state().pose().heading() - driverHeadingOffsetRadians();
            double robotForward = forward * Math.cos(a) - strafe * Math.sin(a);
            double robotStrafe = forward * Math.sin(a) + strafe * Math.cos(a);
            forward = robotForward;
            strafe = robotStrafe;
        }
        drive.drive(forward, strafe, turn);

        if (gamepad1.backWasPressed()) {
            localizer.setPose(cornerStartPose()); // driver pushed the robot flush into our corner
            startPoseSource = "reset to corner";
        }

        // ---- Target: our HIVE; near or far cell by which half the robot is in ----
        Pose pose = localizer.state().pose();
        double cellX = hiveX();
        double cellY = pose.y() <= 72 ? NEAR_CELL_Y : FAR_CELL_Y;
        double distance = Math.hypot(cellX - pose.x(), cellY - pose.y());

        // ---- Turret auto-aim ----
        double localTurretAngle = TurretMechanismAdvanced.turret.getCurrentPosition() * 360 / TICKS_PER_TURRET_REV;
        double globalTurretAngle = Math.toDegrees(pose.heading()) + localTurretAngle;
        double turretError = wrapDegrees(Math.toDegrees(Math.atan2(cellY - pose.y(), cellX - pose.x())) - globalTurretAngle);
        turret.update(true, turretError, localTurretAngle);

        // ---- Flywheel: speed from distance ----
        if (gamepad1.xWasPressed()) flywheelOn = !flywheelOn;
        double targetSpeed = OuttakeSetup.speedForDistance(distance);
        outtake.setOuttakeVelocity(flywheelOn ? targetSpeed : 0);
        double actualSpeed = outtake.getOuttakeVelocity();
        boolean ready = flywheelOn && Math.abs(actualSpeed - targetSpeed) <= READY_TOLERANCE;
        boolean aimed = Math.abs(turretError) <= AIM_TOLERANCE;

        // ---- Intake, arms, shooting ----
        if (gamepad1.rightBumperWasPressed()) intakeOn = !intakeOn;
        // if (gamepad1.leftBumperWasPressed()) flowerOpener.toggle();
        boolean shootHeld = gamepad1.right_trigger > 0.5;
        double feedPower = shotFeeder.update(shootHeld, intakeOn ? 1.0 : 0.0);
        boolean intakeReverse = gamepad1.left_trigger > 0.5; // wins over shooting
        intake.setIntakePow(intakeReverse ? -1.0 : feedPower);

        // ---- Telemetry ----
        telemetry.addData("Alliance", "%s | %s | position %s", allianceName(),
                fieldCentric() ? "FIELD centric" : "ROBOT centric", startPoseSource);
        telemetry.addData("Flywheel", "%s | target %.0f | actual %.0f | %s",
                flywheelOn ? "ON" : "OFF", targetSpeed, actualSpeed, ready ? "READY" : "not ready");
        telemetry.addData("Distance", "%.1f in | cell (%.0f, %.0f) | turret %s",
                distance, cellX, cellY, aimed ? "aimed" : "NOT aimed");
        telemetry.addData("Intake", "%s | stopper %s",
                intakeReverse ? "REVERSE" : (intakeOn ? "ON" : "OFF"), stopper.isIn() ? "IN" : "OUT");
        telemetry.addData("Robot", "x %.1f  y %.1f  heading %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    @Override
    public void stop() {
        drive.drive(0, 0, 0);
        outtake.setOuttakeVelocity(0);
        intake.setIntakePow(0);
        stopper.stop();
        if (TurretMechanismAdvanced.turret != null) TurretMechanismAdvanced.turret.setPower(0);
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }

    private static double squareInputWithSign(double input) {
        return Math.signum(input) * input * input;
    }
}
