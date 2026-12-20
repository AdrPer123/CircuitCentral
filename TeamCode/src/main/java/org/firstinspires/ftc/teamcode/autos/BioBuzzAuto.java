package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.shooting.LaunchCalculator;
import org.firstinspires.ftc.teamcode.shooting.LimelightAim;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * BIOBUZZ auto for a TURRET robot (Pedro Pathing 2.x).
 * Same route as BioBuzz_Red_Auto.turt / BioBuzz_Blue_Auto.turt.
 *
 * The chassis NEVER rotates: it holds one heading the whole match (intake facing your side wall).
 * The turret aims at the HIVE every loop from the robot's pose.
 *
 * Coordinates are Pedro (inches, 0-144, origin bottom-left) written for RED.
 * BLUE is the same route rotated 180 degrees around the field center (see p()).
 *
 * Route: launch preload -> sweep GARDEN pollen -> launch -> left FLOWER (intake + launch in place)
 *        -> top FLOWER -> launch -> PARK in LOADING ZONE (LEAVE 3 + PARK 5).
 */
public abstract class BioBuzzAuto extends OpMode {

    /** true = Blue alliance (mirrors every pose). */
    protected abstract boolean isBlue();

    // ---- Tune these for your robot -----------------------------------------
    static final double LAUNCH_TIME_S        = 1.2;  // time spent firing 4 POLLEN
    static final double FLOWER_INTAKE_S      = 0.8;  // time at a FLOWER intaking
    static final double SWEEP_POWER          = 0.4;  // slow drive while sweeping the GARDEN
    static final double FLOWER_APPROACH_POWER = 0.5; // slow drive into the left FLOWER (it's against the wall)
    // Launcher speed now depends on distance to the HIVE: tune the table in shooting/LaunchCalculator.java.
    public static final double TURRET_TICKS_PER_DEG = 4.0;  // turret encoder ticks per degree of turret turn
    public static final double TURRET_LIMIT_DEG     = 170;  // don't spin the turret past this (cable safety)
    public static final double TURRET_POWER         = 0.8;
    // Turret direction at INIT, relative to the robot front (0 = same way as intake).
    // 180 = turret points out the BACK of the robot, toward the HIVE, when you set up.
    public static final double TURRET_HOME_DEG      = 180;
    // Where the turret aims (RED coords). Middle of the red side of the HIVE.
    // Better: use the HIVE AprilTags to pick whichever CELL is facing up after a tip.
    public static final double AIM_X = 55, AIM_Y = 72;
    // Hardware names, from Daryn's code (DarynCode branch). Anything missing from your config is just skipped.
    public static final String INTAKE_LEFT_NAME  = "intake_motor_left";
    public static final String INTAKE_RIGHT_NAME = "intake_motor_right";
    public static final String LAUNCHER_NAME     = "flywheel";
    // The robot has no separate feeder: the intake pushes POLLEN into the flywheel.
    // If one is added later, name it "feeder" in the config and it is used instead.
    public static final String FEEDER_NAME       = "feeder";
    public static final String TURRET_NAME       = "turret";
    // STOPPER servo: holds POLLEN back from the flywheel. Closed while intaking/driving,
    // open only while shooting (and only once the flywheel is at speed).
    // TODO: these positions are GUESSES. Find the real ones with Motor Test (bumpers move the stopper).
    public static final String STOPPER_NAME          = "stopper";
    public static final double STOPPER_CLOSED        = 0.0;
    public static final double STOPPER_OPEN          = 0.5;
    // Mechanism directions (Daryn's IntakeSetup / OuttakeSetup). Check with the Motor Test (TeleOp):
    // intake pulls POLLEN in, launcher shoots out, feeder pushes toward the launcher,
    // turret encoder counts UP when it turns counter-clockwise (seen from above).
    public static final DcMotorSimple.Direction INTAKE_LEFT_DIR  = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction INTAKE_RIGHT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction LAUNCHER_DIR     = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction FEEDER_DIR       = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction TURRET_DIR       = DcMotorSimple.Direction.FORWARD;
    // ------------------------------------------------------------------------

    /** Chassis heading for the whole auto (RED): intake faces the red side wall. */
    public static final double CHASSIS_DEG = 180;
    /** Where the robot starts (RED coords, inches). TeleOp also uses this to reset its position. */
    public static final double START_X = 9, START_Y = 72;

    private Follower follower;
    private final Timer stateTimer = new Timer();
    private int state = 0;
    private DcMotorEx intakeLeft, intakeRight, launcher, feeder, turret;
    private Servo stopper;
    private final LimelightAim vision = new LimelightAim(); // HIVE AprilTag: corrects aim + distance
    private double aimX, aimY;
    private boolean launcherOn = false;     // should the launcher be spinning?
    private boolean feedRequested = false;  // does the auto want to shoot right now?
    private double launcherTarget = 0;      // current target speed from LaunchCalculator (ticks/sec)

    private PathChain scorePreload, toGarden, sweepGarden, scoreGarden,
            toLeftFlower, toTopFlower, scoreTopFlower, park;

    /** Red point -> alliance pose, always at the fixed chassis heading. */
    private Pose p(double x, double y) {
        if (isBlue()) return new Pose(144 - x, 144 - y, Math.toRadians(CHASSIS_DEG + 180));
        return new Pose(x, y, Math.toRadians(CHASSIS_DEG));
    }

    // ---- Field positions --------------------------------------------------
    // Every spot the robot drives to, written as RED (x, y) in inches.
    // p() flips them automatically when isBlue() is true.
    private Pose START, LAUNCH_START, GARDEN_APPROACH, GARDEN_END, LAUNCH_SOUTH,
            LEFT_FLOWER, TOP_FLOWER, LAUNCH_NORTH, PARK;

    private void buildPoses() {
        START           = p(START_X, START_Y);
        LAUNCH_START    = p(20,  72);
        GARDEN_APPROACH = p(30,  11);
        GARDEN_END      = p(13,  11);
        LAUNCH_SOUTH    = p(22,  30);
        LEFT_FLOWER     = p(17,  49);   // intake AND launch here
        TOP_FLOWER      = p(61, 134);   // intake reaches the FLOWER from its side
        LAUNCH_NORTH    = p(26, 112);
        PARK            = p(13, 104);
        // Mirror the turret's aim point too, so Blue aims at the blue side of the HIVE.
        aimX = isBlue() ? 144 - AIM_X : AIM_X;
        aimY = isBlue() ? 144 - AIM_Y : AIM_Y;
    }

    // ---- Path helpers -----------------------------------------------------
    // Turn a line or curve into a path the robot can follow, keeping the chassis
    // pointed the same way the whole time (only the turret turns).
    private PathChain path(BezierLine line, Pose end) {
        return follower.pathBuilder()
                .addPath(line)
                .setConstantHeadingInterpolation(end.getHeading())
                .build();
    }

    private PathChain path(BezierCurve curve, Pose end) {
        return follower.pathBuilder()
                .addPath(curve)
                .setConstantHeadingInterpolation(end.getHeading())
                .build();
    }

    // ---- The route, in order ----------------------------------------------
    private void buildPaths() {
        scorePreload   = path(new BezierLine(START, LAUNCH_START), LAUNCH_START);                  // 1. pull off the wall to shoot the preload
        toGarden       = path(new BezierCurve(LAUNCH_START, p(14, 40), GARDEN_APPROACH), GARDEN_APPROACH); // 2. curve down to the GARDEN
        sweepGarden    = path(new BezierLine(GARDEN_APPROACH, GARDEN_END), GARDEN_END);            // 3. drive slowly through the GARDEN, intaking
        scoreGarden    = path(new BezierLine(GARDEN_END, LAUNCH_SOUTH), LAUNCH_SOUTH);             // 4. go to the south launch spot
        toLeftFlower   = path(new BezierLine(LAUNCH_SOUTH, LEFT_FLOWER), LEFT_FLOWER);             // 5. go to the left FLOWER
        toTopFlower    = path(new BezierCurve(LEFT_FLOWER, p(16, 100), p(30, 134), TOP_FLOWER), TOP_FLOWER); // 6. curve up to the top FLOWER
        scoreTopFlower = path(new BezierLine(TOP_FLOWER, LAUNCH_NORTH), LAUNCH_NORTH);             // 7. go to the north launch spot
        park           = path(new BezierLine(LAUNCH_NORTH, PARK), PARK);                           // 8. park in the LOADING ZONE
    }

    // ---- Mechanisms (replace with your own subsystem calls) -----------------
    private void setIntake(double power) {
        if (intakeLeft != null)  intakeLeft.setPower(power);
        if (intakeRight != null) intakeRight.setPower(power);
    }
    private void intakeOn()       { setIntake(1); }
    private void intakeOff()      { setIntake(0); }
    private void launcherSpinUp() { launcherOn = true; }
    private void launcherOff()    { launcherOn = false; if (launcher != null) launcher.setVelocity(0); }
    private void feedOn()         { feedRequested = true; }
    private void feedOff()        { feedRequested = false; setFeed(0); }

    /**
     * Push POLLEN into the launcher: open the stopper and run the feeder if there is one,
     * otherwise the intake. Power 0 closes the stopper again.
     */
    private void setFeed(double power) {
        if (stopper != null) stopper.setPosition(power > 0 ? STOPPER_OPEN : STOPPER_CLOSED);
        if (feeder != null) feeder.setPower(power);
        else setIntake(power);
    }

    /** True when the launcher is spinning at the speed this distance needs. */
    private boolean launcherReady() {
        return launcher == null || LaunchCalculator.atSpeed(launcher.getVelocity(), launcherTarget);
    }

    /** Distance to the HIVE: measured by the Limelight when it sees the tag, else odometry. */
    private double shotDistance(Pose pose) {
        return vision.shotDistanceIn(LaunchCalculator.distance(pose, aimX, aimY));
    }

    /**
     * Called every loop. Sets the launcher speed from the robot's distance to the HIVE,
     * and only lets the feeder push POLLEN in while the launcher is at that speed AND the
     * turret is on target (so no POLLEN is wasted on a slow or off-target shot).
     */
    private void updateLauncher(Pose pose) {
        launcherTarget = LaunchCalculator.velocityForDistance(shotDistance(pose));
        if (launcher != null && launcherOn) launcher.setVelocity(launcherTarget);
        if (feedRequested) setFeed(launcherReady() && vision.aimed() ? 1 : 0);
    }

    /** Turret angle (degrees from its INIT direction) that points at the HIVE. */
    private double turretAngleDeg(Pose pose) {
        return LaunchCalculator.turretAngleDeg(pose, aimX, aimY, TURRET_HOME_DEG, TURRET_LIMIT_DEG);
    }

    /** Called every loop, so the turret tracks the HIVE while driving (camera-corrected). */
    private void aimTurret(Pose pose) {
        if (turret == null) return;
        double deg = vision.turretTargetDeg(turretAngleDeg(pose),
                turret.getCurrentPosition() / TURRET_TICKS_PER_DEG,
                turret.getVelocity() / TURRET_TICKS_PER_DEG,
                TURRET_LIMIT_DEG);
        turret.setTargetPosition((int) Math.round(deg * TURRET_TICKS_PER_DEG));
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(TURRET_POWER);
    }
    // ------------------------------------------------------------------------

    // ---- State machine helpers --------------------------------------------
    // The auto is a list of numbered steps ("states"). Each loop checks the current
    // step; when it's finished, the code moves on to the next number.

    /** Start driving a path and move to step `next`. */
    private void go(PathChain path, int next) {
        follower.followPath(path, true);
        setState(next);
    }

    /** Jump to step `s` and restart the step timer. */
    private void setState(int s) {
        state = s;
        stateTimer.resetTimer();
    }

    private boolean pathDone() { return !follower.isBusy(); }                                  // robot reached the end of its path?
    private boolean waited(double s) { return stateTimer.getElapsedTimeSeconds() >= s; }       // been in this step for s seconds?

    /**
     * The whole autonomous, step by step:
     *   0-2   shoot the preload
     *   3-7   sweep the GARDEN, then shoot
     *   8-10  left FLOWER: intake, then shoot in place
     *   11-14 top FLOWER: intake, drive to launch spot, shoot
     *   15    park (-1 = finished, do nothing)
     */
    private void autoUpdate() {
        switch (state) {
            case 0:  launcherSpinUp(); go(scorePreload, 1); break;
            case 1:  if (pathDone()) { feedOn(); setState(2); } break;                   // LaunchPreload
            case 2:  if (waited(LAUNCH_TIME_S)) { feedOff(); intakeOn(); go(toGarden, 3); } break;
            case 3:  if (pathDone()) { follower.followPath(sweepGarden, SWEEP_POWER, true); setState(4); } break;
            case 4:  if (pathDone()) setState(5); break;
            case 5:  if (waited(0.3)) { go(scoreGarden, 6); } break;                       // finish intake
            case 6:  if (pathDone()) { intakeOff(); feedOn(); setState(7); } break;     // LaunchGarden
            case 7:  if (waited(LAUNCH_TIME_S)) {                                           // slow, so it can't overshoot into the wall
                         feedOff(); intakeOn();
                         follower.followPath(toLeftFlower, FLOWER_APPROACH_POWER, true); setState(8);
                     } break;
            case 8:  if (pathDone()) setState(9); break;
            case 9:  if (waited(FLOWER_INTAKE_S)) { intakeOff(); feedOn(); setState(10); } break; // intake, then launch in place
            case 10: if (waited(LAUNCH_TIME_S)) { feedOff(); intakeOn(); go(toTopFlower, 11); } break;
            case 11: if (pathDone()) setState(12); break;
            case 12: if (waited(FLOWER_INTAKE_S)) { go(scoreTopFlower, 13); } break;     // IntakeTopFlower
            case 13: if (pathDone()) { intakeOff(); feedOn(); setState(14); } break;    // LaunchTopFlower
            case 14: if (waited(LAUNCH_TIME_S)) { feedOff(); launcherOff(); go(park, 15); } break;
            case 15: if (pathDone()) setState(-1); break;                                // Parked
            default: break;
        }
    }

    // ---- OpMode lifecycle --------------------------------------------------

    /** Runs once when you press INIT: find the motors, set directions, build the route. */
    @Override
    public void init() {
        intakeLeft  = hardwareMap.tryGet(DcMotorEx.class, INTAKE_LEFT_NAME);
        intakeRight = hardwareMap.tryGet(DcMotorEx.class, INTAKE_RIGHT_NAME);
        launcher    = hardwareMap.tryGet(DcMotorEx.class, LAUNCHER_NAME);
        feeder      = hardwareMap.tryGet(DcMotorEx.class, FEEDER_NAME);
        turret      = hardwareMap.tryGet(DcMotorEx.class, TURRET_NAME);
        stopper     = hardwareMap.tryGet(Servo.class, STOPPER_NAME);
        // Closed at INIT so the preloaded POLLEN can't roll into the flywheel.
        if (stopper != null) stopper.setPosition(STOPPER_CLOSED);
        if (intakeLeft != null)  intakeLeft.setDirection(INTAKE_LEFT_DIR);
        if (intakeRight != null) intakeRight.setDirection(INTAKE_RIGHT_DIR);
        if (launcher != null) {
            launcher.setDirection(LAUNCHER_DIR);
            // setVelocity() needs the encoder-based speed control.
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (feeder != null) {
            feeder.setDirection(FEEDER_DIR);
        }
        if (turret != null) {
            turret.setDirection(TURRET_DIR);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // At INIT the turret must point at the HIVE (out the back of the robot). That is 0 ticks.
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }

        vision.init(hardwareMap);

        follower = Constants.createFollower(hardwareMap);
        buildPoses();
        buildPaths();
        follower.setStartingPose(START);

        telemetry.addData("Alliance", isBlue() ? "BLUE" : "RED");
        // Show any mechanism the config is missing, so a wrong name doesn't silently skip it.
        telemetry.addData(INTAKE_LEFT_NAME,  intakeLeft  != null ? "ok" : "NOT FOUND");
        telemetry.addData(INTAKE_RIGHT_NAME, intakeRight != null ? "ok" : "NOT FOUND");
        telemetry.addData(LAUNCHER_NAME,     launcher    != null ? "ok" : "NOT FOUND");
        telemetry.addData(TURRET_NAME,       turret      != null ? "ok" : "NOT FOUND");
        telemetry.addData(STOPPER_NAME,      stopper     != null ? "ok (closed)" : "NOT FOUND - can't shoot");
        telemetry.addData(FEEDER_NAME,       feeder      != null ? "ok" : "none (intake feeds)");
        telemetry.addData(LimelightAim.NAME, vision.found() ? "ok" : "NOT FOUND - aiming by odometry only");
        telemetry.addLine("Robot centered on your alliance wall, INTAKE FACING THE WALL, turret pointing at the HIVE.");
        telemetry.update();
    }

    /** Runs once when you press START: spin up the launcher (speed set each loop) and begin at step 0. */
    @Override
    public void start() {
        vision.start();
        launcherSpinUp();
        setState(0);
    }

    /** Runs over and over until the 30 s are up: update position, aim turret, run the current step. */
    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.getPose();
        PoseStorage.pose = pose;          // TeleOp picks up from here
        PoseStorage.isBlue = isBlue();
        vision.update();
        aimTurret(pose);
        autoUpdate();
        updateLauncher(pose);

        telemetry.addData("State", state);
        telemetry.addData("X", "%.1f", pose.getX());
        telemetry.addData("Y", "%.1f", pose.getY());
        // Should stay at 180 (RED) / 0 (BLUE) the whole auto. If it changes, the robot was knocked or turned.
        telemetry.addData("Heading (deg)", "%.0f", Math.toDegrees(pose.getHeading()));
        telemetry.addData("Turret aim (deg)", "%.1f", turretAngleDeg(pose));
        telemetry.addData("Dist odo / cam (in)", "%.1f / %s", LaunchCalculator.distance(pose, aimX, aimY),
                vision.hasTarget() ? String.format("%.1f", vision.distanceIn()) : "no tag");
        telemetry.addData("Tag / tx / aim bias", "%d / %.1f / %.1f deg",
                vision.tagId(), vision.txDeg(), vision.aimBiasDeg());
        telemetry.addData("Aimed", vision.aimed());
        telemetry.addData("Launcher target / actual", "%.0f / %.0f",
                launcherTarget, launcher != null ? launcher.getVelocity() : 0.0);
        telemetry.addData("Launcher ready", launcherReady());
        telemetry.update();
    }

    /** Runs when auto ends or you press STOP: turn every mechanism off. */
    @Override
    public void stop() {
        feedOff();   // also closes the stopper
        intakeOff();
        launcherOff();
        if (turret != null) turret.setPower(0);
        vision.stop();
    }
}
