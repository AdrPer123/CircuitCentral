package org.firstinspires.ftc.teamcode.BIOBUZZ.autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight.LimelightAim;
import org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight.TurretMechanismAdvanced;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.OuttakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

/**
 * BIOBUZZ auto for the turret robot (Pedro Pathing 3).
 *
 * The chassis NEVER rotates: it holds one heading the whole match (intake facing your side wall).
 * The turret aims at the HIVE every loop from the robot's Pinpoint pose.
 *
 * Coordinates are Pedro (inches, 0-144, origin bottom-left) written for RED.
 * BLUE is the same route rotated 180 degrees around the field center (see p()).
 *
 * SETUP: robot centered on your alliance wall (center 9 in from the wall), INTAKE FACING THE WALL,
 * turret pointing out the back of the robot at the HIVE.
 *
 * Route: launch preload -> sweep GARDEN -> launch -> left FLOWER (intake + launch in place)
 *        -> top FLOWER -> launch -> PARK in LOADING ZONE.
 *
 * Hardware comes from the team's subsystems: IntakeSetup (intake_motor_left/right),
 * OuttakeSetup (outtake_motor_left, release_servo, hood_servo), TurretMechanismAdvanced (turret).
 */
public abstract class BioBuzzAuto extends OpMode {

    /** true = Blue alliance (mirrors every pose). */
    protected abstract boolean isBlue();

    // ---- Tune these for your robot -----------------------------------------
    static final double LAUNCH_TIME_S     = 1.2;   // time spent firing
    static final double FLOWER_INTAKE_S   = 0.8;   // time at a FLOWER intaking
    static final double SWEEP_SPEED       = 20;    // inches/sec while sweeping the GARDEN (full speed is ~60)
    // Flywheel speed in ticks/sec. The TeleOp presets are 1100 / 1250 / 1500: test which one scores.
    static final double LAUNCHER_VELOCITY = 1250;
    static final double LAUNCHER_READY_TOLERANCE = 60;  // only feed when within this many ticks/sec of target
    // ---- Shooting while driving --------------------------------------------
    // On the way into each launch spot, start firing once the robot is this close (inches) to it.
    // The robot does not stop to shoot; it moves on as soon as it has arrived AND fired for LAUNCH_TIME_S.
    static final double SHOOT_ZONE_IN   = 18;
    // How long a shot takes to reach the HIVE (seconds). The turret aims ahead of the robot's motion
    // by this much. Raise it if moving shots land behind the HIVE (opposite the way the robot drives),
    // lower it if they land ahead. 0 = no leading.
    static final double FLIGHT_TIME_S   = 0.4;
    static final double TURRET_READY_DEG = 4;  // only feed when the turret is within this many degrees of its aim
    // Limelight "on target" check (LimelightAim.aimed) only applies below this robot speed (in/s).
    // While moving, the turret leads the shot on purpose, so the tag is meant to be off-centre.
    static final double VISION_GATE_MAX_SPEED = 5;
    // Turret: 536.7 ticks per motor rev x 4:1 gear (TurretTrackingLLandPinpoint), so ticks per turret degree.
    static final double TURRET_TICKS_PER_DEG = 536.7 * 4.0 / 360.0;
    static final double TURRET_LIMIT_DEG     = 170;  // never aim past this (cable safety)
    // Turret direction at INIT, relative to the robot front (0 = same way as intake).
    // 180 = turret points out the BACK of the robot, toward the HIVE, when you set up.
    static final double TURRET_HOME_DEG = 180;
    // If the turret turns AWAY from the HIVE, set this to -1.
    static final double TURRET_SIGN     = 1;
    // Where the turret aims: the UPWARD-FACING CELL of our HIVE, picked by the Limelight from the
    // HIVE AprilTags and switched after every TIP. Aim points and tag IDs: LimeLight/LimelightAim.java.
    // After a TIP mid-volley, keep the volley going at least this long so the turret can swing
    // to the other CELL and the rest of the POLLEN goes for a second TIP.
    static final double RETARGET_S = 0.6;
    // ------------------------------------------------------------------------

    /** Chassis heading for the whole auto (RED): intake faces the red side wall. */
    static final double CHASSIS_DEG = 180;

    private Follower follower;
    private final IntakeSetup intake = new IntakeSetup();
    private final OuttakeSetup outtake = new OuttakeSetup();
    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();
    private final LimelightAim vision = new LimelightAim(); // HIVE AprilTag: corrects the turret aim
    private double aimDeg = 0;  // turret angle to aim at this loop (odometry + camera correction + lead)

    private final Timer stateTimer = new Timer();
    private final Timer shotTimer = new Timer();
    private final Timer sinceTipTimer = new Timer();  // time since the Limelight last saw a TIP
    private int tipsHandled = 0;
    private int state = 0;
    private double aimX, aimY;
    private boolean feeding = false;
    private boolean shotStarted = false;
    private Velocity velocity = Velocity.zero();  // robot's field velocity (in/s), updated every loop

    private Path scorePreload, toGarden, sweepGarden, scoreGarden,
            toLeftFlower, toTopFlower, scoreTopFlower, park;

    /** Red point -> alliance pose, always at the fixed chassis heading. */
    private Pose p(double x, double y) {
        if (isBlue()) return new Pose(144 - x, 144 - y, Math.toRadians(CHASSIS_DEG + 180));
        return new Pose(x, y, Math.toRadians(CHASSIS_DEG));
    }

    // ---- Field positions (RED, inches) ------------------------------------
    private Pose START, LAUNCH_START, GARDEN_APPROACH, GARDEN_END, LAUNCH_SOUTH,
            LEFT_FLOWER, TOP_FLOWER, LAUNCH_NORTH, PARK;

    private void buildPoses() {
        START           = p(9,   72);
        LAUNCH_START    = p(20,  72);
        GARDEN_APPROACH = p(30,  11);
        GARDEN_END      = p(13,  11);
        LAUNCH_SOUTH    = p(22,  30);
        LEFT_FLOWER     = p(17,  49);   // intake AND launch here
        TOP_FLOWER      = p(61, 134);   // intake reaches the FLOWER from its side
        LAUNCH_NORTH    = p(26, 112);
        PARK            = p(13, 104);
        updateAimPoint();
    }

    /** Aim at the upward CELL of our HIVE (between the CELLS until the Limelight knows). */
    private void updateAimPoint() {
        aimX = vision.aimX();
        aimY = vision.aimY();
    }

    /** True once RETARGET_S has passed since the last TIP (the turret has swung to the new CELL). */
    private boolean retargeted() {
        return sinceTipTimer.seconds() >= RETARGET_S;
    }

    // ---- The route, in order ----------------------------------------------
    // Every path keeps the chassis at its fixed heading; only the turret turns.
    private void buildPaths() {
        double h = START.heading();
        scorePreload   = line(START, LAUNCH_START).constant(h);                                  // 1. pull off the wall, shoot preload
        toGarden       = curve(LAUNCH_START, p(14, 40), GARDEN_APPROACH).constant(h);           // 2. curve down to the GARDEN
        sweepGarden    = line(GARDEN_APPROACH, GARDEN_END).constant(h)                          // 3. drive slowly through the GARDEN
                .with(Constants.foresightConfig.maxVelocityConstraint.at(SWEEP_SPEED));
        scoreGarden    = line(GARDEN_END, LAUNCH_SOUTH).constant(h);                            // 4. south launch spot
        toLeftFlower   = line(LAUNCH_SOUTH, LEFT_FLOWER).constant(h);                           // 5. left FLOWER
        toTopFlower    = curve(LEFT_FLOWER, p(16, 100), p(30, 134), TOP_FLOWER).constant(h);    // 6. curve up to the top FLOWER
        scoreTopFlower = line(TOP_FLOWER, LAUNCH_NORTH).constant(h);                            // 7. north launch spot
        park           = line(LAUNCH_NORTH, PARK).constant(h);                                  // 8. park in the LOADING ZONE
    }

    // ---- Mechanisms --------------------------------------------------------
    private void intakeOn()       { intake.setIntakePow(1.0); }
    private void intakeOff()      { intake.setIntakePow(0.0); }
    private void launcherSpinUp() { outtake.setOuttakeVelocity(LAUNCHER_VELOCITY); }
    private void launcherOff()    { outtake.setOuttakeVelocity(0); }
    private void feedOn()         { feeding = true; }
    private void feedOff()        { feeding = false; outtake.Servo_stop(); }

    private boolean flywheelReady() {
        return Math.abs(outtake.getOuttakeVelocity() - LAUNCHER_VELOCITY) <= LAUNCHER_READY_TOLERANCE;
    }

    private boolean turretReady() {
        return Math.abs(aimDeg - turretCurrentDeg()) <= TURRET_READY_DEG;
    }

    private double robotSpeed() {
        return Math.hypot(velocity.vx, velocity.vy);
    }

    /** Limelight agrees we're on the HIVE (or no tag in view, or moving: then trust odometry). */
    private boolean visionReady() {
        return robotSpeed() > VISION_GATE_MAX_SPEED || vision.aimed();
    }

    /** Only run the feeder while the flywheel is at speed AND the turret is on target. */
    private void updateFeeder() {
        if (!feeding) return;
        if (flywheelReady() && turretReady() && visionReady()) outtake.Servo_release();
        else outtake.Servo_stop();
    }

    /**
     * Turret angle (degrees from its INIT direction, CCW positive) that points at the HIVE,
     * from odometry only. leadS > 0 aims at a point shifted against the robot's velocity by
     * that many seconds: a moving shot carries the robot's velocity and drifts onto the HIVE.
     */
    private double odometryAimDeg(Pose pose, double leadS) {
        double targetX = aimX - velocity.vx * leadS;
        double targetY = aimY - velocity.vy * leadS;
        double fieldAngle = Math.atan2(targetY - pose.y(), targetX - pose.x());
        return wrapDeg(Math.toDegrees(fieldAngle - pose.heading()) - TURRET_HOME_DEG);
    }

    /**
     * Once per loop: odometry aim, corrected by the Limelight, plus the moving-shot lead.
     * The camera sees the HIVE itself, so it corrects the aim WITHOUT lead; the lead is added after.
     */
    private void updateAim(Pose pose) {
        double noLead = odometryAimDeg(pose, 0);
        double lead = wrapDeg(odometryAimDeg(pose, FLIGHT_TIME_S) - noLead);
        double corrected = vision.turretTargetDeg(noLead, turretCurrentDeg(), turretSpeedDegS(),
                TURRET_LIMIT_DEG);
        aimDeg = Math.max(-TURRET_LIMIT_DEG, Math.min(TURRET_LIMIT_DEG, corrected + lead));
    }

    private static double wrapDeg(double deg) {
        return ((deg % 360) + 540) % 360 - 180; // wrap to [-180, 180)
    }

    private double turretCurrentDeg() {
        return TURRET_SIGN * turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
    }

    private double turretSpeedDegS() {
        return TURRET_SIGN * TurretMechanismAdvanced.turret.getVelocity() / TURRET_TICKS_PER_DEG;
    }

    /** Called every loop, so the turret tracks the HIVE while driving (uses the team's turret PD). */
    private void aimTurret() {
        double current = turretCurrentDeg();
        double error = TURRET_SIGN * (aimDeg - current);
        turret.update(true, error, current);
    }
    // ------------------------------------------------------------------------

    // ---- State machine helpers --------------------------------------------
    private void go(Path path, int next) {
        follower.follow(path);
        setState(next);
    }

    private void setState(int s) {
        state = s;
        stateTimer.reset();
    }

    private boolean pathDone() { return !follower.isBusy(); }
    private boolean waited(double s) { return stateTimer.seconds() >= s; }

    /**
     * Call every loop while driving INTO a launch spot. Starts firing once the robot is within
     * SHOOT_ZONE_IN of the spot (while still moving), and returns true once the robot has
     * arrived AND has been firing for LAUNCH_TIME_S, so the next leg can start right away.
     */
    private boolean shootOnTheWay() {
        if (!shotStarted && (pathDone() || follower.distanceToEndpoint() <= SHOOT_ZONE_IN)) {
            intakeOff();
            feedOn();
            shotStarted = true;
            shotTimer.reset();
        }
        if (shotStarted && pathDone() && shotTimer.seconds() >= LAUNCH_TIME_S && retargeted()) {
            feedOff();
            shotStarted = false;
            return true;
        }
        return false;
    }

    /**
     *   0-1   drive off the wall, shooting the preload on the way
     *   3-6   sweep the GARDEN, then shoot on the way to the south launch spot
     *   8-10  left FLOWER: intake, then shoot in place (the robot is stopped there to intake anyway)
     *   11-13 top FLOWER: intake, then shoot on the way to the north launch spot
     *   15    park (-1 = finished)
     */
    private void autoUpdate() {
        switch (state) {
            case 0:  launcherSpinUp(); go(scorePreload, 1); break;
            case 1:  if (shootOnTheWay()) { intakeOn(); go(toGarden, 3); } break;
            case 3:  if (pathDone()) { go(sweepGarden, 4); } break;
            case 4:  if (pathDone()) setState(5); break;
            case 5:  if (waited(0.3)) { go(scoreGarden, 6); } break;
            case 6:  if (shootOnTheWay()) { intakeOn(); go(toLeftFlower, 8); } break;
            case 8:  if (pathDone()) setState(9); break;
            case 9:  if (waited(FLOWER_INTAKE_S)) { intakeOff(); feedOn(); setState(10); } break;
            case 10: if (waited(LAUNCH_TIME_S) && retargeted()) { feedOff(); intakeOn(); go(toTopFlower, 11); } break;
            case 11: if (pathDone()) setState(12); break;
            case 12: if (waited(FLOWER_INTAKE_S)) { go(scoreTopFlower, 13); } break;
            case 13: if (shootOnTheWay()) { launcherOff(); go(park, 15); } break;
            case 15: if (pathDone()) setState(-1); break;
            default: break;
        }
    }

    // ---- OpMode lifecycle --------------------------------------------------
    @Override
    public void init() {
        intake.init(hardwareMap);
        outtake.init(hardwareMap);
        outtake.hood_servo_adjust(0);   // hood to OuttakeSetup's default position (0.3)
        turret.init(hardwareMap);       // resets the turret encoder: it must point at the HIVE now
        // Start the camera now, so it already knows which CELL is up when the match starts.
        vision.init(hardwareMap, isBlue());
        vision.start();

        follower = Constants.create(hardwareMap);
        buildPoses();
        buildPaths();
        follower.setPose(START);

        telemetry.addData("Alliance", isBlue() ? "BLUE" : "RED");
        telemetry.addData("Limelight", vision.found() ? "ok" : "NOT FOUND - aiming by odometry only");
        telemetry.addLine("Robot centered on your alliance wall, center 9 in from it,");
        telemetry.addLine("INTAKE FACING THE WALL, turret pointing out the back at the HIVE.");
        telemetry.update();
    }

    /** While waiting for START: the Limelight looks at the HIVE (nothing moves). */
    @Override
    public void init_loop() {
        vision.update();
        updateAimPoint();
        telemetry.addData("Alliance", isBlue() ? "BLUE" : "RED");
        telemetry.addData("HIVE (Limelight)", vision.status());
        telemetry.addLine(vision.upCell() == LimelightAim.Cell.UNKNOWN
                ? "Can't tell which CELL is up yet: will aim between the CELLS until it can."
                : "Ready: aiming at the upward CELL.");
        telemetry.update();
    }

    @Override
    public void start() {
        turret.start();
        tipsHandled = vision.tipsSeen();
        setState(0);
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        velocity = follower.velocity();
        vision.update();
        if (vision.tipsSeen() != tipsHandled) {   // the HIVE just TIPPED: swing to the other CELL
            tipsHandled = vision.tipsSeen();
            sinceTipTimer.reset();
        }
        updateAimPoint();
        updateAim(pose);
        aimTurret();
        autoUpdate();
        updateFeeder();

        telemetry.addData("State", state);
        telemetry.addData("X", "%.1f", pose.x());
        telemetry.addData("Y", "%.1f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Turret target / actual (deg)", "%.1f / %.1f",
                aimDeg, turretCurrentDeg());
        telemetry.addData("Flywheel target / actual", "%.0f / %.0f",
                LAUNCHER_VELOCITY, outtake.getOuttakeVelocity());
        telemetry.addData("Speed (in/s)", "%.1f", robotSpeed());
        telemetry.addData("HIVE (Limelight)", vision.status());
        telemetry.addData("TIPS this auto", vision.tipsSeen() + " (20 pts each)");
        telemetry.addData("Feeding / flywheel / turret / camera ready", "%b / %b / %b / %b",
                feeding, flywheelReady(), turretReady(), visionReady());
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
        intakeOff();
        feedOff();
        launcherOff();
        TurretMechanismAdvanced.turret.setPower(0);
        vision.stop();
    }
}
