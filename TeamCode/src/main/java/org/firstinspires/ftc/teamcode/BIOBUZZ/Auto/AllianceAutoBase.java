package org.firstinspires.ftc.teamcode.BIOBUZZ.Auto;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.BIOBUZZ.LimeLight.TurretMechanismAdvanced;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.IntakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.OuttakeSetup;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.PoseStorage;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.ShotFeeder;
import org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop.Stopper;
import org.firstinspires.ftc.teamcode.BIOBUZZ.pedro.Constants;

/**
 * Competition AUTO shared by RedAuto and BlueAuto (paths from Turtle Tracer trajectory.turt, Dec 13).
 *
 * RED plan (Pedro coordinates, inches):
 *   START (9.17, 32.85) facing 0 deg -> SHOOT_A (22.6, 21.8), no turn (TURN_ON_FIRST_PATH);
 *     fire the 4 pre-loads at the red near cell
 *   -> turn in place to 270 deg at SHOOT_A -> GARDEN_APPROACH (12, 22)
 *   -> straight into GARDEN (12, 12.5) with the intake on, intake 3 s
 *   -> curve via (26, 68) -> SHOOT_B (22.6, 124.2) with the intake still on, fire at the red far cell
 *   -> PARK (14, 101)
 *   then the turret turns back to straight ahead and the pose is saved for TeleOp.
 *   Heading is 270 deg from SHOOT_A on.
 *
 * SHOOT + PARK variant (shootThenParkOnly() = true, RedAutoShootPark / BlueAutoShootPark):
 *   START -> SHOOT_A, fire the 4 pre-loads -> curve via (24, 72) -> PARK (14, 101).
 *   No GARDEN pickup, no SHOOT_B.
 *
 * GARDEN pickup: runs without a ball sensor (PICKUP_WITHOUT_SENSOR). Rule G407: never hold more
 * than 4, so make sure the SHOOT_A volley really empties the robot.
 *
 * Turret and flywheel speed formula are the same as in the TeleOps. Each volley kicks ONCE (TeleOp
 * kick) for ONCE_MS, then switches to REPEAT kicks to clear a stuck ball.
 * SETUP (red): flat BACK flush against the left wall (x = 0), facing the field (0 deg), center
 * 32.85 in from the audience wall; turret pointing straight ahead (its zero); 4 POLLEN loaded.
 */
public abstract class AllianceAutoBase extends OpMode {

    protected enum Alliance { RED, BLUE }

    // ---- Blue = red transformed. NOT VERIFIED on a real field. ----
    // true  = 180 deg rotation about the field center: (x, y, h) -> (144 - x, 144 - y, h + 180)
    // false = mirror across x = 72:                    (x, y, h) -> (144 - x, y, 180 - h)
    protected static final boolean BLUE_USES_ROTATION = true;

    // ---- RED poses {x, y, heading_deg} ----
    // START: back flush against the x = 0 wall, facing 0 deg (trajectory.turt).
    private static final double[] START = {9.17, 32.85, 0};
    private static final double[] SHOOT_A = {22.6, 21.8, 270};
    /** false = keep the start heading on the first path and do the 90 deg turn on the next path instead.
     *  Dec 13: turning while driving the short first path stuttered. The turret aims either way. */
    private static final boolean TURN_ON_FIRST_PATH = false;
    // GARDEN stop: Dec 13 .turt had (11, 11.5), but the robot ended flush in the corner and the intake
    // hit the walls. Pulled back from the audience wall (y) and the side wall (x). Raise these if it still touches.
    private static final double GARDEN_WALL_GAP_X = 1.0; // in, extra gap from the x = 0 wall
    private static final double GARDEN_WALL_GAP_Y = 1.0; // in, extra gap from the y = 0 (audience) wall
    private static final double[] GARDEN = {11.0 + GARDEN_WALL_GAP_X, 11.5 + GARDEN_WALL_GAP_Y, 270};
    /** In front of the GARDEN, facing 270: the robot finishes its 90 deg turn here at normal speed,
     *  then drives straight in with the intake on. Dec 13: turning during a slow push crawled and timed out. */
    private static final double[] GARDEN_APPROACH = {GARDEN[0], 22.0, 270};
    private static final double[] SHOOT_B = {22.6, 124.2, 270};
    private static final double[] PARK = {14.0, 101.0, 270}; // Dec 13: x 11 -> 14 (off the side wall), y 108 -> 101 (7 in toward the audience)
    private static final double[] CONTROL_GARDEN_TO_SHOOT_B = {26.0, 68.0};
    private static final double[] CONTROL_SHOOT_A_TO_PARK = {24.0, 72.0}; // Shoot+Park, or pickup skipped
    /** PARK ONLY start: flush in the far corner of our side wall (back on the x = 0 wall, side on the y = 144
     *  far wall), facing 0 deg. 8.875 = half of the 17.75 in robot. */
    private static final double[] CORNER_START = {8.875, 144 - 8.875, 0};

    /** true = do the GARDEN pickup even without a ball sensor (trajectory.turt). */
    private static final boolean PICKUP_WITHOUT_SENSOR = true;

    // ---- Tunable ----
    private static final double SHOOT_MS = 3000;         // feeding time per volley
    /** Kick ONCE (the tuned TeleOp kick) for this long, then REPEAT kicks for the rest of the volley,
     *  so a stuck ball gets more running starts. 0 = REPEAT the whole volley. */
    private static final double ONCE_MS = 2000;
    private static final double SHOOT_RETRY_MS = 1000;   // extra feeding if a sensor still sees balls
    private static final double READY_WAIT_MS = 1000;    // max wait for flywheel READY before feeding anyway
    /** Wait at least this long at a shot spot before the stopper opens (robot settles, balls are staged). */
    private static final double MIN_SETTLE_BEFORE_SHOOT_MS = 300;
    private static final double GARDEN_SETTLE_MS = 3000; // intake keeps running at the GARDEN (.turt wait)
    private static final double PATH_TIMEOUT_MS = 5000;  // any path taking longer is ended
    private static final double TURRET_HOME_MS = 1500;
    /** Turn in place at SHOOT_A before the GARDEN (Dec 13: turning while driving there was janky). */
    private static final double TURN_TOLERANCE_DEG = 3.0;
    private static final double TURN_TIMEOUT_MS = 1500;
    private static final double TURRET_HOME_TOLERANCE = 2.0; // degrees
    private static final double SAFETY_END_S = 27.0;     // from here on: stop shooting, home the turret

    // ---- Same values as the TeleOps ----
    private static final double TICKS_PER_TURRET_REV = 4.0 * 536.7;
    private static final double READY_TOLERANCE = 30;
    private static final double RED_CELL_X = 59.0, BLUE_CELL_X = 85.0;
    private static final double NEAR_CELL_Y = 56.0, FAR_CELL_Y = 90.0;

    private enum State {
        TO_SHOOT_A, SHOOT_A, TURN_AT_SHOOT_A, TO_GARDEN_APPROACH, GARDEN_PUSH, GARDEN_SETTLE, TO_SHOOT_B, SHOOT_B,
        TO_PARK, TURRET_HOME, DONE
    }

    private Follower follower;
    private final OuttakeSetup outtake = new OuttakeSetup();
    private final IntakeSetup intake = new IntakeSetup();
    private final TurretMechanismAdvanced turret = new TurretMechanismAdvanced();
    private final Stopper stopper = new Stopper();
    private final ShotFeeder shotFeeder = new ShotFeeder(stopper);

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double maxLoopMs = 0;
    private State state = State.TO_SHOOT_A;
    private boolean feeding = false;
    private boolean retried = false;
    private boolean pickupDone = false;

    protected abstract Alliance alliance();

    /** true = start in the corner (CORNER_START) and only drive to PARK: no shooting, flywheel, intake or turret. */
    protected boolean parkOnly() {
        return false;
    }

    /** true = shoot the 4 pre-loads, then PARK (no GARDEN pickup, no SHOOT_B). */
    protected boolean shootThenParkOnly() {
        return false;
    }

    // ---- Ball sensor hooks (no sensor yet) ----

    /** TODO: return true only when a sensor confirms 0 balls are held. False = GARDEN pickup is skipped. */
    protected boolean isEmpty() {
        return false;
    }

    /** TODO: balls held, from a sensor. -1 = unknown. */
    protected int ballCount() {
        return -1;
    }

    // ---- OpMode ----

    @Override
    public void init() {
        // Read each hub's motor encoders in one bulk command per loop: shorter loop = smoother path following
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hardwareMap);
        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap); // resets the turret encoder: turret must point straight ahead now
        stopper.init(hardwareMap); // no motion at INIT
        follower.setPose(pose(startPose()));
        telemetry.addData("Alliance", "%s%s", alliance(), parkOnly() ? " PARK ONLY" : "");
        if (alliance() == Alliance.BLUE) {
            telemetry.addLine("BLUE TRANSFORM NOT VERIFIED (" + (BLUE_USES_ROTATION ? "rotation" : "mirror") + ")");
        }
        telemetry.addData("Start", "x %.1f  y %.1f  heading %.0f",
                pose(startPose()).x(), pose(startPose()).y(), Math.toDegrees(pose(startPose()).heading()));
        telemetry.addLine(parkOnly()
                ? "Flush in the far corner: back on the side wall, side on the far wall, facing the field."
                : "Back flush on the side wall, turret straight ahead, 4 POLLEN loaded.");
    }

    @Override
    public void start() {
        autoTimer.reset();
        turret.start();
        stopper.close();
        shotFeeder.reset();
        follower.setPose(pose(startPose()));
        feeding = false;
        retried = false;
        pickupDone = false;
        maxLoopMs = 0;
        loopTimer.reset();
        if (parkOnly()) { // straight to PARK, keeping the start heading (no turning)
            goTo(State.TO_PARK);
            follower.follow(Paths.line(pose(CORNER_START), pose(PARK)).constant(pose(CORNER_START).heading()));
            return;
        }
        goTo(State.TO_SHOOT_A);
        if (TURN_ON_FIRST_PATH) { // turns from the start heading to 270 deg while driving (90 deg right turn)
            follower.follow(Paths.line(pose(START), pose(SHOOT_A)).linear(pose(START), pose(SHOOT_A)));
        } else {                  // no turn: keeps the start heading; the next path does the turn
            follower.follow(Paths.line(pose(START), pose(SHOOT_A)).constant(pose(START).heading()));
        }
    }

    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        if (state != State.TO_SHOOT_A || stateTimer.milliseconds() > 200) maxLoopMs = Math.max(maxLoopMs, loopMs);
        follower.update();
        Pose pose = follower.pose();

        // ---- Aim at our HIVE and set the flywheel from the distance (same as TeleOp) ----
        double cellX = alliance() == Alliance.RED ? RED_CELL_X : BLUE_CELL_X;
        double cellY = pose.y() <= 72 ? NEAR_CELL_Y : FAR_CELL_Y;
        double distance = Math.hypot(cellX - pose.x(), cellY - pose.y());
        double localTurretAngle = TurretMechanismAdvanced.turret.getCurrentPosition() * 360 / TICKS_PER_TURRET_REV;
        double globalTurretAngle = Math.toDegrees(pose.heading()) + localTurretAngle;
        double aimError = wrapDegrees(Math.toDegrees(Math.atan2(cellY - pose.y(), cellX - pose.x())) - globalTurretAngle);

        boolean flywheelOn = !parkOnly() && state != State.TURRET_HOME && state != State.DONE;
        double targetSpeed = OuttakeSetup.speedForDistance(distance);
        outtake.setOuttakeVelocity(flywheelOn ? targetSpeed : 0);
        double actualSpeed = outtake.getOuttakeVelocity();
        boolean ready = flywheelOn && Math.abs(actualSpeed - targetSpeed) <= READY_TOLERANCE;

        // Safety: near the end of AUTO stop shooting and bring the turret home
        if (autoTimer.seconds() >= SAFETY_END_S && state != State.TURRET_HOME && state != State.DONE) {
            feeding = false;
            goTo(State.TURRET_HOME);
        }

        boolean shootHeld = false;
        boolean intakeOn = false;
        boolean pathDone = !follower.isBusy() || stateTimer.milliseconds() >= PATH_TIMEOUT_MS;

        switch (state) {
            case TO_SHOOT_A:
                // Same as TeleOp: run the intake so the pre-loads are pulled tight against the stopper.
                intakeOn = true;
                if (pathDone) goTo(State.SHOOT_A);
                break;

            case SHOOT_A:
            case SHOOT_B:
                shootHeld = updateVolley(ready);
                intakeOn = true; // staging while waiting, like TeleOp (the kick sets its own power once feeding)
                if (!shootHeld && feeding) { // volley finished
                    feeding = false;
                    if (state == State.SHOOT_A && !shootThenParkOnly() && (PICKUP_WITHOUT_SENSOR || isEmpty()) && !pickupDone) {
                        goTo(State.TURN_AT_SHOOT_A); // turn in place to 270 deg first
                        follower.hold(pose(SHOOT_A));
                    } else if (state == State.SHOOT_A) {
                        goTo(State.TO_PARK); // Shoot+Park, or pickup skipped (G407)
                        follower.follow(turnTo(curve(SHOOT_A, CONTROL_SHOOT_A_TO_PARK, PARK), PARK));
                    } else {
                        goTo(State.TO_PARK);
                        follower.follow(line(SHOOT_B, PARK));
                    }
                }
                break;

            case TURN_AT_SHOOT_A: {
                double headingError = wrapDegrees(Math.toDegrees(pose.heading() - pose(SHOOT_A).heading()));
                if (Math.abs(headingError) <= TURN_TOLERANCE_DEG || stateTimer.milliseconds() >= TURN_TIMEOUT_MS) {
                    goTo(State.TO_GARDEN_APPROACH); // already facing 270: drive without turning
                    follower.follow(line(SHOOT_A, GARDEN_APPROACH));
                }
                break;
            }

            case TO_GARDEN_APPROACH:
                if (pathDone) {
                    goTo(State.GARDEN_PUSH); // straight in, intake on, no speed limit
                    follower.follow(line(GARDEN_APPROACH, GARDEN));
                }
                break;

            case GARDEN_PUSH:
                intakeOn = ballCount() < 4; // -1 (no sensor) = on
                if (pathDone) goTo(State.GARDEN_SETTLE);
                break;

            case GARDEN_SETTLE:
                intakeOn = ballCount() < 4;
                if (stateTimer.milliseconds() >= GARDEN_SETTLE_MS) {
                    pickupDone = true;
                    goTo(State.TO_SHOOT_B);
                    follower.follow(curve(GARDEN, CONTROL_GARDEN_TO_SHOOT_B, SHOOT_B));
                }
                break;

            case TO_SHOOT_B:
                intakeOn = true; // keep the GARDEN balls in (Dec 13: 2 fell out on the way)
                if (pathDone) goTo(State.SHOOT_B);
                break;

            case TO_PARK:
                if (pathDone) goTo(parkOnly() ? State.DONE : State.TURRET_HOME);
                break;

            case TURRET_HOME:
                aimError = -localTurretAngle; // turn back to the turret's zero so TeleOp starts correct
                if (Math.abs(localTurretAngle) <= TURRET_HOME_TOLERANCE
                        || stateTimer.milliseconds() >= TURRET_HOME_MS) {
                    goTo(State.DONE);
                }
                break;

            case DONE:
            default:
                break;
        }

        turret.update(state != State.DONE && !parkOnly(), aimError, localTurretAngle); // false = power 0
        if (state == State.DONE) TurretMechanismAdvanced.turret.setPower(0);
        double feedPower = shotFeeder.update(shootHeld, intakeOn ? 1.0 : 0.0);
        intake.setIntakePow(feedPower);

        telemetry.addData("Alliance", "%s%s%s", alliance(), shootThenParkOnly() ? " SHOOT+PARK" : "",
                alliance() == Alliance.BLUE ? " (BLUE TRANSFORM NOT VERIFIED)" : "");
        telemetry.addData("State", "%s | %.1f s", state, autoTimer.seconds());
        telemetry.addData("Loop", "%.0f ms (max %.0f ms)", loopMs, maxLoopMs);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Flywheel", "target %.0f | actual %.0f | %s | %.1f in to cell",
                targetSpeed, actualSpeed, ready ? "READY" : "not ready", distance);
        telemetry.addData("Kick", shotFeeder.summary());
        telemetry.addData("Balls", ballCount() < 0 ? "unknown (no sensor)" : String.valueOf(ballCount()));
    }

    @Override
    public void stop() {
        if (follower != null) {
            PoseStorage.currentPose = follower.pose(); // TeleOp starts from here
            follower.stop();
        }
        outtake.setOuttakeVelocity(0);
        intake.setIntakePow(0);
        stopper.stop();
        if (TurretMechanismAdvanced.turret != null) TurretMechanismAdvanced.turret.setPower(0);
    }

    // ---- Helpers ----

    /**
     * One volley: wait for READY (max READY_WAIT_MS), then feed SHOOT_MS (kick ONCE for ONCE_MS, then
     * REPEAT), plus SHOOT_RETRY_MS if a sensor still sees balls. Returns true while the trigger should be "held".
     */
    private boolean updateVolley(boolean ready) {
        if (!feeding) {
            if (stateTimer.milliseconds() >= MIN_SETTLE_BEFORE_SHOOT_MS
                    && (ready || stateTimer.milliseconds() >= READY_WAIT_MS)) {
                feeding = true;
                retried = false;
                feedTimer.reset();
                shotFeeder.setMode(ONCE_MS > 0 ? ShotFeeder.KickMode.ONCE : ShotFeeder.KickMode.REPEAT);
            }
            return feeding;
        }
        if (feedTimer.milliseconds() >= ONCE_MS) {
            shotFeeder.setMode(ShotFeeder.KickMode.REPEAT); // clean-up: back up and re-feed over and over
        }
        double limit = SHOOT_MS + (retried ? SHOOT_RETRY_MS : 0);
        if (feedTimer.milliseconds() < limit) return true;
        if (!retried && ballCount() > 0) {
            retried = true; // keep feeding a bit longer for a stuck ball
            return true;
        }
        return false;
    }

    private void goTo(State next) {
        state = next;
        stateTimer.reset();
    }

    private Path line(double[] from, double[] to) {
        return Paths.line(pose(from), pose(to)).constant(pose(to).heading());
    }

    /** Heading turns from wherever the robot faces now to the end pose's heading along the path. */
    private Path turnTo(Path path, double[] to) {
        return path.linear(follower.pose().heading(), pose(to).heading());
    }

    private Path curve(double[] from, double[] control, double[] to) {
        return Paths.curve(pose(from), controlPoint(control), pose(to))
                .constant(pose(to).heading());
    }

    /** Red control point {x, y} -> this alliance's control point. */
    private Pose controlPoint(double[] control) {
        Pose controlPose = pose(new double[]{control[0], control[1], 0});
        return new Pose(controlPose.x(), controlPose.y());
    }

    private double[] startPose() {
        return parkOnly() ? CORNER_START : START;
    }

    /** Red pose {x, y, heading_deg} -> this alliance's pose (heading in radians). */
    private Pose pose(double[] red) {
        double x = red[0], y = red[1], h = red[2];
        if (alliance() == Alliance.BLUE) {
            if (BLUE_USES_ROTATION) {
                x = 144 - x;
                y = 144 - y;
                h = h + 180;
            } else {
                x = 144 - x;
                h = 180 - h;
            }
        }
        h = ((h % 360) + 360) % 360;
        return new Pose(x, y, Math.toRadians(h));
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }
}
