package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.autos.BioBuzzAuto;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.shooting.LaunchCalculator;
import org.firstinspires.ftc.teamcode.shooting.LimelightAim;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * BIOBUZZ TeleOp with auto-aim.
 *
 * The robot always knows where it is on the field (Pedro Pathing odometry), so:
 *   - the turret keeps pointing at the HIVE while you drive, and
 *   - the launcher speed is set from how far away the HIVE is (table in LaunchCalculator).
 * The driver just drives and holds the trigger to shoot. POLLEN is only fed while the
 * launcher is at the right speed.
 *
 * Position at start:
 *   - Run right after the auto: it carries on from where the auto ended. Don't touch the robot in between.
 *   - Otherwise: place the robot at the auto START spot (centered on your alliance wall,
 *     intake facing the wall, turret pointing at the HIVE) before INIT.
 *   - Position drifted? Drive back to the START spot and press BACK to reset it.
 *
 * Controls (gamepad1):
 *   Left stick       drive (field-centric: up = away from your alliance wall)
 *   Right stick X    turn
 *   Right bumper     slow mode (hold)
 *   Right trigger    SHOOT (hold)
 *   Left trigger     intake in (hold)
 *   Left bumper      intake out (hold)
 *   Y                launcher on/off
 *   X                turret auto-aim on/off (off = turret goes back to its INIT direction)
 *   D-pad up/down    launcher speed trim +/- (use this to find numbers for the speed table)
 *   D-pad left       reset speed trim to 0
 *   BACK             reset position to the START spot
 * During INIT: X = Blue, B = Red (defaults to the alliance of the last auto).
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends OpMode {

    // ---- Tune these ---------------------------------------------------------
    static final double SLOW_MODE_SCALE = 0.4;  // drive speed while holding right bumper
    static final double TRIM_STEP       = 25;   // ticks/sec per D-pad press
    static final boolean FIELD_CENTRIC  = true; // false = robot-centric driving
    // ------------------------------------------------------------------------

    private Follower follower;
    private DcMotorEx intakeLeft, intakeRight, launcher, feeder, turret;
    private Servo stopper;
    private final LimelightAim vision = new LimelightAim(); // HIVE AprilTag: corrects aim + distance
    private boolean shooting = false; // trigger held, launcher at speed, turret on target

    private boolean isBlue;
    private double aimX, aimY;
    private boolean launcherOn = true;
    private boolean autoAim = true;
    private double trim = 0;
    private double launcherTarget = 0;

    // Previous button states, so a press only counts once.
    private boolean prevY, prevX, prevUp, prevDown, prevLeft, prevBack;

    // ---- Setup -------------------------------------------------------------

    @Override
    public void init() {
        intakeLeft  = hardwareMap.tryGet(DcMotorEx.class, BioBuzzAuto.INTAKE_LEFT_NAME);
        intakeRight = hardwareMap.tryGet(DcMotorEx.class, BioBuzzAuto.INTAKE_RIGHT_NAME);
        launcher    = hardwareMap.tryGet(DcMotorEx.class, BioBuzzAuto.LAUNCHER_NAME);
        feeder      = hardwareMap.tryGet(DcMotorEx.class, BioBuzzAuto.FEEDER_NAME);
        turret      = hardwareMap.tryGet(DcMotorEx.class, BioBuzzAuto.TURRET_NAME);
        stopper     = hardwareMap.tryGet(Servo.class, BioBuzzAuto.STOPPER_NAME);
        if (stopper != null) stopper.setPosition(BioBuzzAuto.STOPPER_CLOSED);

        if (intakeLeft != null)  intakeLeft.setDirection(BioBuzzAuto.INTAKE_LEFT_DIR);
        if (intakeRight != null) intakeRight.setDirection(BioBuzzAuto.INTAKE_RIGHT_DIR);
        if (feeder != null) feeder.setDirection(BioBuzzAuto.FEEDER_DIR);
        if (launcher != null) {
            launcher.setDirection(BioBuzzAuto.LAUNCHER_DIR);
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (turret != null) {
            turret.setDirection(BioBuzzAuto.TURRET_DIR);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // After an auto the turret encoder still counts from the auto's INIT, so keep it.
            // With no auto, the turret must be pointing at the HIVE now: that becomes 0.
            if (PoseStorage.pose == null) {
                turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            }
            turret.setTargetPosition(turret.getCurrentPosition());
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        vision.init(hardwareMap);
        isBlue = PoseStorage.isBlue;
        follower = Constants.createFollower(hardwareMap);
    }

    /** Pick the alliance while waiting for START. */
    @Override
    public void init_loop() {
        if (gamepad1.x) isBlue = true;
        if (gamepad1.b) isBlue = false;
        telemetry.addData("Alliance", "%s   (X = Blue, B = Red)", isBlue ? "BLUE" : "RED");
        telemetry.addLine(PoseStorage.pose != null
                ? "Continuing from where the auto ended."
                : "No auto pose: robot must be at the START spot, turret pointing at the HIVE.");
        telemetry.update();
    }

    @Override
    public void start() {
        aimX = isBlue ? 144 - BioBuzzAuto.AIM_X : BioBuzzAuto.AIM_X;
        aimY = isBlue ? 144 - BioBuzzAuto.AIM_Y : BioBuzzAuto.AIM_Y;

        // Only trust the stored pose if it's from the same alliance we just picked.
        boolean useAutoPose = PoseStorage.pose != null && PoseStorage.isBlue == isBlue;
        follower.setStartingPose(useAutoPose ? PoseStorage.pose : startPose());
        follower.startTeleopDrive(true);
        vision.start();
    }

    /** The auto's START spot, mirrored for Blue. */
    private Pose startPose() {
        double heading = Math.toRadians(BioBuzzAuto.CHASSIS_DEG);
        if (isBlue) {
            return new Pose(144 - BioBuzzAuto.START_X, 144 - BioBuzzAuto.START_Y, heading + Math.PI);
        }
        return new Pose(BioBuzzAuto.START_X, BioBuzzAuto.START_Y, heading);
    }

    // ---- Every loop --------------------------------------------------------

    @Override
    public void loop() {
        handleButtons();
        drive();
        follower.update();

        Pose pose = follower.getPose();
        PoseStorage.pose = pose;
        PoseStorage.isBlue = isBlue;

        vision.update();
        aimTurret(pose);
        updateLauncherAndFeeder(pose);
        updateIntake();
        showTelemetry(pose);
    }

    private void handleButtons() {
        if (gamepad1.y && !prevY) launcherOn = !launcherOn;
        if (gamepad1.x && !prevX) autoAim = !autoAim;
        if (gamepad1.dpad_up && !prevUp) trim += TRIM_STEP;
        if (gamepad1.dpad_down && !prevDown) trim -= TRIM_STEP;
        if (gamepad1.dpad_left && !prevLeft) trim = 0;
        if (gamepad1.back && !prevBack) follower.setPose(startPose());

        prevY = gamepad1.y;
        prevX = gamepad1.x;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevLeft = gamepad1.dpad_left;
        prevBack = gamepad1.back;
    }

    private void drive() {
        double scale = gamepad1.right_bumper ? SLOW_MODE_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * scale;
        double strafe  = -gamepad1.left_stick_x * scale;
        double turn    = -gamepad1.right_stick_x * scale;

        if (FIELD_CENTRIC) {
            // Red drivers look toward +X, Blue drivers look toward -X.
            follower.setTeleOpDrive(forward, strafe, turn, false, isBlue ? Math.PI : 0);
        } else {
            follower.setTeleOpDrive(forward, strafe, turn, true);
        }
    }

    private void aimTurret(Pose pose) {
        if (turret == null) return;
        double deg = 0;
        if (autoAim) {
            double odometryDeg = LaunchCalculator.turretAngleDeg(pose, aimX, aimY,
                    BioBuzzAuto.TURRET_HOME_DEG, BioBuzzAuto.TURRET_LIMIT_DEG);
            // Camera corrects the odometry aim when it sees the HIVE tag.
            deg = vision.turretTargetDeg(odometryDeg,
                    turret.getCurrentPosition() / BioBuzzAuto.TURRET_TICKS_PER_DEG,
                    turret.getVelocity() / BioBuzzAuto.TURRET_TICKS_PER_DEG,
                    BioBuzzAuto.TURRET_LIMIT_DEG);
        }
        turret.setTargetPosition((int) Math.round(deg * BioBuzzAuto.TURRET_TICKS_PER_DEG));
        turret.setPower(BioBuzzAuto.TURRET_POWER);
    }

    private void updateLauncherAndFeeder(Pose pose) {
        launcherTarget = Math.max(0, Math.min(LaunchCalculator.MAX_VELOCITY,
                LaunchCalculator.velocityForDistance(shotDistance(pose)) + trim));
        if (launcher != null) launcher.setVelocity(launcherOn ? launcherTarget : 0);

        // With auto-aim on, also wait until the camera says the turret is on the HIVE.
        shooting = gamepad1.right_trigger > 0.5 && launcherOn && launcherReady()
                && (!autoAim || vision.aimed());
        if (stopper != null) {
            stopper.setPosition(shooting ? BioBuzzAuto.STOPPER_OPEN : BioBuzzAuto.STOPPER_CLOSED);
        }
        if (feeder != null) feeder.setPower(shooting ? 1 : 0);
        // No feeder: the intake pushes POLLEN into the launcher (see updateIntake).
    }

    /** Distance to the HIVE: measured by the Limelight when it sees the tag, else odometry. */
    private double shotDistance(Pose pose) {
        return vision.shotDistanceIn(LaunchCalculator.distance(pose, aimX, aimY));
    }

    private boolean launcherReady() {
        return launcher == null || LaunchCalculator.atSpeed(launcher.getVelocity(), launcherTarget);
    }

    private void updateIntake() {
        double power = 0;
        if (gamepad1.left_trigger > 0.3)        power = 1;
        else if (gamepad1.left_bumper)          power = -1;
        else if (feeder == null && shooting)    power = 1;  // intake doubles as the feeder
        setIntake(power);
    }

    private void setIntake(double power) {
        if (intakeLeft != null)  intakeLeft.setPower(power);
        if (intakeRight != null) intakeRight.setPower(power);
    }

    private void showTelemetry(Pose pose) {
        telemetry.addData("Alliance", isBlue ? "BLUE" : "RED");
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f°",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        telemetry.addData("Dist odo / cam (in)", "%.1f / %s", LaunchCalculator.distance(pose, aimX, aimY),
                vision.hasTarget() ? String.format("%.1f", vision.distanceIn()) : "no tag");
        telemetry.addData("Limelight", !vision.found() ? "NOT FOUND (odometry only)"
                : String.format("tag %d  tx %.1f  bias %.1f deg  %s", vision.tagId(), vision.txDeg(),
                        vision.aimBiasDeg(), vision.aimed() ? "AIMED" : "aiming..."));
        telemetry.addData("Launcher", launcherOn ? "ON" : "OFF");
        telemetry.addData("Launcher target / actual", "%.0f / %.0f",
                launcherTarget, launcher != null ? launcher.getVelocity() : 0.0);
        telemetry.addData("Speed trim", "%+.0f  (D-pad up/down)", trim);
        telemetry.addData("READY TO SHOOT", launcherOn && launcherReady());
        telemetry.addData("Turret auto-aim", autoAim ? "ON" : "OFF (X)");
        telemetry.update();
    }

    @Override
    public void stop() {
        setIntake(0);
        if (stopper != null) stopper.setPosition(BioBuzzAuto.STOPPER_CLOSED);
        if (feeder != null) feeder.setPower(0);
        if (launcher != null) launcher.setVelocity(0);
        if (turret != null) turret.setPower(0);
        vision.stop();
    }
}
