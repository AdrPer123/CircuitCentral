package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.autos.BioBuzzAuto;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Motor Test: checks every motor the autonomous uses, one at a time.
 *
 * Names and drive directions match pedroPathing/Constants.java and autos/BioBuzzAuto.java.
 * Any motor missing from the Robot Controller configuration shows "NOT CONFIGURED".
 *
 * Controls (gamepad 1):
 *   D-pad up / down  pick a motor
 *   Left stick Y     run the picked motor (push up = positive power)
 *   A                all 4 drive wheels forward at 30% (every wheel should roll toward the INTAKE side)
 *   Y                launcher at its auto velocity (1800 ticks/sec)
 *   B                stop everything
 *   Bumpers          nudge the STOPPER servo -/+ 0.02 (find its open/closed positions,
 *                    then put them in BioBuzzAuto.STOPPER_CLOSED / STOPPER_OPEN)
 *   D-pad left/right stopper to the auto's CLOSED / OPEN position
 *
 * PUT THE ROBOT ON A BLOCK so the wheels are off the ground.
 * The turret is capped at 30% power and stops at +/-170 degrees from where it was at INIT,
 * so point it out the back of the robot (its auto home) before pressing INIT.
 */
@TeleOp(name = "Motor Test", group = "Test")
public class MotorTest extends LinearOpMode {

    // Same values as the autonomous.
    static final double LAUNCHER_VELOCITY    = 1800; // ticks/sec
    static final double TURRET_TICKS_PER_DEG = 4.0;
    static final double TURRET_LIMIT_DEG     = 170;
    static final double TURRET_MAX_POWER     = 0.3;
    static final double DRIVE_TEST_POWER     = 0.3;

    static final String[] NAMES = {
            Constants.LEFT_FRONT, Constants.LEFT_BACK, Constants.RIGHT_FRONT, Constants.RIGHT_BACK,
            BioBuzzAuto.INTAKE_LEFT_NAME, BioBuzzAuto.INTAKE_RIGHT_NAME,
            BioBuzzAuto.LAUNCHER_NAME, BioBuzzAuto.FEEDER_NAME, BioBuzzAuto.TURRET_NAME
    };
    // Same directions the auto and Pedro use.
    static final DcMotorSimple.Direction[] DIRECTIONS = {
            Constants.LEFT_FRONT_DIR, Constants.LEFT_BACK_DIR,
            Constants.RIGHT_FRONT_DIR, Constants.RIGHT_BACK_DIR,
            BioBuzzAuto.INTAKE_LEFT_DIR, BioBuzzAuto.INTAKE_RIGHT_DIR,
            BioBuzzAuto.LAUNCHER_DIR, BioBuzzAuto.FEEDER_DIR, BioBuzzAuto.TURRET_DIR
    };
    static final int DRIVE_COUNT = 4;
    static final int LAUNCHER = 6;
    static final int TURRET = 8;

    private final DcMotorEx[] motors = new DcMotorEx[NAMES.length];

    // Stopper servo: bumpers nudge it, D-pad left/right jump to the auto's CLOSED/OPEN positions.
    static final double STOPPER_STEP = 0.02;
    private Servo stopper;
    private double stopperPos = BioBuzzAuto.STOPPER_CLOSED;
    private boolean stopperMoved = false;   // don't move the servo until a button asks

    @Override
    public void runOpMode() {
        for (int i = 0; i < NAMES.length; i++) {
            motors[i] = hardwareMap.tryGet(DcMotorEx.class, NAMES[i]);
            if (motors[i] == null) continue;
            motors[i].setDirection(DIRECTIONS[i]);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motors[i].setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        stopper = hardwareMap.tryGet(Servo.class, BioBuzzAuto.STOPPER_NAME);

        int selected = 0;
        boolean prevUp = false, prevDown = false;
        boolean prevLB = false, prevRB = false;
        boolean launcherOn = false;

        while (opModeInInit()) {
            showTelemetry(selected, "INIT - robot on a block, turret pointing out the back");
        }

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (up && !prevUp)     { stopAll(); launcherOn = false; selected = (selected + NAMES.length - 1) % NAMES.length; }
            if (down && !prevDown) { stopAll(); launcherOn = false; selected = (selected + 1) % NAMES.length; }
            prevUp = up;
            prevDown = down;

            // Stopper: bumpers nudge, D-pad left = auto CLOSED, D-pad right = auto OPEN.
            if (gamepad1.left_bumper && !prevLB)  { stopperPos -= STOPPER_STEP; stopperMoved = true; }
            if (gamepad1.right_bumper && !prevRB) { stopperPos += STOPPER_STEP; stopperMoved = true; }
            if (gamepad1.dpad_left)  { stopperPos = BioBuzzAuto.STOPPER_CLOSED; stopperMoved = true; }
            if (gamepad1.dpad_right) { stopperPos = BioBuzzAuto.STOPPER_OPEN;   stopperMoved = true; }
            prevLB = gamepad1.left_bumper;
            prevRB = gamepad1.right_bumper;
            stopperPos = Math.max(0, Math.min(1, stopperPos));
            if (stopper != null && stopperMoved) stopper.setPosition(stopperPos);

            String mode;
            if (gamepad1.b) {
                stopAll();
                launcherOn = false;
                mode = "STOPPED";
            } else if (gamepad1.a) {
                for (int i = 0; i < DRIVE_COUNT; i++) setPower(i, DRIVE_TEST_POWER);
                mode = "All drive wheels forward " + (int) (DRIVE_TEST_POWER * 100) + "%";
            } else {
                for (int i = 0; i < DRIVE_COUNT; i++) if (i != selected) setPower(i, 0);
                if (gamepad1.y) launcherOn = true;

                double stick = -gamepad1.left_stick_y; // up = positive
                if (Math.abs(stick) < 0.05) stick = 0;

                if (selected == TURRET) {
                    setPower(TURRET, turretSafePower(stick));
                } else if (selected != LAUNCHER || !launcherOn) {
                    setPower(selected, stick);
                }
                if (launcherOn && motors[LAUNCHER] != null) {
                    motors[LAUNCHER].setVelocity(LAUNCHER_VELOCITY);
                }
                mode = launcherOn ? "Launcher at " + (int) LAUNCHER_VELOCITY + " ticks/sec (B to stop)"
                                  : "Left stick runs " + NAMES[selected];
            }
            showTelemetry(selected, mode);
        }
        stopAll();
    }

    /** Scales turret power and refuses to drive past the +/-170 degree cable limit. */
    private double turretSafePower(double stick) {
        DcMotorEx t = motors[TURRET];
        if (t == null) return 0;
        double deg = t.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        if (deg >= TURRET_LIMIT_DEG && stick > 0) return 0;
        if (deg <= -TURRET_LIMIT_DEG && stick < 0) return 0;
        return stick * TURRET_MAX_POWER;
    }

    private void setPower(int i, double power) {
        if (motors[i] != null) motors[i].setPower(power);
    }

    private void stopAll() {
        for (DcMotorEx m : motors) if (m != null) m.setPower(0);
    }

    private void showTelemetry(int selected, String mode) {
        telemetry.addLine("D-pad: pick | Stick: run | A: drive fwd | Y: launcher | B: stop");
        telemetry.addLine("Stopper: bumpers nudge | D-pad left = CLOSED | D-pad right = OPEN");
        telemetry.addLine(mode);
        telemetry.addLine(stopper == null
                ? "stopper: NOT CONFIGURED"
                : String.format("stopper: %.2f %s  (auto uses closed %.2f / open %.2f)",
                        stopperPos, stopperMoved ? "" : "(not moved yet)",
                        BioBuzzAuto.STOPPER_CLOSED, BioBuzzAuto.STOPPER_OPEN));
        telemetry.addLine();
        for (int i = 0; i < NAMES.length; i++) {
            String marker = (i == selected) ? ">> " : "   ";
            DcMotorEx m = motors[i];
            if (m == null) {
                telemetry.addLine(marker + NAMES[i] + ": NOT CONFIGURED");
                continue;
            }
            String extra = (i == TURRET)
                    ? String.format(" | %.0f deg", m.getCurrentPosition() / TURRET_TICKS_PER_DEG)
                    : "";
            telemetry.addLine(String.format("%s%s (port %d): pwr %.2f | pos %d | vel %.0f%s",
                    marker, NAMES[i], m.getPortNumber(), m.getPower(),
                    m.getCurrentPosition(), m.getVelocity(), extra));
        }
        telemetry.update();
    }
}
