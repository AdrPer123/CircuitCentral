package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Drivetrain test (TeleOp list -> "Drivetrain Test").
 *
 * Uses the SAME motor names and directions as pedroPathing/Constants.java.
 * If you change them there, change them here too.
 *
 * Gamepad 1:
 *   Left stick      drive forward/back + strafe left/right
 *   Right stick X   turn
 *   Right bumper    hold for SLOW mode (30% speed)
 *
 *   One wheel at a time (hold the button; robot should be up on a block):
 *     Y = leftFront   B = rightFront   X = leftRear   A = rightRear
 *   Each wheel should spin FORWARD (top of the wheel rolling toward the front of the robot)
 *   and its encoder should count UP. If not, flip that motor's direction in Constants.java.
 *
 *   Back button     reset all encoders to 0
 *
 * What a correct drivetrain does:
 *   Stick forward -> robot drives straight forward, all 4 encoders count UP.
 *   Stick right   -> robot strafes right without turning.
 *   Right stick right -> robot turns clockwise in place.
 */
@TeleOp(name = "Drivetrain Test", group = "Test")
public class DrivetrainTest extends OpMode {

    // ---- Must match pedroPathing/Constants.java ----------------------------
    static final String LF_NAME = Constants.LEFT_FRONT;
    static final String LR_NAME = Constants.LEFT_BACK;
    static final String RF_NAME = Constants.RIGHT_FRONT;
    static final String RR_NAME = Constants.RIGHT_BACK;
    static final DcMotorSimple.Direction LF_DIR = Constants.LEFT_FRONT_DIR;
    static final DcMotorSimple.Direction LR_DIR = Constants.LEFT_BACK_DIR;
    static final DcMotorSimple.Direction RF_DIR = Constants.RIGHT_FRONT_DIR;
    static final DcMotorSimple.Direction RR_DIR = Constants.RIGHT_BACK_DIR;
    // ------------------------------------------------------------------------

    static final double SINGLE_WHEEL_POWER = 0.3; // power used when testing one wheel
    static final double SLOW_MODE_SCALE    = 0.3;

    private DcMotorEx leftFront, leftRear, rightFront, rightRear;

    /** Runs once at INIT: find the 4 drive motors and set them up like Pedro does. */
    @Override
    public void init() {
        leftFront  = setUp(LF_NAME, LF_DIR);
        leftRear   = setUp(LR_NAME, LR_DIR);
        rightFront = setUp(RF_NAME, RF_DIR);
        rightRear  = setUp(RR_NAME, RR_DIR);

        telemetry.addLine("Drivetrain Test ready.");
        telemetry.addLine("Missing motors are listed below as NOT FOUND.");
        telemetry.addData(LF_NAME, leftFront  == null ? "NOT FOUND" : "ok");
        telemetry.addData(LR_NAME, leftRear   == null ? "NOT FOUND" : "ok");
        telemetry.addData(RF_NAME, rightFront == null ? "NOT FOUND" : "ok");
        telemetry.addData(RR_NAME, rightRear  == null ? "NOT FOUND" : "ok");
        telemetry.update();
    }

    /** Finds one motor by name, sets its direction, brakes when stopped, resets its encoder. */
    private DcMotorEx setUp(String name, DcMotorSimple.Direction dir) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(dir);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** Runs over and over after START. */
    @Override
    public void loop() {
        if (gamepad1.back) resetEncoders();

        double lf, lr, rf, rr;
        String mode;

        if (gamepad1.y || gamepad1.b || gamepad1.x || gamepad1.a) {
            // ---- Single-wheel test: only the wheel for the held button spins ----
            lf = gamepad1.y ? SINGLE_WHEEL_POWER : 0;
            rf = gamepad1.b ? SINGLE_WHEEL_POWER : 0;
            lr = gamepad1.x ? SINGLE_WHEEL_POWER : 0;
            rr = gamepad1.a ? SINGLE_WHEEL_POWER : 0;
            mode = "SINGLE WHEEL";
        } else {
            // ---- Normal mecanum drive (robot-centric) ----
            double forward = -gamepad1.left_stick_y;     // stick up = forward
            double strafe  =  gamepad1.left_stick_x * 1.1; // 1.1 makes up for strafing friction
            double turn    =  gamepad1.right_stick_x;

            lf = forward + strafe + turn;
            lr = forward - strafe + turn;
            rf = forward - strafe - turn;
            rr = forward + strafe - turn;

            // Scale down so no wheel goes over full power (keeps the robot driving straight).
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lr)),
                                                Math.max(Math.abs(rf), Math.abs(rr))));
            double scale = gamepad1.right_bumper ? SLOW_MODE_SCALE : 1.0;
            lf = lf / max * scale;
            lr = lr / max * scale;
            rf = rf / max * scale;
            rr = rr / max * scale;
            mode = gamepad1.right_bumper ? "DRIVE (slow)" : "DRIVE";
        }

        setPower(leftFront, lf);
        setPower(leftRear, lr);
        setPower(rightFront, rf);
        setPower(rightRear, rr);

        // ---- Telemetry: power sent and encoder count for every wheel ----
        telemetry.addData("Mode", mode);
        telemetry.addLine("Wheel        power   encoder");
        show(LF_NAME, leftFront, lf);
        show(LR_NAME, leftRear, lr);
        show(RF_NAME, rightFront, rf);
        show(RR_NAME, rightRear, rr);
        telemetry.addLine();
        telemetry.addLine("Y=LF  B=RF  X=LR  A=RR (one wheel) | RB = slow | BACK = zero encoders");
        telemetry.update();
    }

    private void setPower(DcMotorEx m, double power) {
        if (m != null) m.setPower(power);
    }

    private void show(String name, DcMotorEx m, double power) {
        if (m == null) {
            telemetry.addData(name, "NOT FOUND");
        } else {
            telemetry.addData(name, "%5.2f   %7d", power, m.getCurrentPosition());
        }
    }

    private void resetEncoders() {
        for (DcMotorEx m : new DcMotorEx[]{leftFront, leftRear, rightFront, rightRear}) {
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Runs when you press STOP: make sure every wheel stops. */
    @Override
    public void stop() {
        setPower(leftFront, 0);
        setPower(leftRear, 0);
        setPower(rightFront, 0);
        setPower(rightRear, 0);
    }
}
