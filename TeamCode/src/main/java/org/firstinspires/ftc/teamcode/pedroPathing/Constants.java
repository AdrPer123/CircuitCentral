package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing setup for the robot. Every auto calls Constants.createFollower(hardwareMap).
 *
 * Hardware names, motor directions, Pinpoint setup and the measured speeds below come from
 * Daryn's tuned Constants (DarynCode branch, BIOBUZZ/pedro/Constants.java). That file is for
 * Pedro Pathing 3; this project uses Pedro 2.1, so the PIDF values could not be copied over.
 * Run the Tuning OpModes (TeleOp list -> "Tuning") and paste the PIDF results here.
 * Guide: https://pedropathing.com
 */
public class Constants {
    // Hardware names (must match the Robot Controller configuration). Used by the test OpModes too.
    public static final String LEFT_FRONT  = "left_front_motor";
    public static final String LEFT_BACK   = "left_back_motor";
    public static final String RIGHT_FRONT = "right_front_motor";
    public static final String RIGHT_BACK  = "right_back_motor";
    public static final String PINPOINT    = "pinpoint";

    // Motor directions (from Daryn's Constants: right side reversed).
    public static final DcMotorSimple.Direction LEFT_FRONT_DIR  = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction LEFT_BACK_DIR   = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction RIGHT_FRONT_DIR = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RIGHT_BACK_DIR  = DcMotorSimple.Direction.REVERSE;

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(15) // TODO: weigh the robot, in KG (lbs / 2.205)
            // Daryn's measured natural deceleration (in/s^2), as Pedro 2 zero-power acceleration (negative).
            .forwardZeroPowerAcceleration(-36.71709912756327)
            .lateralZeroPowerAcceleration(-66.31635567599885)
            // TODO: Tuning -> Manual -> Translational / Heading / Drive tuner (adjust live in Panels, then copy here)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.1, 0, 0, 0))
            .headingPIDFCoefficients(new PIDFCoefficients(1, 0, 0, 0))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.025, 0, 0.00001, 0.6, 0))
            // TODO: Tuning -> Manual -> Centripetal tuner (raise if it swings wide on curves)
            .centripetalScaling(0.0005);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            // Daryn's measured top speeds (in/s).
            .xVelocity(74.45960435346997)
            .yVelocity(38.54649436665094)
            .leftFrontMotorName(LEFT_FRONT)
            .leftRearMotorName(LEFT_BACK)
            .rightFrontMotorName(RIGHT_FRONT)
            .rightRearMotorName(RIGHT_BACK)
            .leftFrontMotorDirection(LEFT_FRONT_DIR)
            .leftRearMotorDirection(LEFT_BACK_DIR)
            .rightFrontMotorDirection(RIGHT_FRONT_DIR)
            .rightRearMotorDirection(RIGHT_BACK_DIR);

    // goBILDA Pinpoint with swingarm pods (Daryn's values; Pedro 3 xPodOffset = forwardPodY,
    // yPodOffset = strafePodX — both versions pass them straight to Pinpoint setOffsets()).
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .hardwareMapName(PINPOINT)
            .distanceUnit(DistanceUnit.INCH)
            .forwardPodY(-0.040393701)
            .strafePodX(-5.59055)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
