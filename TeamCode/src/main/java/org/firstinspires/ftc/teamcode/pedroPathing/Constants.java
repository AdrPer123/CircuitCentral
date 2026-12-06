package org.firstinspires.ftc.teamcode.pedroPathing;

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
 * Values copied from the team's tuned Constants (DarynCode branch, DECODE_Archive/pedroPathing).
 * Re-run the Tuning OpModes if the drivetrain changes.
 */
public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(10.68)
            // Daryn's tuned naturalForward / naturalStrafeDeceleration (Pedro 3) are 60.48 / 78.50.
            .forwardZeroPowerAcceleration(-60.48)
            // Both must be NEGATIVE (the robot slows down when coasting).
            .lateralZeroPowerAcceleration(-78.50)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.04,0, 0.001, 0.002 ))
            ;

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("right_front_motor")
            .rightRearMotorName("right_back_motor")
            .leftRearMotorName("left_back_motor")
            .leftFrontMotorName("left_front_motor")
            // Directions and Pinpoint settings below match this season's robot
            // (DarynCode branch: BIOBUZZ/Teleop/MecanumDrive.java and BIOBUZZ/pedro/Constants.java).
            .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            // From Daryn's tuned maxAchievableForward/StrafeVelocity.
            .xVelocity(61.68)
            .yVelocity(51.51);
    public static PinpointConstants localizerConstants = new PinpointConstants()
            // Daryn's xPodOffset / yPodOffset. Pedro passes these straight to the Pinpoint's setOffsets().
            .forwardPodY(-0.0404)
            .strafePodX(-5.5906)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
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
