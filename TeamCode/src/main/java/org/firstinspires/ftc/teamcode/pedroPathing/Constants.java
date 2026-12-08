package org.firstinspires.ftc.teamcode.BIOBUZZ.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

//~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555
public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("left_front_motor");
        c.frontRightName.set("right_front_motor");
        c.backLeftName.set("left_back_motor");
        c.backRightName.set("right_back_motor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-0.040393701);
        c.yPodOffset.set(-5.59055);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.37744626592912);
                Controller secondaryTranslationalForward = Controller.proportional(0.13945630971083597);
                Controller primaryTranslationalLateral = Controller.proportional(0.7055818117021833);
                Controller secondaryTranslationalLateral = Controller.proportional(0.26069362593071826);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012285984110482725));
                c.brake.set(Controller.proportionalFeedforward(0.010443086493910316));

                c.headingFeedback.set(Controller.proportional(6.924460249826696));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07477463949757844, 0.007177876965605116));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11361136739584467, 0.07506734488678454));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002044434644063948, 0.0017840613586112295));

                c.maxAchievableForwardVelocity.set(74.45960435346997);
                c.maxAchievableStrafeVelocity.set(38.54649436665094);
                c.naturalForwardDeceleration.set(36.71709912756327);
                c.naturalStrafeDeceleration.set(66.31635567599885);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}