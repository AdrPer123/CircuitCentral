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
                Controller primaryTranslationalForward = Controller.proportional(0.9575283318104371);
                Controller secondaryTranslationalForward = Controller.proportional(0.3537811329757133);
                Controller primaryTranslationalLateral = Controller.proportional(0.9591048933015291);
                Controller secondaryTranslationalLateral = Controller.proportional(0.35436363032017276);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014955449492127069));
                c.brake.set(Controller.proportionalFeedforward(0.012712132068308008));

                c.headingFeedback.set(Controller.proportional(8.229529279966162));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0645236059447974, 0.013106728091554646));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10105925740062796, 0.10639527194234956));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015245242894914946, 6.598131953623816E-4));

                c.maxAchievableForwardVelocity.set(61.676527642115296);
                c.maxAchievableStrafeVelocity.set(51.50988961532572);
                c.naturalForwardDeceleration.set(60.47809406091584);
                c.naturalStrafeDeceleration.set(78.5011992844439);
            });
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}