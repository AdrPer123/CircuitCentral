package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

// Robot pose (x, y, heading) from the GoBilda Pinpoint. This is the source of truth for coordinates.
public class Localization {
    private GoBildaPinpointDriver pinpoint;

    // TODO: measure on the robot. X = how far sideways (left +) the forward pod is from the
    // tracking center, Y = how far forward (+) the strafe pod is from the tracking center.
    private static final double X_POD_OFFSET_MM = 0.0;
    private static final double Y_POD_OFFSET_MM = 0.0;

    public void init(HardwareMap hwMap) {
        pinpoint = hwMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        // TODO: confirm pod type and directions (X should increase driving forward, Y driving left).
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                                      GoBildaPinpointDriver.EncoderDirection.FORWARD);

        // Robot must be stationary while this runs (~0.25s calibration).
        pinpoint.resetPosAndIMU();
    }

    // Call once every loop before reading the pose.
    public void update() {
        pinpoint.update();
    }

    public Pose2D getPose() {
        return pinpoint.getPosition();
    }

    public double getHeading(AngleUnit unit) {
        return pinpoint.getPosition().getHeading(unit);
    }

    public void setPose(Pose2D pose) {
        pinpoint.setPosition(pose);
    }

    public GoBildaPinpointDriver.DeviceStatus getStatus() {
        return pinpoint.getDeviceStatus();
    }
}
