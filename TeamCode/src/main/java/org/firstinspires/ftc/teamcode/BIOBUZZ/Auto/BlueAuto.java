package org.firstinspires.ftc.teamcode.BIOBUZZ.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Competition AUTO, BLUE alliance. All the code is in AllianceAutoBase.
 * Blue poses are the red ones transformed (AllianceAutoBase.BLUE_USES_ROTATION). NOT VERIFIED.
 */
@Autonomous(name = "Blue Auto", group = "Competition", preselectTeleOp = "Blue TeleOp")
public class BlueAuto extends AllianceAutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
