package org.firstinspires.ftc.teamcode.BIOBUZZ.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Competition AUTO, RED alliance. All the code is in AllianceAutoBase. */
@Autonomous(name = "Red Auto", group = "Competition", preselectTeleOp = "Red TeleOp")
public class RedAuto extends AllianceAutoBase {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
