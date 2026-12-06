package org.firstinspires.ftc.teamcode.BIOBUZZ.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance version of the BIOBUZZ auto. The route lives in BioBuzzAuto. */
@Autonomous(name = "BioBuzz RED Auto", group = "BioBuzz")
public class BioBuzzRedAuto extends BioBuzzAuto {
    @Override
    protected boolean isBlue() { return false; }
}
