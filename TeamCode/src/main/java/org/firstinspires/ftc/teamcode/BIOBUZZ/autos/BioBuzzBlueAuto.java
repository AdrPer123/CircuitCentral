package org.firstinspires.ftc.teamcode.BIOBUZZ.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance version of the BIOBUZZ auto: the RED route rotated 180 degrees around the field center. */
@Autonomous(name = "BioBuzz BLUE Auto", group = "BioBuzz")
public class BioBuzzBlueAuto extends BioBuzzAuto {
    @Override
    protected boolean isBlue() { return true; }
}
