package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE alliance autonomous.
 *
 * This file is short on purpose: ALL the real autonomous code lives in BioBuzzAuto.java.
 * This class only does two things:
 *   1. The @Autonomous line puts "BioBuzz BLUE Auto" in the Driver Station's autonomous list.
 *   2. isBlue() returns true, which tells BioBuzzAuto to mirror the whole route to the blue side.
 *
 * To change what the autonomous does, edit BioBuzzAuto.java (it updates Red and Blue together).
 */
@Autonomous(name = "BioBuzz BLUE Auto", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzBlueAuto extends BioBuzzAuto {

    /** We are on the BLUE alliance, so flip every position to the blue side of the field. */
    @Override
    protected boolean isBlue() { return true; }
}
