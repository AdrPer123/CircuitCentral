package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * RED alliance autonomous.
 *
 * This file is short on purpose: ALL the real autonomous code lives in BioBuzzAuto.java.
 * This class only does two things:
 *   1. The @Autonomous line puts "BioBuzz RED Auto" in the Driver Station's autonomous list.
 *   2. isBlue() returns false, so BioBuzzAuto uses the route exactly as written (it's written for RED).
 *
 * To change what the autonomous does, edit BioBuzzAuto.java (it updates Red and Blue together).
 */
@Autonomous(name = "BioBuzz RED Auto", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzRedAuto extends BioBuzzAuto {

    /** We are on the RED alliance, so use the positions as written (no mirroring). */
    @Override
    protected boolean isBlue() { return false; }
}
