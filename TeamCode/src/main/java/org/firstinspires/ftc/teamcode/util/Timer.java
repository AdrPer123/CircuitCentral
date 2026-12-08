package org.firstinspires.ftc.teamcode.util;

/**
 * Same methods as Pedro Pathing 2's com.pedropathing.util.Timer, which Pedro 3 removed.
 * Lets the OpModes keep using resetTimer() / getElapsedTime() / getElapsedTimeSeconds().
 */
public class Timer {
    private long startNanos = System.nanoTime();

    public void resetTimer() { startNanos = System.nanoTime(); }

    /** Milliseconds since the last reset. */
    public double getElapsedTime() { return (System.nanoTime() - startNanos) / 1e6; }

    public double getElapsedTimeSeconds() { return (System.nanoTime() - startNanos) / 1e9; }
}
