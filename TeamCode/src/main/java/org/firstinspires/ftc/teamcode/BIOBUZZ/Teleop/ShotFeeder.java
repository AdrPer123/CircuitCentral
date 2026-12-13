package org.firstinspires.ftc.teamcode.BIOBUZZ.Teleop;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * Shot feeding with an optional "back-up kick".
 *
 * Problem: a POLLEN ball that stops against the closed stopper (or waits behind another ball) rolls
 * back under the last transfer shaft, where there is little compression. When we shoot, the wheels
 * slip and the ball spins in place. Only the transfer (intake motors) reverses; the flywheel never does.
 *
 * Kick modes:
 *   ONCE   - backward once when shoot is pressed, then forward until released.
 *   OFF    - the old behavior: stopper opens, the intake keeps its normal power.
 *   REPEAT - while shoot is held: BACKWARD for the back time, FORWARD at full power for the
 *            forward time, and repeat, so every ball gets its own running start (timing only, no sensor).
 *
 * Back and forward times are adjusted up/down by a selectable time step (like flywheel speed).
 * Non-blocking: call update() every loop; it uses an ElapsedTime, never sleep().
 * Owns no hardware, so it has no stop(); the OpMode stops the intake and stopper.
 */
public class ShotFeeder {

    public enum KickMode { ONCE, OFF, REPEAT }

    private static final KickMode DEFAULT_MODE = KickMode.ONCE; // Dec 12: ONCE works now (back 130 ms @ 0.6)
    private static final double DEFAULT_REVERSE_MS = 130;       // Dec 12: 130 ms works best on the robot
    private static final double MIN_REVERSE_MS = 10, MAX_REVERSE_MS = 1000;
    /** REPEAT only: long enough for one ball to reach the flywheel. */
    private static final double DEFAULT_FORWARD_MS = 450;       // guess, tune on the field
    private static final double MIN_FORWARD_MS = 50, MAX_FORWARD_MS = 2000;
    /** Time step choices (ms) for the +/- buttons. */
    private static final double[] TIME_STEPS = {25, 10, 50, 100};
    /** Backward power choices (shown positive, applied backward). Stronger = ball moves back further,
     *  but the back ball may spit out the intake. */
    private static final double[] REVERSE_POWER_OPTIONS = {0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 1.0};
    private static final int DEFAULT_POWER_INDEX = 3;          // 0.6 (Dec 12)
    /** Forward (feed) power choices for kick ONCE/REPEAT. Lower = balls reach the flywheel further
     *  apart, so it recovers speed between shots (Dec 12: later balls in a burst fell short at 1.0). */
    private static final double[] FEED_POWER_OPTIONS = {1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3};
    /** Second kick (ONCE only): after feeding this long, back up once more (same back time and power),
     *  then feed again, so the LAST ball, which has no ball behind it and slips, gets its own running
     *  start. Dec 12: a 1.0-power boost did not move a stalled last ball; the kick is what works.
     *  0 = off. */
    private static final double[] SECOND_KICK_OPTIONS = {200, 250, 300, 350, 400, 450, 500, 600, 0};
    private static final int DEFAULT_SECOND_KICK_INDEX = 4;    // 400 ms (Dec 12: 600 was too late)
    private static final int DEFAULT_FEED_INDEX = 2;           // 0.8 (Dec 12: the feed that works)

    private enum State { IDLE, REVERSE, FEED }

    private final Stopper stopper;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private State state = State.IDLE;
    private KickMode mode = DEFAULT_MODE;
    private double reverseMs = DEFAULT_REVERSE_MS;
    private double forwardMs = DEFAULT_FORWARD_MS;
    private int timeStepIndex = 0;
    private int powerIndex = DEFAULT_POWER_INDEX;
    private int feedPowerIndex = DEFAULT_FEED_INDEX;
    private int secondKickIndex = DEFAULT_SECOND_KICK_INDEX;
    private boolean secondKickDone = false;

    public ShotFeeder(Stopper stopper) {
        this.stopper = stopper;
    }

    /** Call in start(). Does not move anything. */
    public void reset() {
        state = State.IDLE;
        mode = DEFAULT_MODE;
        reverseMs = DEFAULT_REVERSE_MS;
        forwardMs = DEFAULT_FORWARD_MS;
        timeStepIndex = 0;
        powerIndex = DEFAULT_POWER_INDEX;
        feedPowerIndex = DEFAULT_FEED_INDEX;
        secondKickIndex = DEFAULT_SECOND_KICK_INDEX;
    }

    /** ONCE -> OFF -> REPEAT -> ONCE. */
    public void nextMode() {
        mode = KickMode.values()[(mode.ordinal() + 1) % KickMode.values().length];
    }

    /** Set the kick mode directly (AUTO switches ONCE -> REPEAT during a volley). Safe while shooting. */
    public void setMode(KickMode newMode) {
        mode = newMode;
    }

    public void nextTimeStep() {
        timeStepIndex = (timeStepIndex + 1) % TIME_STEPS.length;
    }

    public void nextReversePower() {
        powerIndex = (powerIndex + 1) % REVERSE_POWER_OPTIONS.length;
    }

    public void nextFeedPower() {
        feedPowerIndex = (feedPowerIndex + 1) % FEED_POWER_OPTIONS.length;
    }

    /** Second kick time: 400 -> 450 -> 500 -> 600 -> OFF -> 200 -> 250 -> 300 -> 350 -> 400 ms. */
    public void nextSecondKick() {
        secondKickIndex = (secondKickIndex + 1) % SECOND_KICK_OPTIONS.length;
    }

    /** direction +1 = longer, -1 = shorter, by the time step. */
    public void changeReverseMs(int direction) {
        reverseMs = clamp(reverseMs + direction * TIME_STEPS[timeStepIndex], MIN_REVERSE_MS, MAX_REVERSE_MS);
    }

    /** direction +1 = longer, -1 = shorter, by the time step. */
    public void changeForwardMs(int direction) {
        forwardMs = clamp(forwardMs + direction * TIME_STEPS[timeStepIndex], MIN_FORWARD_MS, MAX_FORWARD_MS);
    }

    /**
     * Call every loop.
     * @param shootHeld         shoot button held (and shooting allowed right now)
     * @param normalIntakePower the intake power the OpMode would use when not shooting
     * @return the intake power to apply this loop
     */
    public double update(boolean shootHeld, double normalIntakePower) {
        if (!shootHeld) {
            if (state != State.IDLE) {
                stopper.close();       // released: block balls again (also aborts a kick mid-way)
                state = State.IDLE;
            }
            return normalIntakePower;
        }

        if (state == State.IDLE) {     // shoot just pressed
            stopper.open();            // open now so the gate is clear when the ball comes forward
            state = mode == KickMode.OFF ? State.FEED : State.REVERSE;
            secondKickDone = false;
            stateTimer.reset();
        }

        double secondKickAfter = SECOND_KICK_OPTIONS[secondKickIndex];
        if (state == State.REVERSE && stateTimer.milliseconds() >= reverseMs) {
            state = State.FEED;
            stateTimer.reset();
        } else if (state == State.FEED && mode == KickMode.REPEAT && stateTimer.milliseconds() >= forwardMs) {
            state = State.REVERSE;     // back up the next ball
            stateTimer.reset();
        } else if (state == State.FEED && mode == KickMode.ONCE && !secondKickDone
                && secondKickAfter > 0 && stateTimer.milliseconds() >= secondKickAfter) {
            state = State.REVERSE;     // second kick: give the last ball its own running start
            secondKickDone = true;
            stateTimer.reset();
        }

        if (state == State.REVERSE) return -REVERSE_POWER_OPTIONS[powerIndex];
        return mode == KickMode.OFF ? normalIntakePower : FEED_POWER_OPTIONS[feedPowerIndex];
    }

    /** One short line for telemetry, e.g. "ONCE | back 130 ms @ 0.6 | feed @ 0.8 | 2nd kick after 600 ms | ...". */
    public String summary() {
        double secondKickAfter = SECOND_KICK_OPTIONS[secondKickIndex];
        String secondKick = secondKickAfter > 0
                ? String.format(Locale.US, "2nd kick after %.0f ms", secondKickAfter)
                : "2nd kick OFF";
        return String.format(Locale.US, "%s | back %.0f ms @ %.1f | feed @ %.1f | %s | fwd %.0f ms (REPEAT only) | step %.0f ms",
                mode, reverseMs, REVERSE_POWER_OPTIONS[powerIndex], FEED_POWER_OPTIONS[feedPowerIndex], secondKick,
                forwardMs, TIME_STEPS[timeStepIndex]);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
