package org.firstinspires.ftc.teamcode.configs;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Tuning for the current-based ball indexing (Intake ball detection + Transfer stall stop).
 * Graph "Intake Amps" / "Transfer Amps" in Panels while feeding balls to pick these numbers.
 */
@Configurable
public class IndexerConfig {
    // ---- Intake: a ball going through makes the intake current jump above its normal running current ----
    public static double intakeSpikeAmps = 2;       // how far above the normal running current counts as a ball
    public static double intakeSpikeConfirmMs = 15;   // spike has to last this long (filters noise)
    public static double intakeBallCooldownMs = 300;  // don't count another ball for this long after one
    public static double intakeStartupIgnoreMs = 300; // motor startup draws a lot of current, ignore it
    public static double intakeBaselineAlpha = 0.05;  // how fast the "normal running current" follows changes (0-1)

    // ---- Transfer: stalled = ball pushed up against the kicker, so stop ----
    public static double transferPower = 1.0;          // power while indexing
    public static double transferStallAmps = 5.5;      // stalled = current above this...
    public static double transferStallTicksPerSec = 100; // ...AND encoder speed below this (ticks/s)
    public static double transferStallConfirmMs = 100; // has to stay stalled this long before stopping
    public static double transferStartupIgnoreMs = 200;// motor startup draws a lot of current, ignore it
    public static double transferFeedMinMs = 300;      // when feeding a new ball, always run at least this long, even if stalled
}
