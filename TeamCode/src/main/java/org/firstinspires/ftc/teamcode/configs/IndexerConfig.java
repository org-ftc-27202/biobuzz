package org.firstinspires.ftc.teamcode.configs;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Tuning for beam-break ball indexing. The beam break sits where the 4th ball ends up: when it stays
 * broken, the robot is full, so the transfer stops and the intake turns off.
 */
@Configurable
public class IndexerConfig {
    public static double transferPower = 1.0;       // power while indexing
    // most beam breaks read LOW when the beam is blocked; flip this if telemetry shows "broken" backwards
    public static boolean beamBreakActiveLow = true;
    // the beam has to stay broken this long to count as full. balls 1-3 pass through the beam on their way
    // up, so this must be longer than one ball takes to go by
    public static double beamBreakConfirmMs = 150;
}
