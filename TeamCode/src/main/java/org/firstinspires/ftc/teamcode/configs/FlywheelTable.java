package org.firstinspires.ftc.teamcode.configs;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Distance to hive (inches) -> flywheel velocity (RPM), editable live in Panels.
 * Turret re-reads these every loop and interpolates between the points.
 * Points can be typed in any order (they're sorted by distance). Set a distance to 0 to skip that point.
 * Values typed into Panels only last until the app restarts: copy the good ones back here.
 *
 * Tuning: set useDistanceTable = false, park at a distance, change FlywheelPIDs.turretTarget until it
 * scores, then write that distance (shown as "Distance To Goal" in telemetry) + RPM into a point here.
 */
@Configurable
public class FlywheelTable {
    // true: flywheel speed comes from the points below; false: always FlywheelPIDs.turretTarget
    public static boolean useDistanceTable = true;

    public static double p1Distance = 50.9;
    public static double p1Velocity = 4280;

    public static double p2Distance = 41.0;
    public static double p2Velocity = 4260;

    public static double p3Distance = 28;
    public static double p3Velocity = 4040;

    public static double p4Distance = 0;
    public static double p4Velocity = 4000;

    public static double p5Distance = 0;
    public static double p5Velocity = 0;

    public static double p6Distance = 0;
    public static double p6Velocity = 0;

    public static double p7Distance = 0;
    public static double p7Velocity = 0;

    public static double p8Distance = 0;
    public static double p8Velocity = 0;

    // {distance, velocity} rows with the current Panels values, unused points dropped, sorted by distance
    public static double[][] rows() {
        double[][] all = {
                {p1Distance, p1Velocity},
                {p2Distance, p2Velocity},
                {p3Distance, p3Velocity},
                {p4Distance, p4Velocity},
                {p5Distance, p5Velocity},
                {p6Distance, p6Velocity},
                {p7Distance, p7Velocity},
                {p8Distance, p8Velocity},
        };
        int count = 0;
        for (double[] row : all) {
            if (row[0] > 0) {
                all[count++] = row;
            }
        }
        double[][] used = java.util.Arrays.copyOf(all, count);
        java.util.Arrays.sort(used, (a, b) -> Double.compare(a[0], b[0]));
        return used;
    }
}
