package org.firstinspires.ftc.teamcode;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

/**
 * Counts robot restarts (app start + every "Restart Robot" on the Driver Station).
 *
 * "Restart Robot" makes all-new hardware objects in the SDK, but our Sator object (and everything it holds)
 * survives. Hardware we created once and kept (the Pedro follower's Pinpoint, the IMU, ...) then points at
 * the OLD, dead devices: writes go nowhere and reads are garbage (e.g. the start pose is ignored and the
 * position is way off the field). A power cycle "fixed" it because it reloads everything.
 *
 * Anything that keeps hardware between runs should remember count() when it makes it, and make it again
 * in configure() when count() has changed.
 */
public final class RobotRestart {
    private static volatile int count = 0;

    private RobotRestart() {}

    // the FTC SDK calls this after it makes a new event loop (app start and every Restart Robot)
    @OnCreateEventLoop
    public static void onCreateEventLoop(Context context, FtcEventLoop eventLoop) {
        count++;
    }

    public static int count() {
        return count;
    }
}
