package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import dev.nextftc.hardware.RobotController;

import org.firstinspires.ftc.teamcode.RobotRestart;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Where the robot is on the field, from the Pedro Pathing follower (Pinpoint setup in pedro/Constants).
 * Pedro passes the Pinpoint's numbers straight through: x / y in inches (x from the left wall, y from the
 * back wall), heading in radians. Same frame as FieldZones (just in inches).
 */
public class Odometry {
    // created once and kept: making it recalibrates the Pinpoint IMU and pauses 500 ms,
    // and keeping it keeps the robot's position from auto into TeleOp
    private Follower follower;
    private int followerRestartCount = -1; // RobotRestart.count() when the follower was made

    private Pose pose = Pose.zero();
    private boolean hasPose = false;

    // true while the follower drives the robot (auto): update() then runs the whole follower
    private boolean followerDriving = false;

    // call at the start of every run, BEFORE drivetrain.configure(): Pedro sets the drive motors to
    // FLOAT when the follower is made, and the drivetrain sets them back to BRAKE
    public void configure() {
        // also make a new one after "Restart Robot": the old follower's Pinpoint is a dead device then,
        // so setPose() went nowhere and the position read back was garbage
        if (follower == null || followerRestartCount != RobotRestart.count()) {
            follower = Constants.create(RobotController.hardwareMap());
            followerRestartCount = RobotRestart.count();
            pose = Pose.zero();
            hasPose = false; // the old pose can't be trusted after a restart: TeleOp resets, auto sets its own
        }
        followerDriving = false; // robot object is reused: never carry auto's driving into TeleOp
    }

    /**
     * Let the follower drive the robot this run (auto). Call after configure() and drivetrain.configure().
     * The follower is kept between runs, so drop the path/hold left over from the last run (or the robot
     * would drive back to where that run ended), and stop its motors so the powers it remembers match
     * the motors the SDK zeroed between runs (it skips sending a power it thinks is already set).
     */
    public void startFollowerDriving() {
        if (follower == null) {
            return;
        }
        follower.stop();
        follower.drivetrain.stop();
        followerDriving = true;
    }

    /**
     * The Pedro follower, for following paths in auto.
     * Don't call follower.update() yourself: update() does it once startFollowerDriving() is called.
     */
    public Follower getFollower() {
        return follower;
    }

    // call once per loop, before anything reads the pose. only updates position, unless
    // startFollowerDriving() was called this run: then it also lets the follower drive (one Pinpoint read)
    public void update() {
        if (follower == null) {
            return;
        }
        if (followerDriving) {
            follower.update(); // updates the localizer, then drives
        } else {
            follower.localizer.update();
        }
        pose = follower.pose();
    }

    public void setPose(double xInches, double yInches, double headingRadians) {
        if (follower == null) {
            return;
        }
        follower.setPose(new Pose(xInches, yInches, headingRadians));
        pose = follower.pose();
        hasPose = true;
    }

    // false until a pose is set after the code is loaded (auto -> teleop keeps it)
    public boolean hasPose() {
        return hasPose;
    }

    public double getX() {
        return pose.x();
    }

    public double getY() {
        return pose.y();
    }

    public double getHeading() {
        return pose.heading();
    }
}
