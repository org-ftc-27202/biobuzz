package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;

import org.firstinspires.ftc.teamcode.Sator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;


/**
 * Main Autonomous mode for Sator robot using NextFTC framework.
 */

@NextAutonomous(name = "Red Far Auto", group = "Autonomous", preselectTeleop = "Red Far TeleOp")
public class RedFarAuto extends NextOpMode {

    private final Sator robot;
    private Follower follower;
    private Paths paths = new Paths(Alliance.RED_ALLIANCE);

    public RedFarAuto(Sator robot) {
        super(robot);
        this.robot = robot;
    }

    private boolean limelightStarted = false;

    // runs over and over during INIT
    @Override
    public void disabledPeriodic() {
        if (!limelightStarted) {
            robot.turret.startLimelightForInit();
            limelightStarted = true;
        }
        telemetry.addData("Limelight", robot.turret.getLimelightStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        // robot object is reused across runs, so re-apply hardware setup every run
        robot.resetHardware(); // before any configure(): drops last run's motors, configure() makes fresh ones
        robot.odometry.configure(); // first: making the Pedro follower sets the drive motors to FLOAT
        // the SDK resets motor directions to FORWARD every run, and the kept follower won't re-send
        // directions it thinks it already set, so the drivetrain sets them (same as pedro/Constants)
        robot.drivetrain.configure();
        robot.intake.configure();
        robot.transfer.configure();
        robot.turret.configure();

        // use the robot's one follower (not a second one: that re-calibrated the Pinpoint with a 500 ms
        // pause every run and read the Pinpoint twice a loop). odometry.update() now runs it each loop.
        follower = robot.odometry.getFollower();
        robot.odometry.startFollowerDriving();

        // where the robot starts: same spot as the TeleOp reset (back against the back wall)
        robot.odometry.setPose(paths.farStartPose().x(), paths.farStartPose().y(), paths.farStartPose().heading());


        // turret must be pointing straight forward when auto starts
        robot.turret.resetRevolutions();
        robot.turret.setAlliance(true); // red
        Scheduler.reset();

        // Schedule an autonomous command sequence using Groups and Commands
        schedule(
                Groups.sequential(
                        // Drive forward for 1.5 seconds, // explicit: aiming carries over from the last run
                        robot.turret.setStateCommand(Turret.State.ON),
                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                        robot.transfer.setStateCommand(Transfer.State.INDEX),
                        follow(follower, paths.toFarFarLaunch()),
                        robot.turret.setAimingCommand(true),
                        // Pause briefly
                        Groups.race(
                            Commands.waitUntil(robot.turret.hiveUp()),
                                Commands.waitMs(10000)


                        ),
                        robot.shootCommand(),
                        robot.turret.setAimingCommand(false), // face forward before park, so TeleOp starts near 0
                        follow(follower, paths.toFarPark())
                )
        );
    }

    // save the turret angle so the next program knows where it is (auto can end with it turned ~180)
    @Override
    public void end() {
        robot.turret.saveAngle();
    }

    @Override
    public void periodic() {
        telemetry.addData("Auto Heading (rad)", follower.localizer.pose());
        telemetry.addData("Turret Start Angle From", robot.turret.getAngleSource());
        telemetry.addData("Turret Deg", "%.1f", robot.turret.getTurretDegrees());
        telemetry.addData("Turret State", robot.turret.getState());
        telemetry.addData("Intake State", robot.intake.getState());
        telemetry.addData("Transfer State", robot.transfer.getState());
        telemetry.update();
        // no follower.update() here: robot.odometry.update() runs the follower once per loop.
        // no Scheduler.execute() here: NextOpMode already runs the scheduler after every periodic().
    }
}
