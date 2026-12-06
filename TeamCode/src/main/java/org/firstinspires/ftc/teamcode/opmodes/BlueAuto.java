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


import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;
import org.firstinspires.ftc.teamcode.Sator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;


/**
 * Main Autonomous mode for Sator robot using NextFTC framework.
 */

@NextAutonomous(name = "Blue Auto", group = "Autonomous", preselectTeleop = "Blue TeleOp")
public class BlueAuto extends NextOpMode {

    private final Sator robot;
    private Follower follower;
    private Paths paths = new Paths(Alliance.BLUE_ALLIANCE);

    public BlueAuto(Sator robot) {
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

        // where the robot starts: the red start rotated 180 degrees around the field center
        // (comes from Paths so the odometry and the first path always agree)
        robot.odometry.setPose(paths.startPose().x(), paths.startPose().y(), paths.startPose().heading());


        // turret must be pointing straight forward when auto starts
        robot.turret.resetRevolutions();
        robot.turret.setAlliance(false);
        Scheduler.reset();

        // Schedule an autonomous command sequence using Groups and Commands
        schedule(
                Groups.sequential(
                        // Drive forward for 1.5 seconds
                        robot.turret.setAimingCommand(true), // explicit: aiming carries over from the last run
                        robot.turret.setStateCommand(Turret.State.ON),
                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                        robot.transfer.setStateCommand(Transfer.State.INDEX),
                        // Pause briefly
                        Commands.waitMs(2000),
                        robot.intake.setScooperCollect(),
                        robot.shootCommand(),

                        follow(follower, paths.toFlowerApr()),
                        Groups.race(
                        follow(follower, paths.FlowerCollect()),
                        Commands.waitMs(3000)
                        ),

                        follow(follower, paths.backFromFlower()),
                        robot.intake.setScooperStore(),
                        conditional(
                                robot.turret.hiveTipped(),
                                sequential( // Condition checked after path finishes
                                        parallel(
                                            follow(follower, paths.toFlowerApr2()),
                                            sequential(
                                                Commands.waitMs(3000),
                                                robot.intake.setScooperCollect()))
                                        ,
                                        Commands.waitMs(1000),
                                        robot.shootCommand()
                                ), // Runs if true

                                sequential(
                                        robot.shootCommand(),
                                        parallel(
                                                follow(follower, paths.toFlowerApr2()),
                                                sequential(
                                                        Commands.waitMs(3000),
                                                        robot.intake.setScooperCollect()))
                                        ,
                                        Commands.waitMs(1000),
                                        robot.intake.setScooperCollect(),
                                        robot.shootCommand()

                                )
                        ),
                        Groups.race(
                                follow(follower, paths.toFlowerCollect2()),
                                Commands.waitMs(2000)
                        ),
                        Groups.parallel(
                                follow(follower, paths.backFromFlower2()),
                                Groups.sequential(Commands.waitMs(400),
                                        robot.intake.setScooperStore())
                                ),
                        Commands.waitMs(1000),
                        robot.shootCommand(),
                        robot.turret.setAimingCommand(false), // face forward before park, so TeleOp starts near 0
                        follow(follower, paths.toPark())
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
