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

@NextAutonomous(name = "Main Autonomous", group = "Autonomous")
public class MainAuto extends NextOpMode {

    private final Sator robot;
    private Follower follower;
    private Paths paths = new Paths(Alliance.RED_ALLIANCE);

    public MainAuto(Sator robot) {
        super(robot);
        this.robot = robot;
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
        robot.odometry.setPose(MainTeleOp.RED_RESET_X, MainTeleOp.RED_RESET_Y,
                Math.toRadians(MainTeleOp.RED_RESET_HEADING_DEG));


        // turret must be pointing straight forward when auto starts
        robot.turret.resetRevolutions();
        robot.turret.setAlliance(MainTeleOp.RED_ALLIANCE);
        Scheduler.reset();

        // Schedule an autonomous command sequence using Groups and Commands
        schedule(
                Groups.sequential(
                        // Drive forward for 1.5 seconds
                        robot.turret.toggleAimCommand(),
                        robot.turret.setStateCommand(Turret.State.ON),
                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                        robot.transfer.setStateCommand(Transfer.State.FORWARDS),
                        // Pause briefly
                        Commands.waitMs(2000),
                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                        robot.transfer.setStateCommand(Transfer.State.FORWARDS),
                        robot.intake.setScooperCollect(),
                        // Spin right for 1.0 second
                        robot.turret.setStateCommand(Turret.State.SHOOT),
                        robot.transfer.launchCommand(),
                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                        Commands.waitMs(2000),
                        robot.turret.setStateCommand(Turret.State.ON),
                        robot.transfer.setStateCommand(Transfer.State.FORWARDS),
                        robot.intake.setStateCommand(Intake.State.FORWARDS),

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
                                    follow(follower, paths.toFarGoal()),
                                        robot.turret.setStateCommand(Turret.State.SHOOT),
                                        robot.transfer.launchCommand(),
                                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                                        robot.intake.setScooperCollect(),
                                        Commands.waitMs(2000),
                                        robot.turret.setStateCommand(Turret.State.ON),
                                        robot.transfer.setStateCommand(Transfer.State.FORWARDS),
                                        robot.intake.setStateCommand(Intake.State.FORWARDS)
                                ), // Runs if true

                                sequential(
                                        robot.turret.setStateCommand(Turret.State.SHOOT),
                                        robot.transfer.launchCommand(),
                                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                                        Commands.waitMs(2000),
                                        robot.turret.setStateCommand(Turret.State.ON),
                                        robot.transfer.setStateCommand(Transfer.State.FORWARDS),
                                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                                        follow(follower, paths.toFarGoal()),
                                        robot.intake.setScooperCollect()

                                )
                        ),
                        follow(follower, paths.toFlowerApr2()),
                        robot.intake.setScooperCollect(),
                        Groups.race(
                                follow(follower, paths.toFlowerCollect2()),
                                Commands.waitMs(2000)
                        ),
                        follow(follower, paths.backFromFlower2()),
                        robot.turret.setStateCommand(Turret.State.SHOOT),
                        robot.transfer.launchCommand(),
                        robot.intake.setStateCommand(Intake.State.FORWARDS),
                        Commands.waitMs(2000),
                        robot.turret.setStateCommand(Turret.State.ON),
                        robot.transfer.setStateCommand(Transfer.State.FORWARDS),
                        robot.intake.setStateCommand(Intake.State.FORWARDS)


                                // Stop drivetrain
                )
        );
    }

    @Override
    public void periodic() {
        telemetry.addData("Auto Heading (rad)", follower.localizer.pose());
        telemetry.addData("Turret State", robot.turret.getState());
        telemetry.addData("Intake State", robot.intake.getState());
        telemetry.addData("Transfer State", robot.transfer.getState());
        telemetry.update();
        // no follower.update() here: robot.odometry.update() runs the follower once per loop.
        // no Scheduler.execute() here: NextOpMode already runs the scheduler after every periodic().
    }
}
