package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.groups.Groups.parallel;

import com.bylazar.panels.Panels;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;
import org.firstinspires.ftc.teamcode.Sator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Main TeleOp mode for Sator robot using NextFTC framework.
 */

// not an OpMode itself: run RedTeleOp or BlueTeleOp (each auto preselects its own)
public abstract class MainTeleOp extends NextOpMode {

    // which alliance this TeleOp is for, set by RedTeleOp / BlueTeleOp
    protected final boolean redAlliance;

    // short-side start poses from decode endurancebot (Pedro coordinates); also the dpad-up reset spot
    public static final double BLUE_RESET_X = 111.0, BLUE_RESET_Y = 136.8, BLUE_RESET_HEADING_DEG = 0;
    public static final double RED_RESET_X = 30.6, RED_RESET_Y = 6.4, RED_RESET_HEADING_DEG = 180;

    private final Sator robot;

    private TelemetryManager panelsTelemetry;

    protected MainTeleOp(Sator robot, boolean redAlliance) {
        super(robot);
        this.robot = robot;
        this.redAlliance = redAlliance;
    }

    private void resetPose() {
        if (redAlliance) {
            robot.odometry.setPose(RED_RESET_X, RED_RESET_Y, Math.toRadians(RED_RESET_HEADING_DEG));
        } else {
            robot.odometry.setPose(BLUE_RESET_X, BLUE_RESET_Y, Math.toRadians(BLUE_RESET_HEADING_DEG));
        }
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
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        robot.resetHardware(); // before any configure(): drops last run's motors, configure() makes fresh ones
        robot.odometry.configure(); // first: making the Pedro follower sets the drive motors to FLOAT
        robot.drivetrain.configure(); // ...so the drivetrain's BRAKE has to come after it
        robot.intake.configure();
        robot.transfer.configure();
        robot.turret.configure();

        // keep the pose from auto; only set one if nothing has since the code was loaded
        if (!robot.odometry.hasPose()) {
            resetPose();
        }

        // the tag and hive to aim at come from the robot's zone on the field (see FieldZones)
        robot.turret.setAlliance(redAlliance);
        robot.turret.setState(Turret.State.ON);
        CommandGamepad driver = new CommandGamepad(gamepad1);
        CommandGamepad operator = new CommandGamepad(gamepad2);

        // schedule driving command continuously using gamepad joysticks
        Scheduler.schedule(
                robot.drivetrain.driveCommand(
                        () -> -driver.leftStickY().getValue(),
                        driver.leftStickX()::getValue,
                        driver.rightStickX()::getValue
                )
        );


        // CONTROL BINDINGS


        // bind 'A' button to reset IMU heading
        driver.a().onTrue(
                Commands.instant(robot.drivetrain::resetHeading)
        );

        // 'B' turns turret auto-aim on/off
        driver.b().onTrue(robot.turret.toggleAimCommand());

        driver.x().onTrue(robot.intake.setScooperCollect());
        driver.y().onTrue(robot.intake.setScooperStore());


        // dpad up: robot is sitting on the reset spot, so tell odometry where it is
        driver.dpadUp().onTrue(Commands.instant(this::resetPose));

        // gamepad2 dpad left/right: nudge aim 3 degrees if shots miss to one side
        operator.dpadLeft().onTrue(Commands.instant(robot.turret::nudgeLeft));
        operator.dpadRight().onTrue(Commands.instant(robot.turret::nudgeRight));

        // gamepad2 dpad up/down: flywheel speed fudge (+/- Turret.VELOCITY_NUDGE_RPM per press) if shots land short or long
        operator.dpadUp().onTrue(Commands.instant(robot.turret::velocityNudgeUp));
        operator.dpadDown().onTrue(Commands.instant(robot.turret::velocityNudgeDown));

        // gamepad2 Y / A: nudge the hood up / down while auto-aiming
        operator.y().onTrue(Commands.instant(robot.turret::hoodNudgeUp));
        operator.a().onTrue(Commands.instant(robot.turret::hoodNudgeDown));

        // gamepad2 BACK + START together: unlock the turret safety stop.
        // point the turret forward BY HAND first: this also re-zeroes the turret as forward
        operator.back().and(operator.start()).onTrue(robot.turret.unlockSafetyStopCommand());

        // driver right trigger (hold): backup if the beam break misfires.
        // runs the intake + transfer forwards while held (even when full); on release they go back to their states
        driver.rightTrigger().isOver(0.5).onTrue(parallel(
                robot.intake.stopOverrideCommand(true),
                robot.transfer.stopOverrideCommand(true)));
        driver.rightTrigger().isOver(0.5).onFalse(parallel(
                robot.intake.stopOverrideCommand(false),
                robot.transfer.stopOverrideCommand(false)));

        // intake OFF -> FORWARDS -> BACKWARDS -> FORWARDS -> etc.
        // transfer OFF -> INDEX (runs until the beam break sees 4 balls, then stops + intake off) -> BACKWARDS -> INDEX -> etc.

        driver.leftTrigger().isOver(0.5).onTrue(
                robot.intake.setStateCommand(Intake.State.BACKWARDS)
                );
        driver.leftTrigger().isOver(0.5).onFalse(
                robot.intake.setStateCommand(Intake.State.FORWARDS)
        );

        //RIGHT tri hold forward
        // shoot!
        driver.leftBumper().onTrue(
                parallel(
                        robot.turret.setStateCommand(Turret.State.SHOOT),
                        robot.transfer.launchCommand(),
                        robot.intake.setStateCommand(Intake.State.FORWARDS)
                )
        );

        // stop shooting!
        driver.leftBumper().onFalse(
                parallel(
                        robot.turret.setStateCommand(Turret.State.ON),
                        robot.transfer.setStateCommand(Transfer.State.INDEX),
                        robot.intake.setStateCommand(Intake.State.FORWARDS)
                )
        );

        // toggle intake + transfer together. the intake's state decides, so they always match:
        // intake FORWARDS -> both BACKWARDS; anything else -> intake FORWARDS + transfer INDEX
        driver.rightBumper().onTrue(Commands.instant(() -> {
            if (robot.intake.getState() == Intake.State.FORWARDS) {
                robot.intake.setState(Intake.State.BACKWARDS);
                robot.transfer.setState(Transfer.State.BACKWARDS);
            } else {
                robot.intake.setState(Intake.State.FORWARDS);
                robot.transfer.setState(Transfer.State.INDEX);
            }
        }));


        // turn off turret, transfer, and intake
        driver.dpadDown().onTrue(
                parallel(
                        robot.turret.setStateCommand(Turret.State.OFF),
                        robot.transfer.setStateCommand(Transfer.State.OFF),
                        robot.intake.setStateCommand(Intake.State.OFF)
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
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Loop", "%.1f ms (%.0f Hz) - encoder read + servo update each loop",
                robot.turret.getLoopMs(), robot.turret.getLoopHz());
        telemetry.addData("Limelight Data", "%.0f Hz new results, %.0f ms latency, %.0f ms old",
                robot.turret.getLimelightHz(), robot.turret.getLimelightLatencyMs(), robot.turret.getLimelightAgeMs());
        telemetry.addData("Heading (rad)", robot.drivetrain.getHeading());
        telemetry.addData("Odo X / Y (in)", "%.1f / %.1f", robot.odometry.getX(), robot.odometry.getY());
        telemetry.addData("Odo Heading (deg)", "%.1f", Math.toDegrees(robot.odometry.getHeading()));
        telemetry.addData("Auto-Aim", robot.turret.isAiming() ? "ON" : "off");
        telemetry.addData("Goal In Range", robot.turret.isTargetInRange() ? "yes" : "NO - turn robot");
        telemetry.addData("Distance To Goal (in)", "%.1f", robot.turret.getDistanceToGoal());
        telemetry.addData("Hood Position", "%.3f", robot.turret.getHoodPosition());
        telemetry.addData("Turret Start Angle From", robot.turret.getAngleSource());
        telemetry.addData("Turret Deg / Target", "%.1f / %.1f",
                robot.turret.getTurretDegrees(), robot.turret.getTargetDegrees());
        if (robot.turret.isSafetyStopped()) {
            telemetry.addLine("TURRET SAFETY STOP - turret went past its limits. Turn it forward by hand, then gamepad2 BACK + START");
        }
        telemetry.addData("Zone", "%s -> tag %d%s", robot.turret.getZoneName(), robot.turret.getTargetTagId(),
                robot.turret.zoneHasAimSpot() ? "" : "  (no hive spot set: using default, no encoder correction)");
        telemetry.addData("Limelight", !robot.turret.isLimelightConnected() ? "NOT CONNECTED"
                : robot.turret.isVisionLocked()
                ? String.format("LOCKED on tag %d, tx %.2f", robot.turret.getTargetTagId(), robot.turret.getVisionTx())
                : String.format("searching for tag %d", robot.turret.getTargetTagId()));
        telemetry.addData("Encoder Correction (deg)", "%.2f", robot.turret.getEncoderCorrectionDegrees());
        telemetry.addData("Turret Control", robot.turret.isUsingVisionPid() ? "LIMELIGHT PID" : "encoder PID");
        telemetry.addData("Intake State", "%s%s", robot.intake.getState(),
                robot.intake.isStopOverridden() ? " (OVERRIDE - right trigger)" : "");
        telemetry.addData("Transfer State", "%s%s", robot.transfer.getState(),
                robot.transfer.isStopOverridden() ? " (OVERRIDE - right trigger)"
                        : robot.transfer.isHolding() ? " (holding, full)" : "");
        telemetry.addData("Beam Break", !robot.transfer.isBeamBreakConnected() ? "NOT FOUND in config"
                : robot.transfer.isFull() ? "BROKEN - 4 balls (full)"
                : robot.transfer.isBeamBroken() ? "broken (confirming...)" : "clear");
        telemetry.addData("Turret State", robot.turret.getState());
        telemetry.addData("Turret Target Velocity", robot.turret.getTurretTarget());
        telemetry.addData("Velocity Fudge (RPM)", "%+.0f", robot.turret.getVelocityNudge());
        telemetry.addData("Turret Current Velocity", robot.turret.getTurretVelocity());


        telemetry.addData("Scooper Position", robot.intake.getScooper().getPosition());



        panelsTelemetry.addData("Turret Current Velocity", robot.turret.getTurretVelocity());
        panelsTelemetry.addData("Turret Target Velocity" , robot.turret.getTurretTarget());
        panelsTelemetry.addData("Turret kV", robot.turret.getTurretPIDkV());
        panelsTelemetry.addData("Distance To Goal (in)", robot.turret.getDistanceToGoal());

        // turret aiming, for graphing while tuning configs/TurretPIDs
        panelsTelemetry.addData("Aim Turret Deg", robot.turret.getTurretDegrees());
        panelsTelemetry.addData("Aim Target Deg", robot.turret.getTargetDegrees());
        panelsTelemetry.addData("Aim Error", robot.turret.getYawError());       // deg (encoder) or tx (Limelight)
        panelsTelemetry.addData("Aim Power", robot.turret.getYawPower());
        panelsTelemetry.addData("Aim Speed (deg/s)", robot.turret.getTurretSpeed());
        panelsTelemetry.addData("Aim Limelight tx", robot.turret.getVisionTx());
        panelsTelemetry.addData("Aim Limelight Locked", robot.turret.isVisionLocked() ? 1.0 : 0.0);
        panelsTelemetry.addData("Aim Zone Tag", robot.turret.getTargetTagId());
        panelsTelemetry.addData("Aim Using Limelight PID", robot.turret.isUsingVisionPid() ? 1.0 : 0.0);
        panelsTelemetry.addData("Aim Encoder Correction", robot.turret.getEncoderCorrectionDegrees());
        panelsTelemetry.addData("Aim Vision vs Encoder (deg)", robot.turret.getVisionTurretErrorDegrees());
        panelsTelemetry.addData("Zero Baseline", 0.0);
        panelsTelemetry.addData("Six Baseline", 6.0);
        panelsTelemetry.addData("-Six Baseline", -6.0);

        // indexing, for graphing while tuning configs/IndexerConfig
        panelsTelemetry.addData("Beam Broken", robot.transfer.isBeamBroken() ? 1.0 : 0.0);
        panelsTelemetry.addData("Full (4 balls)", robot.transfer.isFull() ? 1.0 : 0.0);
        panelsTelemetry.addData("Transfer Holding", robot.transfer.isHolding() ? 1.0 : 0.0);

        // timing
        panelsTelemetry.addData("Loop Time (ms)", robot.turret.getLoopMs());
        panelsTelemetry.addData("Loop Rate (Hz)", robot.turret.getLoopHz());
        panelsTelemetry.addData("Limelight Rate (Hz)", robot.turret.getLimelightHz());
        panelsTelemetry.addData("Limelight Latency (ms)", robot.turret.getLimelightLatencyMs());
        panelsTelemetry.addData("Limelight Age (ms)", robot.turret.getLimelightAgeMs());
        panelsTelemetry.update();

        telemetry.update();
    }
}
