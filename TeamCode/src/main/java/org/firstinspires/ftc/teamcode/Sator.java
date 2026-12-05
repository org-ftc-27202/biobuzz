package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

import org.firstinspires.ftc.teamcode.subsystems.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.jetbrains.annotations.NotNull;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.Collections;
import java.util.HashSet;
import java.util.Set;

/**
 * Main robot class for Biobuzz. Implements NextRobot for automatic scanner discovery.
 */

public class Sator implements NextRobot {
    public final Odometry odometry;
    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Transfer transfer;
    public final Turret turret;
    private final Set<Mechanism> mechanisms;

    public Sator() {
        odometry = new Odometry();
        drivetrain = new Drivetrain();
        intake = new Intake();
        transfer = new Transfer(intake); // transfer turns the intake off when the beam break says it's full
        turret = new Turret(odometry);

        Set<Mechanism> mechanismSet = new HashSet<>();
        mechanismSet.add(drivetrain);
        mechanismSet.add(intake);
        mechanismSet.add(transfer);
        mechanismSet.add(turret);
        this.mechanisms = Collections.unmodifiableSet(mechanismSet);
    }

    // ball stopper inactive 0.535
    // ball stopper active 0.675

    // hood fully down is 0.855
    // hood max is 0.12

    /**
     * Call FIRST in every OpMode's start(), before any subsystem configure().
     *
     * This robot object is reused for every run, but between runs the SDK zeroes all motors and turns
     * servo outputs off. NextMotor / NextServo / NextCRServo only send a value when it differs from the
     * last one they sent, so a reused one thinks e.g. the intake is still at 1.0 and never re-sends it
     * (intake/transfer don't move), and NextMotor's velocity PID keeps its old timer/integral (the
     * flywheel winds up over the whole gap between runs). So each subsystem's configure() makes fresh
     * actuators. Every NextMotor is updated by one shared static loop that never forgets a motor, so the
     * old motors have to be dropped from it here, or they keep running alongside the new ones.
     */
    public void resetHardware() {
        NextMotor.Companion.getMotorEventLoop().clear();
    }

    // how long a launch takes in auto before going back to index
    public static final long SHOOT_TIME_MS = 2000;

    /**
     * One full shot for auto: open the stopper and launch, wait for the balls to go out,
     * then go back to spun-up + indexing so the next balls get picked up.
     */
    public Command shootCommand() {
        return shootCommand(SHOOT_TIME_MS);
    }

    public Command shootCommand(long shootTimeMs) {
        return Groups.sequential(
                turret.setStateCommand(Turret.State.SHOOT),
                transfer.launchCommand(),
                intake.setStateCommand(Intake.State.FORWARDS),
                Commands.waitMs(shootTimeMs),
                turret.setStateCommand(Turret.State.ON),
                transfer.setStateCommand(Transfer.State.INDEX),
                intake.setStateCommand(Intake.State.FORWARDS)
        );
    }

    @NotNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return mechanisms;
    }

    // runs before every mechanism's periodic, so the turret always aims with a fresh pose
    @Override
    public void periodic() {
        odometry.update();
    }
}
