package org.firstinspires.ftc.teamcode.subsystems;

import static dev.nextftc.units.Units.Radians;

import org.firstinspires.ftc.teamcode.configs.FlywheelPIDs;

import dev.nextftc.hardware.actuators.NextCRServo;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.measuretypes.Angle;
import static dev.nextftc.units.Units.Rotations;
import static dev.nextftc.units.Units.RotationsPerMinute;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;


public class Turret implements Mechanism {
    private final NextMotor turretWheel = new NextMotor("turret", new Angle(0.2244, Radians));
    // continuous mode; small cache tolerance so tiny aiming powers still get sent
    private final NextServo ballStopper = new NextServo("ballStopper");
    private final NextCRServo transferWheel = new NextCRServo("transferWheel");
    private final NextServo hood = new NextServo("turretHood", 0.001);
    private final Odometry odometry;

    private State currentState = State.OFF;
    private double turretTarget;

    public enum State {
        OFF(0.0, 0.675),
        ON(FlywheelPIDs.turretTarget, 0.675),
        SHOOT(FlywheelPIDs.turretTarget, 0.535);

        private final double power, ballStopperPos;

        State(double turretTarget, double ballStopperPos) {
            this.power = turretTarget;
            this.ballStopperPos = ballStopperPos;
        }
    }

    public Turret(Odometry odometry) {
        this.odometry = odometry;
    }

    public void configure() {
        turretWheel.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        turretWheel.setDirection(NextMotor.Direction.REVERSE);
        transferWheel.setDirection(NextMotor.Direction.REVERSE);

        turretWheel.getVelocityConstants()
                .withP(FlywheelPIDs.kP)
                .withI(FlywheelPIDs.kI)
                .withD(FlywheelPIDs.kD)
                .withA(FlywheelPIDs.kA)
                .withS(FlywheelPIDs.kS)
                .withV(FlywheelPIDs.kV);// Like kP, other velocity PID constants include:
// kP, kI, kD, kS, kV, kA
    }

    public void setPower(double power) {
        //turretWheel.setThrottle(power);
        turretTarget = power;
        transferWheel.setPower(power);
    }

    public void setBallStopperServo(double positon) {
        ballStopper.setPosition(positon);
    }

    public void setState(State state) {
        this.currentState = state;
        setPower(state.power);
        setBallStopperServo(state.ballStopperPos);
    }

    public Command setStateCommand(State state) {
        return Commands.instant(() -> setState(state));
    }

    public void updateTurretPID(){
        if (FlywheelPIDs.turretTarget == 0.0) {
            turretWheel.setThrottle(0.0);
        } else {
            turretWheel.setVelocitySetpoint(RotationsPerMinute.of(FlywheelPIDs.turretTarget));
        }
    }
    public double getTurretTarget() {
        return FlywheelPIDs.turretTarget;
    }

    public double getTurretVelocity() {
        return turretWheel.getEncoderVelocity().into(RotationsPerMinute);
    }

    public double getTurretPIDkV() {
        return turretWheel.getVelocityConstants().getKV();
    }

    public State getState() {
        return currentState;
    }

    @Override
    public void periodic() {
        transferWheel.setPower(currentState.power);

        updateTurretPID();

        turretWheel.getVelocityConstants()
                .withP(FlywheelPIDs.kP)
                .withI(FlywheelPIDs.kI)
                .withD(FlywheelPIDs.kD)
                .withA(FlywheelPIDs.kA)
                .withS(FlywheelPIDs.kS)
                .withV(FlywheelPIDs.kV);
    }
}