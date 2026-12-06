package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class Intake implements Mechanism {
    // remade every run in configure() (see Sator.resetHardware)
    private NextMotor intake = new NextMotor("intake");
    private NextServo scooper = new NextServo("scooperServo");
    private final double SCOOPER_STORE = 0.99;
    private final double SCOOPER_COLLECT = 0.46;

    public enum State {
        OFF(0.0),
        FORWARDS(1.0),
        BACKWARDS(-1.0);

        private final double power;

        State(double power) {
            this.power = power;
        }
    }

    private State currentState = State.OFF;

    // backup: while on, the intake runs forwards no matter its state (e.g. after the transfer turned it off for full)
    private boolean stopOverride = false;

    public Intake() {

    }

    // call at the start of every run, after Sator.resetHardware()
    public void configure() {
        intake = new NextMotor("intake");
        scooper = new NextServo("scooperServo");
        intake.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        intake.setDirection(NextMotor.Direction.REVERSE);
        stopOverride = false;
        scooperStore();
    }

    public void setPower(double power) {
        intake.setThrottle(power);
    }

    public void setState(State state) {
        this.currentState = state;
        setPower(appliedPower());
    }

    /** Backup: while on, the intake runs forwards even if its state is OFF/BACKWARDS. */
    public void setStopOverride(boolean on) {
        stopOverride = on;
        setPower(appliedPower());
    }

    public boolean isStopOverridden() {
        return stopOverride;
    }

    public Command stopOverrideCommand(boolean on) {
        return Commands.instant(() -> setStopOverride(on));
    }

    private double appliedPower() {
        return stopOverride ? State.FORWARDS.power : currentState.power;
    }

    public State getState() {
        return currentState;
    }

    public void toggle() {
        switch (currentState) {
            case OFF:
			case BACKWARDS:
				setState(State.FORWARDS);
                break;
            case FORWARDS:
                setState(State.BACKWARDS);
                break;
		}
    }
    public void scooperCollect(){
        scooper.setPosition(SCOOPER_COLLECT);
    }
    public void scooperStore(){
        scooper.setPosition(SCOOPER_STORE);
    }
    public NextServo getScooper(){
        return scooper;
    }
    public Command setStateCommand(State state) {
        return Commands.instant(() -> setState(state));
    }
    public Command toggleCommand() {
        return Commands.instant(this::toggle);
    }


    public Command setScooperCollect(){ return Commands.instant(this::scooperCollect);}
    public Command setScooperStore(){ return Commands.instant(this::scooperStore);}


    @Override
    public void periodic() {
        intake.setThrottle(appliedPower());
    }
}
