package org.firstinspires.ftc.teamcode.subsystems;

import static dev.nextftc.units.Units.Amperes;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configs.IndexerConfig;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class Intake implements Mechanism {
    // remade every run in configure() (see Sator.resetHardware)
    private NextMotor intake = new NextMotor("intake");
    private NextServo scooper = new NextServo("scooperServo");
    private final double SCOOPER_STORE = 0.90;
    private final double SCOOPER_COLLECT = 0.42;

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

    // ---- ball detection from intake current (tuning in configs/IndexerConfig) ----
    private final ElapsedTime runTimer = new ElapsedTime();      // time since the intake state last changed
    private final ElapsedTime spikeTimer = new ElapsedTime();    // how long the current has been spiking
    private final ElapsedTime cooldownTimer = new ElapsedTime(); // time since the last ball
    private double amps = 0.0;
    private double baselineAmps = 0.0; // normal running current with no ball in it
    private boolean spiking = false;
    private boolean spikeCounted = false;
    private boolean ballPassed = false; // latched until the transfer reads it
    private int ballCount = 0;

    public Intake() {

    }

    // call at the start of every run, after Sator.resetHardware()
    public void configure() {
        intake = new NextMotor("intake");
        scooper = new NextServo("scooperServo");
        intake.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        intake.setDirection(NextMotor.Direction.REVERSE);
        scooperStore();
        runTimer.reset();
        resetBallDetection();
        ballCount = 0;
    }

    public void setPower(double power) {
        intake.setThrottle(power);
    }

    public void setState(State state) {
        if (state != currentState) {
            runTimer.reset(); // ignore the startup current after any change
            resetBallDetection();
        }
        this.currentState = state;
        setPower(currentState.power);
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


    // ---- ball detection ----

    private void resetBallDetection() {
        spiking = false;
        spikeCounted = false;
        ballPassed = false;
    }

    /** True once for each ball the intake current says went through. Reading it clears it. */
    public boolean consumeBallPassed() {
        boolean passed = ballPassed;
        ballPassed = false;
        return passed;
    }

    public double getCurrentAmps() {
        return amps;
    }

    public double getBaselineAmps() {
        return baselineAmps;
    }

    public int getBallCount() {
        return ballCount;
    }

    private void updateBallDetection() {
        amps = intake.getCurrent().into(Amperes);

        if (runTimer.milliseconds() < IndexerConfig.intakeStartupIgnoreMs) {
            baselineAmps = amps; // still spinning up, just follow it
            return;
        }

        if (amps - baselineAmps > IndexerConfig.intakeSpikeAmps) {
            if (!spiking) {
                spiking = true;
                spikeTimer.reset();
            } else if (!spikeCounted
                    && spikeTimer.milliseconds() >= IndexerConfig.intakeSpikeConfirmMs
                    && cooldownTimer.milliseconds() >= IndexerConfig.intakeBallCooldownMs) {
                spikeCounted = true; // one ball per spike
                ballPassed = true;
                ballCount++;
                cooldownTimer.reset();
            }
        } else {
            spiking = false;
            spikeCounted = false;
            // only follow the current while no ball is in, so a ball doesn't drag the baseline up
            baselineAmps += IndexerConfig.intakeBaselineAlpha * (amps - baselineAmps);
        }
    }

    @Override
    public void periodic() {
        intake.setThrottle(currentState.power);
        // reading current is an extra hub command each loop, so only do it while intaking
        if (currentState == State.FORWARDS) {
            updateBallDetection();
        } else {
            amps = 0.0;
        }
    }
}
