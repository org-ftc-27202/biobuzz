package org.firstinspires.ftc.teamcode.subsystems;

import static dev.nextftc.units.Units.Amperes;
import static dev.nextftc.units.Units.RadiansPerSecond;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configs.IndexerConfig;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

public class Transfer implements Mechanism {

    private final ElapsedTime msTimer = new ElapsedTime();
    private double ms = 0.0;
    private boolean launchBoot1 = false;
    private boolean launchBoot2 = false;
    private final static double KICK = 0.65;
    private final static double BLOCK = 0.0;
    private final static double OPEN = 0.117;
    // remade every run in configure() (see Sator.resetHardware)
    private NextMotor transfer = new NextMotor("transfer");
    private final NextServo kicker = new NextServo("kicker");

    // the intake tells us when a ball came in (INDEX state)
    private final Intake intake;

    public enum State {
        OFF(0.0),
        FORWARDS(1.0),
        BACKWARDS(-1.0),
        // run until the balls stall against the kicker, then stop; when the intake sees a new ball,
        // run a bit to pull it in, then stop again (tuning in configs/IndexerConfig)
        INDEX(0.0);

        private final double power;

        State(double power) {
            this.power = power;
        }
    }

    private State currentState = State.OFF;

    // ---- INDEX state ----
    private final ElapsedTime runTimer = new ElapsedTime();   // time since the motor (re)started
    private final ElapsedTime stallTimer = new ElapsedTime(); // how long the current has been over the stall limit
    private final ElapsedTime feedTimer = new ElapsedTime();  // time since a new ball started feeding
    private boolean indexRunning = false; // false = stalled / holding the balls
    private boolean feeding = false;      // running because the intake saw a ball (timed)
    private boolean overStall = false;
    private double amps = 0.0;
    private double velocity = 0.0; // encoder ticks/s

    public Transfer(Intake intake) {
        this.intake = intake;
    }

    // call at the start of every run, after Sator.resetHardware()
    public void configure() {
        transfer = new NextMotor("transfer");
        // a launch still going when the last run stopped shouldn't carry into this one
        launchBoot1 = false;
        launchBoot2 = false;
        transfer.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        transfer.setDirection(NextMotor.Direction.FORWARD);
        if (currentState == State.INDEX) {
            startIndexRun(false);
        }
    }

    public void setPower(double power) {
        transfer.setThrottle(power);

    }

    public void setState(State state) {
        if (state == State.INDEX && currentState != State.INDEX) {
            intake.consumeBallPassed(); // a ball seen before indexing started shouldn't count
            startIndexRun(false);       // first push everything up until it stalls
        }
        this.currentState = state;
        if (!isLaunching()) {
            setPower(state == State.INDEX ? indexPower() : state.power);
        }
    }

    public State getState() {
        return currentState;
    }

    public void toggle() {
        switch (currentState) {
            case OFF:
			case BACKWARDS:
				setState(State.INDEX);
                break;
            case FORWARDS:
            case INDEX:
                setState(State.BACKWARDS);
                break;
		}
    }
    public void launch(){
        // the transfer runs forwards during the launch; afterwards it goes back to currentState
        // (FORWARDS unless something sets another state before the launch ends)
        currentState = State.FORWARDS;
        msTimer.reset();
        launchBoot1 = true;
        launchBoot2 = false;
    }

    public boolean isLaunching() {
        return launchBoot1 || launchBoot2;
    }

    /** INDEX state: true while stopped with balls stalled against the kicker. */
    public boolean isHolding() {
        return currentState == State.INDEX && !indexRunning;
    }

    public boolean isFeeding() {
        return currentState == State.INDEX && feeding;
    }

    public double getCurrentAmps() {
        return amps;
    }

    public double getVelocityTicksPerSec() {
        return velocity;
    }


    public Command setStateCommand(State state) {
        return Commands.instant(() -> setState(state));
    }
    public Command toggleCommand() {
        return Commands.instant(this::toggle);
    }
    public Command launchCommand(){return Commands.instant(this::launch);}


    private void startIndexRun(boolean feed) {
        indexRunning = true;
        feeding = feed;
        overStall = false;
        runTimer.reset();
        feedTimer.reset();
    }

    private double indexPower() {
        return indexRunning ? IndexerConfig.transferPower : 0.0;
    }

    private void updateIndex() {
        // intake saw a ball go through: run for a bit to pull it in
        if (intake.consumeBallPassed() && !indexRunning) {
            startIndexRun(true);
        }

        if (!indexRunning) {
            amps = 0.0;
            velocity = 0.0;
            return;
        }

        amps = transfer.getCurrent().into(Amperes);

        // stalled = balls pushed up against the kicker
        boolean pastStartup = runTimer.milliseconds() > IndexerConfig.transferStartupIgnoreMs;
        // a new ball pushes into the ones already stalled, so the current is high right away;
        // keep running a minimum time so it actually gets pulled in
        boolean pastFeedMin = !feeding || feedTimer.milliseconds() >= IndexerConfig.transferFeedMinMs;
        // stalled only when the current is high AND the motor has nearly stopped turning
        velocity = Math.abs(transfer.getEncoderVelocity().into(RadiansPerSecond)); // = ticks/s (anglePerCount is 1)
        boolean stalled = amps > IndexerConfig.transferStallAmps
                && velocity < IndexerConfig.transferStallTicksPerSec;
        if (pastStartup && pastFeedMin && stalled) {
            if (!overStall) {
                overStall = true;
                stallTimer.reset();
            } else if (stallTimer.milliseconds() >= IndexerConfig.transferStallConfirmMs) {
                indexRunning = false;
                feeding = false;
            }
        } else {
            overStall = false;
        }
        // no time limit: keeps running until it stalls
    }


    @Override
    public void periodic() {

        if (launchBoot1){
            kicker.setPosition(OPEN);
            transfer.setThrottle(State.FORWARDS.power);
            if (msTimer.milliseconds() > 750){
                launchBoot1 = false;
                launchBoot2 = true;
                msTimer.reset();
            }
            return;
        }
        if (launchBoot2){
            kicker.setPosition(KICK);
            transfer.setThrottle(State.FORWARDS.power);
            if (msTimer.milliseconds()>400){
                kicker.setPosition(BLOCK);
                launchBoot1 = false;
                launchBoot2 = false;
                msTimer.reset();
                // balls moved, so if we're indexing, push the rest back up until they stall
                if (currentState == State.INDEX) {
                    startIndexRun(false);
                }
            }
            return;
        }

        if (currentState == State.INDEX) {
            updateIndex();
            transfer.setThrottle(indexPower());
        } else {
            amps = 0.0;
            transfer.setThrottle(currentState.power);
        }
    }
}
