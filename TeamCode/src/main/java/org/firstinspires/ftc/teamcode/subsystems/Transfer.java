package org.firstinspires.ftc.teamcode.subsystems;

import static dev.nextftc.units.Units.Amperes;
import static dev.nextftc.units.Units.Radians;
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
    private boolean launchBoot1 = false;
    private boolean launchBoot2 = false;
    private final static double KICK = 0.65;
    private final static double BLOCK = 0.0;
    private final static double OPEN = 0.117;
    // remade every run in configure() (see Sator.resetHardware)
    private NextMotor transfer = new NextMotor("transfer");
    private NextServo kicker = new NextServo("kicker");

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
    private double smoothedAmps = Double.NaN; // NaN = start from the next reading
    private double velocity = 0.0; // encoder ticks/s
    private double runStartTicks = Double.NaN; // encoder position when this index run started (NaN = read next loop)
    private boolean encoderWorking = false;    // encoder has moved this run, so its speed can be trusted
    private String stopReason = "-";           // why the last index run stopped (for telemetry)

    // backup (gamepad2): while held, run forwards and ignore the stall stop
    private boolean stopOverride = false;

    public Transfer(Intake intake) {
        this.intake = intake;
    }

    // call at the start of every run, after Sator.resetHardware()
    public void configure() {
        transfer = new NextMotor("transfer");
        kicker = new NextServo("kicker");
        // a launch still going when the last run stopped shouldn't carry into this one
        launchBoot1 = false;
        launchBoot2 = false;
        transfer.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        transfer.setDirection(NextMotor.Direction.FORWARD);
        // hold the kicker closed from the start, so balls stall against it (otherwise the servo is
        // unpowered until the first shot and the balls can push it open)
        kicker.setPosition(BLOCK);
        encoderWorking = false; // re-check the encoder every run
        stopReason = "-";
        stopOverride = false;
        if (currentState == State.INDEX) {
            startIndexRun(false);
        }
    }

    // the power is sent in periodic() every loop
    public void setState(State state) {
        if (state == State.INDEX && currentState != State.INDEX) {
            intake.consumeBallPassed(); // a ball seen before indexing started shouldn't count
            startIndexRun(false);       // first push everything up until it stalls
        }
        this.currentState = state;
    }

    /**
     * Backup for when the stall stop misfires: while on, the transfer runs forwards no matter what
     * (a shot still takes priority). When it's turned off while indexing, it pushes the balls back up
     * until they stall again, so the stall check starts fresh.
     */
    public void setStopOverride(boolean on) {
        if (!on && stopOverride && currentState == State.INDEX) {
            startIndexRun(false);
        }
        stopOverride = on;
    }

    public boolean isStopOverridden() {
        return stopOverride;
    }

    public Command stopOverrideCommand(boolean on) {
        return Commands.instant(() -> setStopOverride(on));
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

    public double getSmoothedAmps() {
        return Double.isNaN(smoothedAmps) ? 0.0 : smoothedAmps;
    }

    public double getVelocityTicksPerSec() {
        return velocity;
    }

    /** False until the transfer encoder has moved this run; until then only current can stop it. */
    public boolean isEncoderWorking() {
        return encoderWorking;
    }

    /** Why the last index run stopped: "current", "encoder", "current+encoder", or "-". */
    public String getStopReason() {
        return stopReason;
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
        smoothedAmps = Double.NaN;
        runStartTicks = Double.NaN;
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
            clearReadings();
            return;
        }

        amps = transfer.getCurrent().into(Amperes);
        // smooth the current so one noisy reading just under the limit doesn't restart the stall timer
        double alpha = Math.max(0.0, Math.min(1.0, IndexerConfig.transferAmpsSmoothing));
        smoothedAmps = Double.isNaN(smoothedAmps) ? amps : smoothedAmps + alpha * (amps - smoothedAmps);

        // encoder (anglePerCount is 1, so radians = ticks). only trusted once it has actually moved this
        // run: with no encoder plugged in it reads 0 speed, which would look like a stall all the time
        velocity = Math.abs(transfer.getEncoderVelocity().into(RadiansPerSecond));
        double ticks = transfer.getEncoderPosition().into(Radians);
        if (Double.isNaN(runStartTicks)) {
            runStartTicks = ticks;
        } else if (Math.abs(ticks - runStartTicks) >= IndexerConfig.transferEncoderMinTicks) {
            encoderWorking = true;
        }

        // stalled = balls pushed up against the kicker
        boolean pastStartup = runTimer.milliseconds() > IndexerConfig.transferStartupIgnoreMs;
        // a new ball pushes into the ones already stalled, so the current is high right away;
        // keep running a minimum time so it actually gets pulled in
        boolean pastFeedMin = !feeding || feedTimer.milliseconds() >= IndexerConfig.transferFeedMinMs;
        // EITHER sign is enough: high current, OR the motor has (nearly) stopped turning
        boolean currentStall = smoothedAmps > IndexerConfig.transferStallAmps;
        boolean encoderStall = encoderWorking && velocity < IndexerConfig.transferStallTicksPerSec;
        if (pastStartup && pastFeedMin && (currentStall || encoderStall)) {
            if (!overStall) {
                overStall = true;
                stallTimer.reset();
            } else if (stallTimer.milliseconds() >= IndexerConfig.transferStallConfirmMs) {
                indexRunning = false;
                feeding = false;
                stopReason = currentStall && encoderStall ? "current+encoder" : currentStall ? "current" : "encoder";
            }
        } else {
            overStall = false;
        }
        // no time limit: keeps running until it stalls
    }

    // nothing is measured outside an index run, so the graphs drop to 0
    private void clearReadings() {
        amps = 0.0;
        velocity = 0.0;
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

        if (stopOverride) {
            clearReadings();
            transfer.setThrottle(IndexerConfig.transferPower);
        } else if (currentState == State.INDEX) {
            updateIndex();
            transfer.setThrottle(indexPower());
        } else {
            clearReadings();
            transfer.setThrottle(currentState.power);
        }
    }
}
