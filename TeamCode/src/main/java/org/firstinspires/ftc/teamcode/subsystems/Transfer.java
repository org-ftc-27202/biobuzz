package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configs.IndexerConfig;

import dev.nextftc.hardware.RobotController;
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

    // beam break at the 4th ball's spot: broken (for long enough) = 4 balls = full
    public static final String BEAM_BREAK_NAME = "beamBreak2";
    private DigitalChannel beamBreak; // null if it's missing from the config (then it never says full)
    private boolean beamBroken = false;
    private boolean full = false;
    private boolean intakeStoppedForFull = false; // already turned the intake off for this fill
    private final ElapsedTime beamTimer = new ElapsedTime(); // how long the beam has been broken

    // turned off when the robot is full
    private final Intake intake;

    public enum State {
        OFF(0.0),
        FORWARDS(1.0),
        BACKWARDS(-1.0),
        // run until the beam break says there are 4 balls, then stop and turn the intake off
        // (tuning in configs/IndexerConfig)
        INDEX(0.0);

        private final double power;

        State(double power) {
            this.power = power;
        }
    }

    private State currentState = State.OFF;

    // backup (gamepad2): while held, run forwards even when full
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
        // hold the kicker closed from the start, so balls stop against it (otherwise the servo is
        // unpowered until the first shot and the balls can push it open)
        kicker.setPosition(BLOCK);
        stopOverride = false;

        try {
            beamBreak = RobotController.hardwareMap().get(DigitalChannel.class, BEAM_BREAK_NAME);
            beamBreak.setMode(DigitalChannel.Mode.INPUT);
        } catch (Exception e) {
            beamBreak = null;
        }
        beamBroken = false;
        full = false;
        intakeStoppedForFull = false;
    }

    // the power is sent in periodic() every loop
    public void setState(State state) {
        this.currentState = state;
    }

    /** Backup: while on, the transfer runs forwards even when full (a shot still takes priority). */
    public void setStopOverride(boolean on) {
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

    /** INDEX state: true while stopped because the robot is full. */
    public boolean isHolding() {
        return currentState == State.INDEX && full;
    }

    /** True when the beam break has been broken long enough to mean 4 balls are in. */
    public boolean isFull() {
        return full;
    }

    /** Raw beam break reading this loop (no confirm time). */
    public boolean isBeamBroken() {
        return beamBroken;
    }

    public boolean isBeamBreakConnected() {
        return beamBreak != null;
    }


    public Command setStateCommand(State state) {
        return Commands.instant(() -> setState(state));
    }
    public Command toggleCommand() {
        return Commands.instant(this::toggle);
    }
    public Command launchCommand(){return Commands.instant(this::launch);}


    private void updateBeamBreak() {
        boolean broken = false;
        if (beamBreak != null) {
            boolean high = beamBreak.getState();
            broken = IndexerConfig.beamBreakActiveLow ? !high : high;
        }
        if (broken && !beamBroken) {
            beamTimer.reset();
        }
        beamBroken = broken;
        // a ball just passing through doesn't count: it has to stay broken for the confirm time
        full = broken && beamTimer.milliseconds() >= IndexerConfig.beamBreakConfirmMs;
    }


    @Override
    public void periodic() {
        updateBeamBreak();
        if (!full) {
            intakeStoppedForFull = false;
        }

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
            }
            return;
        }

        if (stopOverride) {
            transfer.setThrottle(IndexerConfig.transferPower);
        } else if (currentState == State.INDEX) {
            // just filled up: stop pulling in more balls. only once per fill, so the driver can turn the
            // intake back on while full (e.g. to spit one out)
            if (full && !intakeStoppedForFull) {
                intake.setState(Intake.State.OFF);
                intakeStoppedForFull = true;
            }
            transfer.setThrottle(full ? 0.0 : IndexerConfig.transferPower);
        } else {
            transfer.setThrottle(currentState.power);
        }
    }
}
