package org.firstinspires.ftc.teamcode.subsystems;


import static dev.nextftc.units.Units.DegreesPerSecond;
import static dev.nextftc.units.Units.Minutes;
import static dev.nextftc.units.Units.Radians;
import static dev.nextftc.units.Units.Rotations;
import static dev.nextftc.units.Units.RotationsPerMinute;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;
import com.qualcomm.ftccommon.FtcEventLoop;
import android.content.Context;
import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import dev.nextftc.control.feedback.PIDController;
import dev.nextftc.control.feedback.PIDCoefficients;
import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextCRServo;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.hardware.sensors.NextAnalogInput;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;
import dev.nextftc.units.measuretypes.Angle;
import dev.nextftc.units.measuretypes.AngularVelocity;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.configs.FlywheelPIDs;
import org.firstinspires.ftc.teamcode.configs.FlywheelTable;
import org.firstinspires.ftc.teamcode.configs.TurretPIDs;

import java.io.File;
import java.util.function.BooleanSupplier;

public class Turret implements Mechanism {
    // actuators are remade every run in configure() (see Sator.resetHardware)
    private NextMotor turretWheel = newTurretWheel();
    // continuous mode; small cache tolerance so tiny aiming powers still get sent
    private NextCRServo turretRotation = newTurretRotation();
    // remade every run in configure(): NextFTC binds to the hardware once, so a kept one reads a dead
    // device after "Restart Robot"
    private NextAnalogInput externalEncoder = new NextAnalogInput("externalEncoder");
    private NextServo ballStopper = newBallStopper();
    //
    private NextServo hood = newHood();

    private static NextMotor newTurretWheel() {
        return new NextMotor("turret", new Angle(0.2244, Radians));
    }

    private static NextCRServo newTurretRotation() {
        return new NextCRServo("turretRotation", 0.001);
    }

    private static NextServo newBallStopper() {
        return new NextServo("ballStopper");
    }

    private static NextServo newHood() {
        return new NextServo("turretHood", 0.001);
    }

    private final Odometry odometry;

    // ---- aiming values, copied from decode endurancebot Turret ----

    // hive position in Pedro field coordinates (inches): x = from left wall, y = from back wall.
    // same hive for both alliances
    // default hive (red near hive, 2.5 tiles right, 2 tiles up); zones in FieldZones set their own
    public static final double GOAL_X = 60.0, GOAL_Y = 48.0;

    // external encoder
    private static final double ANALOG_MAX_VOLTS = 3.3;
    private static final double MIN_VOLTS = 0.015;
    private static final double MAX_VOLTS = 3.230;
    public static final double PULLEY_RATIO = 55.0 / 109.0; // turret degrees per encoder degree
    public static final double TURRET_ZERO_DEG = 182.6; // todo: re-find with Turret Zero tuner

    // how far the turret may turn from forward (- = left, + = right)
    public static final double LEFT_BOUND = -88.6;
    public static final double RIGHT_BOUND = 205.0;

    // Sator's rotation servo spins the opposite way from endurance's; set false if the turret runs away again
    public static final boolean ROTATION_REVERSED = false;

    // if the turret ends up this far past a bound, stop it until the next run (wrong direction or bad encoder)
    private static final double SAFETY_MARGIN_DEG = 30.0;

    // turret PID gains, powers, tolerances and Limelight aim live in configs/TurretPIDs (tunable in Panels)

    private static final double NUDGE_DEG = 3.0;

    // ---- Limelight 3A, mounted on the turret ----
    // encoder + odometry get the turret close; once the Limelight sees our tag, it takes over aiming and
    // slowly corrects the encoder so aiming stays right even after the tag is lost or the belt skips.
    public static final String LIMELIGHT_NAME = "limelight";
    public static final int LIMELIGHT_PIPELINE = 0; // todo: index of the AprilTag pipeline
    // which tag to aim at comes from the robot's zone on the field: see FieldZones
    // the tx aim point (TurretPIDs.limelightTxAim) is the tx read when the turret is aimed perfectly;
    // find it in the tester: aim the turret at the hive by hand and read "Limelight tx"
    private static final long LIMELIGHT_MAX_STALENESS_MS = 100; // ignore old results
    // encoder correction only learns while the camera is turning slowly, counting BOTH the turret turning
    // and the robot turning: fast turns blur the image, and the image is a bit older than the odometry
    private static final double CORRECTION_MAX_CAMERA_SPEED = 30.0; // deg/s
    private static final double CORRECTION_GAIN = 0.1;             // 0-1 per new Limelight frame; smaller = smoother
    private static final double MAX_ENCODER_CORRECTION_DEG = 50.0; // never shift the encoder more than this
    // only learn when the tag is near the middle of the picture: lens distortion and the camera sitting
    // off the turret's pivot make tx least trustworthy near the edges
    private static final double CORRECTION_MAX_TX_DEG = 8.0;
    // a single frame that disagrees by more than this is treated as bad (wrong pose, misread tag) and skipped.
    // a real belt skip is a few degrees, so this stays small
    private static final double CORRECTION_MAX_FRAME_ERROR_DEG = 15.0;
    // a whole-encoder-lap fix (~182 deg) is only made after this many frames IN A ROW agree on it
    private static final int LAP_FIX_FRAMES = 15;
    private static final double LAP_FIX_AGREEMENT_DEG = 10.0; // frames must agree with each other this closely

    // ---- hive tipped check ----
    // a tipped hive hides its tag. we only call it tipped after looking at the zone's tag over several NEW
    // Limelight frames (one dropped frame or a flicker shouldn't count) while the turret was pointed at the hive.
    private static final int HIVE_CHECK_FRAMES = 15;                 // frames to judge over (~0.15-0.5 s)
    private static final double HIVE_TIPPED_MAX_SEEN_FRACTION = 0.2; // tipped if the tag was in <= 20% of them
    private static final double HIVE_CHECK_AIM_TOLERANCE_DEG = 10.0; // turret must be this close to the hive
    private static final double HIVE_CHECK_MAX_FRAME_GAP_MS = 500.0; // no frames this long = forget, start over

    // ---- hood ----
    public static final double HOOD_DOWN = 0.89; // fully down
    public static final double HOOD_UP = 0.12;    // fully up
    private static final double HOOD_NUDGE = 0.02;
    public static final double VELOCITY_NUDGE_RPM = 20.0; // flywheel fudge per press

    // distance to hive (inches) -> hood position, used while auto-aim is on.
    // STARTING GUESSES: decode's tuned curve (near = down, far = up) scaled onto Sator's hood range.
    // replace with real numbers: park at a distance, find the hood that scores in the tester, write it here.
    private static final double[][] HOOD_TABLE = {
            {40.0, 0.750},
            {60.0, 0.700},
            {70.0, 0.488},
            {80.0, 0.350},
            {90.0, 0.239},
            {100.0, 0.120},
    };

    // distance -> flywheel velocity table lives in configs/FlywheelTable (editable in Panels)

    private double goalX = GOAL_X;
    private double goalY = GOAL_Y;
    private boolean aiming = false;
    private boolean targetInRange = true;
    private double distanceToGoal = 0.0;
    private double nudgeDeg = 0.0;
    private double hoodNudge = 0.0;
    private double velocityNudge = 0.0; // RPM added to the flywheel target (operator dpad up/down)
    private double hoodPos = HOOD_DOWN;
    private boolean safetyStopped = false;

    // encoder tracking; revolutions are re-picked at the start of every run (see updateEncoder)
    private boolean encoderStarted = false;
    // true once the turret angle is known since the code was loaded. this object is reused across runs,
    // so auto -> TeleOp (or TeleOp -> TeleOp) keeps tracking instead of assuming the turret starts forward.
    // without this, a turret left at ~180 deg reads as ~0 deg next run (one encoder turn = ~182 turret deg)
    // and aiming winds it around the cable.
    private boolean turretAngleKnown = false;
    // resetRevolutions() was called: the turret was just set forward by hand, so ignore the saved file
    private boolean ignoreSavedAngle = false;
    private String angleSource = "not read yet"; // where this run's starting angle came from (telemetry)

    // ---- saved turret angle ----
    // the angle is also saved to a file, so it survives the app/robot restarting between auto and TeleOp.
    // the next run picks the encoder lap closest to the saved angle, so auto can end with the turret at
    // ~180 deg. only right if nobody turns the turret more than ~90 deg by hand between runs.
    private static final File SAVE_FILE = new File(AppUtil.FIRST_FOLDER, "turret_angle.txt");
    // an older save is ignored (turret may have been moved since): assume it starts forward instead
    public static final long SAVED_ANGLE_MAX_AGE_MS = 10 * 60 * 1000;
    private static final long SAVE_INTERVAL_MS = 500;   // save at most this often while running...
    private static final double SAVE_MIN_CHANGE_DEG = 2.0; // ...and only if the turret moved this much
    private final ElapsedTime saveTimer = new ElapsedTime();
    private double lastSavedRawDeg = Double.NaN;
    // set by a robot restart (app start or "Restart Robot"): the remembered angle can't be trusted anymore
    private static volatile boolean robotRestarted = false;

    // the FTC SDK calls this on app start and every "Restart Robot". the robot object survives a restart,
    // so without this the turret would keep an old angle (the turret is often moved by hand around a restart).
    // clears both the saved file and the in-memory angle: next run assumes the turret starts forward.
    @OnCreateEventLoop
    public static void onRobotRestart(Context context, FtcEventLoop eventLoop) {
        robotRestarted = true;
        try {
            SAVE_FILE.delete();
        } catch (Exception ignored) {
        }
    }
    private double lastEncoderDeg = 0.0;
    private int revolutions = 0;
    private double turretDeg = 0.0;
    private double targetDeg = 0.0;
    private double turretSpeed = 0.0; // deg/s
    private final ElapsedTime speedTimer = new ElapsedTime();
    private double lastHeadingDeg = Double.NaN; // robot heading last loop (NaN = not read yet this run)
    private double headingSpeed = 0.0;          // robot turn rate, deg/s (+ = counterclockwise)
    private double visionTurretErrorDeg = 0.0;  // turret angle per Limelight minus per encoder, last correction
    private int lapFixCount = 0;                // frames in a row that wanted a lap fix
    private double lapFixFirstDiff = 0.0;       // diff on the first of those frames
    private int rejectedCorrections = 0;        // frames skipped as outliers (telemetry)

    // limelight
    private Limelight3A limelight;
    private int tagId = -1; // set from the zone; -1 = no zone yet, nothing to lock onto
    private boolean redAlliance = false;
    private FieldZones.Zone zone = null;
    private boolean visionLocked = false;
    private double visionTx = 0.0;
    private double encoderCorrectionDeg = 0.0; // learned from the Limelight, added to the encoder angle
    private boolean newLimelightFrame = false; // true on loops where the Limelight delivered a new result

    // hive tipped check: last HIVE_CHECK_FRAMES samples (true = tag seen), as a ring buffer
    private final boolean[] hiveSamples = new boolean[HIVE_CHECK_FRAMES];
    private int hiveSampleCount = 0;
    private int hiveSampleIndex = 0;
    private int hiveSeenCount = 0;
    private int hiveCheckTagId = -1; // tag the samples belong to; a new zone/tag starts over

    private final ElapsedTime pidTimer = new ElapsedTime();
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastPower = 0.0;
    private boolean usingVisionPid = false; // which controller ran last loop
    private double yawPower = 0.0;          // power sent to the rotation servo this loop (for graphs)
    private double yawError = 0.0;          // error the active PID saw this loop (for graphs)

    // timing (smoothed so the numbers are readable)
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0.0;            // time between turret updates = one robot loop
    private final ElapsedTime limelightFrameTimer = new ElapsedTime();
    private long lastLimelightStamp = -1;
    private double limelightFrameMs = 0.0;  // time between NEW Limelight results
    private double limelightLatencyMs = 0.0; // capture + processing time inside the Limelight
    private double limelightAgeMs = 0.0;     // how old the latest result is when the code reads it
    private double turretTarget = 0.0; // flywheel velocity setpoint (RPM) sent this loop
    private final ElapsedTime targetTimer = new ElapsedTime();


    public enum State {
        OFF(false, 0.675),
        ON(true, 0.675),
        SHOOT(true, 0.535);

        private final boolean spinning;
        private final double ballStopperPos;

        State(boolean spinning, double ballStopperPos) {
            this.spinning = spinning;
            this.ballStopperPos = ballStopperPos;
        }
    }

    private State currentState = State.OFF;

    public Turret(Odometry odometry) {
        this.odometry = odometry;
    }

    // call at the start of every run (robot object is reused across runs), after Sator.resetHardware().
    // fresh actuators also mean a fresh flywheel velocity PID, so its integral can't wind up between runs
    public void configure() {
        turretWheel = newTurretWheel();
        turretRotation = newTurretRotation();
        ballStopper = newBallStopper();
        hood = newHood();
        externalEncoder = new NextAnalogInput("externalEncoder");

        turretWheel.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        turretWheel.setDirection(NextMotor.Direction.REVERSE);

        turretRotation.setDirection(ROTATION_REVERSED ? NextMotor.Direction.REVERSE : NextMotor.Direction.FORWARD);

        // limelight is optional: if it's missing from the config, aiming falls back to encoder + odometry
        try {
            limelight = RobotController.hardwareMap().get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.setPollRateHz(100);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        safetyStopped = false;
        resetHiveCheck();
        lapFixCount = 0;
        rejectedCorrections = 0;
        encoderStarted = false; // re-read the encoder and re-pick revolutions
        lastHeadingDeg = Double.NaN;
        headingSpeed = 0.0;
        integralSum = 0.0;
        lastError = 0.0;
        lastPower = 0.0;
        usingVisionPid = false;
        pidTimer.reset();

        // timing: start fresh so the gap between runs doesn't skew the numbers
        loopMs = 0.0;
        loopTimer.reset();
        limelightFrameMs = 0.0;
        lastLimelightStamp = -1;
        limelightFrameTimer.reset();
        turretWheel.getVelocityConstants()
                .withP(FlywheelPIDs.kP)
                .withI(FlywheelPIDs.kI)
                .withD(FlywheelPIDs.kD)
                .withA(FlywheelPIDs.kA)
                .withS(FlywheelPIDs.kS)
                .withV(FlywheelPIDs.kV);// Like kP, other velocity PID constants include:
// kP, kI, kD, kS, kV, kA
    }

    // call at the start of auto, with the turret pointing roughly forward (set by hand).
    // forgets the remembered angle and the old Limelight correction: the turret was just re-placed.
    public void resetRevolutions() {
        encoderStarted = false;
        turretAngleKnown = false;
        ignoreSavedAngle = true;
        encoderCorrectionDeg = 0.0;
        velocityNudge = 0.0; // auto shoots at the tuned speeds, not a fudge left over from TeleOp
    }

    // where this run's starting turret angle came from, for telemetry
    public String getAngleSource() {
        return angleSource;
    }

    // raw = what the encoder says, without the Limelight correction
    private double rawTurretDeg() {
        return turretDeg - encoderCorrectionDeg;
    }

    // write the turret angle to the file. call from every OpMode's end(); periodic() also saves as it moves
    public void saveAngle() {
        if (!encoderStarted) {
            return; // never read the encoder this run: nothing new to save
        }
        String data = rawTurretDeg() + "," + encoderCorrectionDeg + "," + System.currentTimeMillis();
        try {
            ReadWriteFile.writeFile(SAVE_FILE, data);
            lastSavedRawDeg = rawTurretDeg();
            saveTimer.reset();
        } catch (Exception ignored) {
            // can't save: next run just falls back to the in-memory angle or forward
        }
    }

    private void saveAngleIfMoved() {
        if (saveTimer.milliseconds() >= SAVE_INTERVAL_MS
                && (Double.isNaN(lastSavedRawDeg) || Math.abs(rawTurretDeg() - lastSavedRawDeg) >= SAVE_MIN_CHANGE_DEG)) {
            saveAngle();
        }
    }

    // {raw turret deg, encoder correction} from the file, or null if missing, unreadable or too old
    private static double[] loadSavedAngle() {
        try {
            if (!SAVE_FILE.exists()) {
                return null;
            }
            String[] parts = ReadWriteFile.readFile(SAVE_FILE).trim().split(",");
            long age = System.currentTimeMillis() - Long.parseLong(parts[2]);
            if (age < 0 || age > SAVED_ANGLE_MAX_AGE_MS) {
                return null;
            }
            return new double[]{Double.parseDouble(parts[0]), Double.parseDouble(parts[1])};
        } catch (Exception e) {
            return null;
        }
    }

    // operator override after a safety stop: point the turret forward BY HAND first, then call this.
    // re-zeroes as if forward (so it isn't instantly out of bounds again) and lets the turret move.
    public void unlockSafetyStop() {
        double keepVelocityNudge = velocityNudge; // mid-TeleOp: keep the driver's flywheel fudge
        resetRevolutions();
        velocityNudge = keepVelocityNudge;
        safetyStopped = false;
        integralSum = 0.0;
        lastPower = 0.0;
    }

    public Command unlockSafetyStopCommand() {
        return Commands.instant(this::unlockSafetyStop);
    }

    public Command setAimingCommand(boolean aiming) {
        return Commands.instant(() -> setAiming(aiming));
    }

    public void setBallStopperServo(double positon) {
        ballStopper.setPosition(positon);
    }

    // flywheel speed is picked every loop in updateTurretVelocity() from the state + distance
    public void setState(State state) {
        this.currentState = state;
        setBallStopperServo(state.ballStopperPos);
    }

    public State getState() {
        return currentState;
    }

    public void toggle() {
        switch (currentState) {
            case OFF:
            case SHOOT:
                setState(State.ON);
                break;
            case ON:
                setState(State.SHOOT);
                break;
        }
    }

    public void setGoal(double x, double y) {
        goalX = x;
        goalY = y;
    }

    public void setAiming(boolean aiming) {
        this.aiming = aiming;
    }

    public boolean isAiming() {
        return aiming;
    }

    // false when the goal is past the turret's bounds; driver needs to turn the robot
    public boolean isTargetInRange() {
        return targetInRange;
    }

    public double getDistanceToGoal() {
        return distanceToGoal;
    }

    public double getTurretDegrees() {
        return turretDeg;
    }

    public double getTargetDegrees() {
        return targetDeg;
    }

    public boolean isSafetyStopped() {
        return safetyStopped;
    }

    // which side we're on: picks the red or blue zone map (set at the start of TeleOp / auto)
    public void setAlliance(boolean red) {
        if (red != redAlliance) {
            zone = null;
        }
        redAlliance = red;
    }

    public int getTargetTagId() {
        return tagId;
    }

    public String getZoneName() {
        return zone == null ? "none (off field?)" : zone.name;
    }

    public boolean zoneHasAimSpot() {
        return zone != null && zone.hasAimSpot();
    }

    // pick the zone from odometry, then aim at that zone's tag and hive
    private void updateZone() {
        zone = FieldZones.find(redAlliance, odometry.getX(), odometry.getY(), zone);
        if (zone != null) {
            tagId = zone.tagId;
            goalX = zone.aimXInches();
            goalY = zone.aimYInches();
        }
    }

    public boolean isLimelightConnected() {
        return limelight != null && limelight.isConnected();
    }

    // call ONCE at the start of INIT so the driver can see the Limelight is on before pressing play.
    // finds and starts it fresh (this object is reused across runs; configure() starts it again on play)
    public void startLimelightForInit() {
        try {
            limelight = RobotController.hardwareMap().get(Limelight3A.class, LIMELIGHT_NAME);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.setPollRateHz(100);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }
    }

    // one-line Limelight status for telemetry
    public String getLimelightStatus() {
        if (limelight == null) {
            return "NOT FOUND - no \"" + LIMELIGHT_NAME + "\" in the robot config";
        }
        if (!limelight.isConnected()) {
            return "NOT CONNECTED - check USB cable / power";
        }
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getStaleness() > 500) {
            return "connected, but NO RESULTS yet (still booting?)";
        }
        return result.isValid() ? "ON - sees a tag" : "ON - running, no tag in view";
    }

    // true while the Limelight sees our tag and is steering the turret
    // true while the Limelight PID (not the encoder PID) is driving the turret
    public double getYawPower() {
        return yawPower;
    }

    // degrees for the encoder PID, tx for the Limelight PID
    public double getYawError() {
        return yawError;
    }

    // robot loop: how often the code reads the encoder / Limelight and sends a new servo power
    public double getLoopMs() {
        return loopMs;
    }

    public double getLoopHz() {
        return loopMs > 0 ? 1000.0 / loopMs : 0.0;
    }

    // how often the Limelight delivers a NEW result (0 if nothing new is arriving)
    public double getLimelightHz() {
        return limelightFrameMs > 0 && limelightFrameTimer.milliseconds() < 500 ? 1000.0 / limelightFrameMs : 0.0;
    }

    public double getLimelightLatencyMs() {
        return limelightLatencyMs;
    }

    public double getLimelightAgeMs() {
        return limelightAgeMs;
    }

    private static double smooth(double previous, double sample) {
        return previous == 0.0 ? sample : 0.9 * previous + 0.1 * sample;
    }

    public double getTurretSpeed() {
        return turretSpeed;
    }

    public boolean isUsingVisionPid() {
        return usingVisionPid;
    }

    public boolean isVisionLocked() {
        return visionLocked;
    }

    public double getVisionTx() {
        return visionTx;
    }

    public double getEncoderCorrectionDegrees() {
        return encoderCorrectionDeg;
    }

    // forget what the Limelight taught the encoder (e.g. after re-zeroing by hand)
    public void resetEncoderCorrection() {
        encoderCorrectionDeg = 0.0;
    }

    // fresh result from the Limelight that includes our tag
    private void updateVision() {
        visionLocked = false;
        newLimelightFrame = false;
        if (limelight == null) {
            return;
        }
        LLResult result = limelight.getLatestResult();

        // timing: count a new frame whenever the result's timestamp changes (with or without tags)
        if (result != null) {
            long stamp = result.getControlHubTimeStamp();
            if (stamp != lastLimelightStamp) {
                newLimelightFrame = true;
                if (lastLimelightStamp >= 0) {
                    limelightFrameMs = smooth(limelightFrameMs, limelightFrameTimer.milliseconds());
                }
                limelightFrameTimer.reset();
                lastLimelightStamp = stamp;
                limelightLatencyMs = smooth(limelightLatencyMs, result.getCaptureLatency() + result.getTargetingLatency());
            }
            limelightAgeMs = result.getStaleness();
        }

        if (result == null || !result.isValid() || result.getStaleness() > LIMELIGHT_MAX_STALENESS_MS) {
            return;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() == tagId) {
                visionTx = TurretPIDs.limelightTxReversed ? -tag.getTargetXDegrees() : tag.getTargetXDegrees();
                visionLocked = true;
                return;
            }
        }
    }

    // ---- hive tipped check ----

    // forget all samples (new tag, turret pointed away for a while, Limelight went quiet, new run...)
    public void resetHiveCheck() {
        hiveSampleCount = 0;
        hiveSampleIndex = 0;
        hiveSeenCount = 0;
    }

    // add one sample per NEW Limelight frame, only while the turret is pointed at this zone's hive.
    // frames taken while the turret is turned away say nothing about the hive, so they're skipped.
    private void updateHiveCheck() {
        if (tagId != hiveCheckTagId) {
            hiveCheckTagId = tagId;
            resetHiveCheck();
        }
        if (limelight == null || tagId < 0 || limelightFrameTimer.milliseconds() > HIVE_CHECK_MAX_FRAME_GAP_MS) {
            resetHiveCheck();
            return;
        }
        if (!newLimelightFrame) {
            return;
        }
        // seeing the tag proves the hive is up no matter where the turret points; NOT seeing it only
        // counts when encoder + odometry say the turret is pointed at the hive
        boolean pointedAtHive = aiming && targetInRange && !safetyStopped
                && Math.abs(turretDeg - targetDeg) <= HIVE_CHECK_AIM_TOLERANCE_DEG;
        if (!visionLocked && !pointedAtHive) {
            return;
        }

        if (hiveSampleCount == HIVE_CHECK_FRAMES) {
            // buffer full: drop the oldest sample
            if (hiveSamples[hiveSampleIndex]) {
                hiveSeenCount--;
            }
        } else {
            hiveSampleCount++;
        }
        hiveSamples[hiveSampleIndex] = visionLocked;
        if (visionLocked) {
            hiveSeenCount++;
        }
        hiveSampleIndex = (hiveSampleIndex + 1) % HIVE_CHECK_FRAMES;
    }

    // true once there are enough frames to judge the hive
    public boolean isHiveCheckReady() {
        return hiveSampleCount >= HIVE_CHECK_FRAMES;
    }

    // fraction of the recent frames that saw this zone's tag (0-1), for telemetry
    public double getHiveSeenFraction() {
        return hiveSampleCount == 0 ? 0.0 : (double) hiveSeenCount / hiveSampleCount;
    }

    // true only when we're sure: enough frames, and the tag was (almost) never in them.
    // not enough frames yet (or no Limelight) = false, so this never reports a tip it didn't see.
    public boolean isHiveTipped() {
        return isHiveCheckReady() && getHiveSeenFraction() <= HIVE_TIPPED_MAX_SEEN_FRACTION;
    }

    // for auto, e.g. a conditional command or waitUntil(turret.hiveTipped())
    public BooleanSupplier hiveTipped() {
        return this::isHiveTipped;
    }

    // opposite of isHiveTipped(), and also only true when we're sure: enough frames, and the tag WAS seen.
    // not enough frames yet (or no Limelight) = false, so waitUntil(hiveUp()) doesn't pass instantly.
    public boolean isHiveUp() {
        return isHiveCheckReady() && !isHiveTipped();
    }

    // for auto, e.g. a conditional command or waitUntil(turret.hiveUp())
    public BooleanSupplier hiveUp() {
        return this::isHiveUp;
    }

    // how far the shot is off the hive per the Limelight (+ = hive is to the right). includes the aim nudge.
    private double visionError() {
        return visionTx - TurretPIDs.limelightTxAim + nudgeDeg;
    }

    // the turret can turn past 180 deg, so the same direction can be written as a, a + 360 or a - 360.
    // pick the one inside the turret's physical range (closest to the encoder if more than one fits).
    private double physicalTurretAngle(double angle) {
        double best = Double.NaN;
        for (double candidate : new double[]{angle - 360.0, angle, angle + 360.0}) {
            boolean inRange = candidate >= LEFT_BOUND - SAFETY_MARGIN_DEG && candidate <= RIGHT_BOUND + SAFETY_MARGIN_DEG;
            if (inRange && (Double.isNaN(best) || Math.abs(candidate - turretDeg) < Math.abs(best - turretDeg))) {
                best = candidate;
            }
        }
        return Double.isNaN(best) ? AngleUnit.normalizeDegrees(angle) : best;
    }

    // turn rate of the robot from odometry, for the correction's "camera turning too fast" check
    private void updateHeadingSpeed(double seconds) {
        double headingDeg = Math.toDegrees(odometry.getHeading());
        if (!Double.isNaN(lastHeadingDeg) && seconds > 0) {
            headingSpeed = AngleUnit.normalizeDegrees(headingDeg - lastHeadingDeg) / seconds;
        }
        lastHeadingDeg = headingDeg;
    }

    // turret angle per Limelight minus per encoder, from the last correction (for graphing)
    public double getVisionTurretErrorDegrees() {
        return visionTurretErrorDeg;
    }

    // fixes the turret's zero when the belt skips. the Limelight says where the TAG is relative to the
    // turret, odometry says where the tag is relative to the robot: together they give the turret's true
    // angle. uses the tag's real spot (FieldZones tagOffset), not the hive center, since the tag is off to
    // the side: aiming at the hive center would teach the encoder an error that changes with distance.
    private void correctEncoderFromVision() {
        // one correction per new picture; repeating a frame on every loop would over-count it
        if (!newLimelightFrame) {
            return;
        }
        // the camera's turn rate on the field = robot turning minus turret turning (turret + = clockwise)
        double cameraSpeed = headingSpeed - turretSpeed;
        if (Math.abs(cameraSpeed) > CORRECTION_MAX_CAMERA_SPEED
                || Math.abs(turretSpeed) > CORRECTION_MAX_CAMERA_SPEED) {
            return;
        }
        // only when we know where THIS tag is (with 4 hives the default spot may be the wrong one),
        // and odometry has a real position
        if (!zoneHasAimSpot() || !odometry.hasPose()) {
            return;
        }
        double txFromTag = visionTx - TurretPIDs.limelightTxAtTag;
        if (Math.abs(txFromTag) > CORRECTION_MAX_TX_DEG) {
            return;
        }
        // measure from the turret's pivot, not the robot center (Pedro: heading CCW from +x, robot x = forward)
        double heading = odometry.getHeading();
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double pivotX = odometry.getX() + TurretPIDs.turretPivotForward * cos - TurretPIDs.turretPivotLeft * sin;
        double pivotY = odometry.getY() + TurretPIDs.turretPivotForward * sin + TurretPIDs.turretPivotLeft * cos;
        double tagFromRobot = goalAngle(pivotX, pivotY, heading, zone.tagXInches(), zone.tagYInches());
        double trueTurretDeg = physicalTurretAngle(tagFromRobot - txFromTag);
        double diff = trueTurretDeg - turretDeg;
        visionTurretErrorDeg = diff;

        // off by a whole encoder lap (e.g. the turret didn't start near forward). that's a ~182 deg jump,
        // so only fix it once many frames in a row agree; one bad pose must never cause it
        double turretDegPerEncoderTurn = 360.0 * PULLEY_RATIO;
        if (Math.abs(diff) > turretDegPerEncoderTurn / 2) {
            if (lapFixCount == 0 || Math.abs(diff - lapFixFirstDiff) > LAP_FIX_AGREEMENT_DEG) {
                lapFixCount = 0;
                lapFixFirstDiff = diff;
            }
            lapFixCount++;
            if (lapFixCount < LAP_FIX_FRAMES) {
                return;
            }
            int laps = (int) Math.round(diff / turretDegPerEncoderTurn);
            revolutions += laps;
            turretDeg += laps * turretDegPerEncoderTurn;
            diff -= laps * turretDegPerEncoderTurn;
            lapFixCount = 0;
        } else {
            lapFixCount = 0;
        }

        // everything else that's way off is a bad frame, not a belt skip: don't learn from it
        if (Math.abs(diff) > CORRECTION_MAX_FRAME_ERROR_DEG) {
            rejectedCorrections++;
            return;
        }

        encoderCorrectionDeg = Range.clip(encoderCorrectionDeg + CORRECTION_GAIN * diff,
                -MAX_ENCODER_CORRECTION_DEG, MAX_ENCODER_CORRECTION_DEG);
    }

    // how many Limelight frames the encoder correction threw out as outliers (telemetry)
    public int getRejectedCorrections() {
        return rejectedCorrections;
    }

    public void nudgeRight() {
        nudgeDeg += NUDGE_DEG;
    }

    public void nudgeLeft() {
        nudgeDeg -= NUDGE_DEG;
    }

    public double getHoodPosition() {
        return hoodPos;
    }

    // raising the hood means a smaller servo number (HOOD_UP < HOOD_DOWN)
    public void hoodNudgeUp() {
        hoodNudge -= HOOD_NUDGE;
    }

    public void hoodNudgeDown() {
        hoodNudge += HOOD_NUDGE;
    }

    // flywheel speed fudge (RPM), added on top of the table / fixed target while spinning.
    // for when shots land short or long and the hood alone doesn't fix it
    public void velocityNudgeUp() {
        velocityNudge += VELOCITY_NUDGE_RPM;
    }

    public void velocityNudgeDown() {
        velocityNudge -= VELOCITY_NUDGE_RPM;
    }

    public double getVelocityNudge() {
        return velocityNudge;
    }

    // straight-line interpolation between the HOOD_TABLE rows; holds the end values outside the table
    public static double hoodForDistance(double distance) {
        if (distance <= HOOD_TABLE[0][0]) {
            return HOOD_TABLE[0][1];
        }
        for (int i = 1; i < HOOD_TABLE.length; i++) {
            if (distance <= HOOD_TABLE[i][0]) {
                double d0 = HOOD_TABLE[i - 1][0], h0 = HOOD_TABLE[i - 1][1];
                double d1 = HOOD_TABLE[i][0], h1 = HOOD_TABLE[i][1];
                return h0 + (h1 - h0) * (distance - d0) / (d1 - d0);
            }
        }
        return HOOD_TABLE[HOOD_TABLE.length - 1][1];
    }

    // straight-line interpolation between the FlywheelTable points (current Panels values);
    // holds the end values outside the table. falls back to FlywheelPIDs.turretTarget if no points are set.
    public static double velocityForDistance(double distance) {
        double[][] table = FlywheelTable.rows();
        if (table.length == 0) {
            return FlywheelPIDs.turretTarget;
        }
        if (distance <= table[0][0]) {
            return table[0][1];
        }
        for (int i = 1; i < table.length; i++) {
            if (distance <= table[i][0]) {
                double d0 = table[i - 1][0], v0 = table[i - 1][1];
                double d1 = table[i][0], v1 = table[i][1];
                return d1 == d0 ? v1 : v0 + (v1 - v0) * (distance - d0) / (d1 - d0);
            }
        }
        return table[table.length - 1][1];
    }

    private void updateHood() {
        distanceToGoal = Math.hypot(goalX - odometry.getX(), goalY - odometry.getY());

        double pos = aiming ? hoodForDistance(distanceToGoal) + hoodNudge : HOOD_DOWN;
        hoodPos = Range.clip(pos, Math.min(HOOD_UP, HOOD_DOWN), Math.max(HOOD_UP, HOOD_DOWN));
        hood.setPosition(hoodPos);
    }
    // run after updateHood() so distanceToGoal is fresh
    private void updateTurretVelocity() {
        if (!currentState.spinning) {
            turretTarget = 0.0;
        } else if (FlywheelTable.useDistanceTable) {
            turretTarget = Math.max(0.0, velocityForDistance(distanceToGoal) + velocityNudge);
        } else {
            turretTarget = Math.max(0.0, FlywheelPIDs.turretTarget + velocityNudge);
        }
    }

    public static double voltageToDegrees(double voltage) {
        return ((voltage - MIN_VOLTS) / (MAX_VOLTS - MIN_VOLTS)) * 360.0;
    }

    // one encoder turn is less than one turret turn, so the start angle is ambiguous.
    // assume the turret starts within half an encoder turn of forward and pick the turn closest to forward.
    public static int startingRevolutions(double encoderDeg) {
        return revolutionsNear(encoderDeg, 0.0);
    }

    // the encoder lap count that puts the turret closest to nearTurretDeg (raw, without Limelight correction).
    // right as long as the turret is within half an encoder turn (~91 turret deg) of nearTurretDeg.
    public static int revolutionsNear(double encoderDeg, double nearTurretDeg) {
        return (int) Math.round(((nearTurretDeg + TURRET_ZERO_DEG) / PULLEY_RATIO - encoderDeg) / 360.0);
    }

    public static double encoderToTurretDegrees(double encoderDeg, int revolutions) {
        return (encoderDeg + revolutions * 360.0) * PULLEY_RATIO - TURRET_ZERO_DEG;
    }

    // direction of the goal relative to the robot's front, -180 to 180 (+ = right), ignoring the bounds
    public static double goalAngle(double robotX, double robotY, double headingRad, double goalX, double goalY) {
        double angleToGoal = Math.toDegrees(Math.atan2(goalY - robotY, goalX - robotX));
        return AngleUnit.normalizeDegrees(Math.toDegrees(headingRad) - angleToGoal);
    }

    // the encoder spins more than once per turret turn, so count each time it wraps past 360
    private void updateEncoder() {
        double encoderDeg = voltageToDegrees(externalEncoder.getValue() * ANALOG_MAX_VOLTS);

        if (!encoderStarted) {
            boolean justRestarted = robotRestarted;
            if (robotRestarted) {
                // robot restarted since the angle was remembered: forget it (the file was already deleted)
                robotRestarted = false;
                turretAngleKnown = false;
                encoderCorrectionDeg = 0.0;
            }
            // pick the encoder lap: 1) last run's angle still in memory (auto -> TeleOp),
            // 2) the saved file (app restarted in between), 3) otherwise assume it starts forward
            double[] saved = turretAngleKnown || ignoreSavedAngle ? null : loadSavedAngle();
            if (turretAngleKnown) {
                revolutions = revolutionsNear(encoderDeg, rawTurretDeg());
                angleSource = String.format("remembered from last run (%.0f deg)", rawTurretDeg());
            } else if (saved != null) {
                encoderCorrectionDeg = saved[1];
                revolutions = revolutionsNear(encoderDeg, saved[0]);
                angleSource = String.format("saved file (%.0f deg)", saved[0]);
            } else {
                revolutions = startingRevolutions(encoderDeg);
                angleSource = ignoreSavedAngle ? "reset: assumed forward"
                        : justRestarted ? "robot restarted: assumed forward" : "no save: assumed forward";
            }
            lastEncoderDeg = encoderDeg;
            encoderStarted = true;
            turretAngleKnown = true;
            ignoreSavedAngle = false;
            lastSavedRawDeg = Double.NaN; // save this run's starting angle on the next save check
        }

        double delta = encoderDeg - lastEncoderDeg;
        if (delta < -180.0) {
            revolutions++;
        } else if (delta > 180.0) {
            revolutions--;
        }
        lastEncoderDeg = encoderDeg;

        double previousDeg = turretDeg;
        turretDeg = encoderToTurretDegrees(encoderDeg, revolutions) + encoderCorrectionDeg;
        saveAngleIfMoved();

        double seconds = speedTimer.seconds();
        speedTimer.reset();
        if (seconds > 0) {
            turretSpeed = (turretDeg - previousDeg) / seconds;
        }
        updateHeadingSpeed(seconds);
    }

    // angle the turret should point, relative to the robot's front (+ = right).
    // the Limelight overrides encoder + odometry whenever it sees our tag.
    private double calculateTarget() {
        double target = visionLocked
                ? turretDeg + visionError()
                : physicalTurretAngle(goalAngle(odometry.getX(), odometry.getY(), odometry.getHeading(), goalX, goalY) + nudgeDeg);

        targetInRange = target >= LEFT_BOUND && target <= RIGHT_BOUND;
        return Range.clip(target, LEFT_BOUND, RIGHT_BOUND);
    }

    private double calculateYawPower(double error) {
        return calculateYawPower(error, TurretPIDs.kP, TurretPIDs.kI, TurretPIDs.kD, TurretPIDs.maxIntegralSum,
                TurretPIDs.minPower, TurretPIDs.minPower, 0.0, 0.0, TurretPIDs.tolerance, TurretPIDs.maxPower);
    }

    // error > 0 means drive with positive power (turret degrees go down)
    private double calculateVisionPower(double error) {
        // the hive just crossed the crosshair: drop any built-up integral so it doesn't overshoot
        if (error * lastError < 0) {
            integralSum = 0.0;
        }
        return calculateYawPower(error, TurretPIDs.visionKP, TurretPIDs.visionKI, TurretPIDs.visionKD,
                TurretPIDs.visionMaxIntegralSum, TurretPIDs.visionMinPowerCCW, TurretPIDs.visionMinPowerCW,
                TurretPIDs.visionKsCCW, TurretPIDs.visionKsCW, TurretPIDs.visionTolerance, TurretPIDs.visionMaxPower);
    }

    // positive power turns the turret counterclockwise (degrees go down), negative turns it clockwise
    private double calculateYawPower(double error, double kP, double kI, double kD, double maxIntegralSum,
                                     double minPowerCCW, double minPowerCW, double ksCCW, double ksCW,
                                     double tolerance, double maxPower) {
        double seconds = pidTimer.seconds();
        pidTimer.reset();

        integralSum = Range.clip(integralSum + error * seconds, -maxIntegralSum, maxIntegralSum);
        double derivative = seconds > 0 ? (error - lastError) / seconds : 0.0;
        lastError = error;

        double power = error * kP + integralSum * kI + derivative * kD;

        if (Math.abs(error) > tolerance) {
            // add each direction's constant push (kS), then make sure it's at least that direction's minimum
            if (power > 0) {
                power = Math.max(power + ksCCW, minPowerCCW);
            } else if (power < 0) {
                power = Math.min(power - ksCW, -minPowerCW);
            }
        } else {
            power = 0.0;
        }

        // don't change power too fast between loops
        power = lastPower + Range.clip(power - lastPower, -TurretPIDs.maxPowerStep, TurretPIDs.maxPowerStep);
        lastPower = power;
        return Range.clip(power, -maxPower, maxPower);
    }

    public Command setStateCommand(State state) {
        return Commands.instant(() -> setState(state));
    }

    public Command toggleCommand() {
        return Commands.instant(this::toggle);
    }

    public Command toggleAimCommand() {
        return Commands.instant(() -> setAiming(!aiming));
    }
    public void updateTurretPID(){
        if (turretTarget == 0.0) {
            turretWheel.setThrottle(0.0);
        } else {
            turretWheel.setVelocitySetpoint(RotationsPerMinute.of(turretTarget));
        }
    }
    public double getTurretTarget(){return turretTarget;}
    public double getTurretVelocity(){return turretWheel.getEncoderVelocity().into(RotationsPerMinute);}
    public double getTurretPIDkV(){return turretWheel.getVelocityConstants().getKV();}



    @Override
    public void periodic() {
        loopMs = smooth(loopMs, loopTimer.milliseconds());
        loopTimer.reset();



        updateZone(); // picks the tag + hive for where the robot is
        updateHood(); // before the safety stop, so the hood keeps working even if the turret is stopped
        updateEncoder();
        updateVision();
        if (visionLocked && TurretPIDs.visionEncoderCorrection) {
            correctEncoderFromVision();
        }
        updateTurretVelocity();
        updateTurretPID();

        if (turretDeg < LEFT_BOUND - SAFETY_MARGIN_DEG || turretDeg > RIGHT_BOUND + SAFETY_MARGIN_DEG) {
            safetyStopped = true;
        }
        if (safetyStopped) {
            lastPower = 0.0;
            yawPower = 0.0;
            turretRotation.setPower(0.0);
            return;
        }

        targetDeg = aiming ? calculateTarget() : 0.0; // not aiming: face forward
        updateHiveCheck();

        // Limelight PID while it sees our tag (and the aim point is inside the turret's range),
        // otherwise the encoder PID. both use the same sign: positive power = turret degrees go down.


        double msFromLastTarget = targetTimer.milliseconds();
        if(visionLocked && targetInRange && aiming){
            targetTimer.reset();
        }
        //boolean useVision = aiming && ((visionLocked && targetInRange)|| ((msFromLastTarget< 200.0)&&(Math.abs(turretDeg-targetDeg))<20)) ;
        boolean useVision = aiming && visionLocked && targetInRange;
        double error = useVision ? -visionError() : turretDeg - targetDeg;
        if (useVision != usingVisionPid) {
            // switching controllers: start fresh so there's no integral carry-over or derivative kick
            integralSum = 0.0;
            lastError = error;
            usingVisionPid = useVision;
        }
        yawError = error;
        yawPower = useVision ? calculateVisionPower(error) : calculateYawPower(error);
        turretRotation.setPower(yawPower);

        turretWheel.getVelocityConstants()
                .withP(FlywheelPIDs.kP)
                .withI(FlywheelPIDs.kI)
                .withD(FlywheelPIDs.kD)
                .withA(FlywheelPIDs.kA)
                .withS(FlywheelPIDs.kS)
                .withV(FlywheelPIDs.kV);
    }
}
