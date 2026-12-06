package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Paths {
    private Alliance alliance;
    private final PoseFactory p = PoseFactory.degrees();
    // field center (3 tiles, same as FieldZones). Blue = red rotated 180 degrees around this point.
    private static final double FIELD_CENTER = 72.0;
    private final Pose farLaunchPose2, farParkPose, farStartPose, flowerApr2ControlPose, parkPose, startPose, launchPose, flowerAprPose, flowerCollectPose, gardenPose, farLaunchPose, flowerAprPose2, flowerCollectPose2, parkAprPose;

    // BLUE-ONLY FUDGE (field inches, in final field coordinates: + = toward higher field x).
    // Red is untouched. Use these when blue doesn't land where the mirrored red pose says it should.
    // Shifts only the flower 2 approach + collect poses. Robot ends up too far toward +x? use a negative number.
    public static double BLUE_FLOWER2_X_OFFSET = -1.5;
    // Shifts where odometry THINKS blue starts. Moves EVERY blue path by the opposite amount
    // (telling it it's +2 in further than it is makes it stop 2 in short everywhere).
    public static double BLUE_START_X_OFFSET = 0.0;
    public static double BLUE_START_Y_OFFSET = -.5;








    public Paths(Alliance alliance){
        this.alliance = alliance;
        // every pose below is written for RED. The field is point-symmetric, so blue is red rotated
        // 180 degrees around the center: x -> 144 - x, y -> 144 - y, heading -> heading + 180.
        // PoseFactory is immutable: mirrorAroundPoint() RETURNS a new factory, so keep the result.
        PoseFactory p = alliance == Alliance.BLUE_ALLIANCE
                ? this.p.mirrorAroundPoint(FIELD_CENTER, FIELD_CENTER) : this.p;

        boolean blue = alliance == Alliance.BLUE_ALLIANCE;
        Pose start = p.of(MainTeleOp.RED_RESET_X, MainTeleOp.RED_RESET_Y, MainTeleOp.RED_RESET_HEADING_DEG);
        startPose = blue ? start.withX(start.x() + BLUE_START_X_OFFSET).withY(start.y() + BLUE_START_Y_OFFSET) : start;
        Pose farStart = p.of(FarTeleOp.RED_RESET_X, FarTeleOp.RED_RESET_Y, FarTeleOp.RED_RESET_HEADING_DEG);
        farStartPose = blue ? farStart.withX(farStart.x() + BLUE_START_X_OFFSET).withY(farStart.y() + BLUE_START_Y_OFFSET) : farStart;
        launchPose = p.of(62, 18, 90);
        farLaunchPose = p.of(62, 125, 90);
        flowerApr2ControlPose = p.of(62, 118, 90);
        flowerAprPose = p.of(25, 46, 180);
        flowerCollectPose = p.of(12.5, 46, 180);
        Pose apr2 = p.of(48.2, 118.5, 90);
        Pose collect2 = p.of(48.2, 128, 90);
        flowerAprPose2 = blue ? apr2.withX(apr2.x() + BLUE_FLOWER2_X_OFFSET) : apr2;
        flowerCollectPose2 = blue ? collect2.withX(collect2.x() + BLUE_FLOWER2_X_OFFSET) : collect2;
        gardenPose = p.of(10.5, MainTeleOp.RED_RESET_Y+2, 195);
        parkAprPose = p.of(11, 72, 270);
        parkPose = p.of(11, 95, 270);
        farParkPose = p.of(11, 120, 90);
        farLaunchPose2 = p.of(36, 130, 270);





    }
    // where this alliance's auto starts; the opmode sets the odometry to this so paths and pose agree
    public Pose startPose(){
        return startPose;
    }
    public Pose farStartPose(){return farStartPose;}
    public Path toLaunch(){
        return line(startPose, launchPose).linear(startPose, launchPose);
    }
    public Path toFlowerApr(){
        return line(startPose, flowerAprPose).linear(startPose, flowerAprPose);
    }
    public Path FlowerCollect(){
        return line(flowerAprPose, flowerCollectPose).constant(flowerCollectPose).with(
                Constants.foresightConfig.maxPathSpeed.at(0.28), // 60% of max achievable speed
                Constants.foresightConfig.maxVelocityConstraint.at(35.0));
    }
    public Path backFromFlower(){
        return line(flowerCollectPose, launchPose).linear(flowerCollectPose, launchPose);
    }
    public Path toFlowerApr2(){
        return path(line(launchPose, flowerApr2ControlPose).linear(launchPose, flowerApr2ControlPose).with(Constants.foresightConfig.brakeAggression.at(0.75)), line(flowerApr2ControlPose, flowerAprPose2).linear(farLaunchPose, flowerAprPose2));
    }
    public Path toFlowerCollect2(){
        return line(flowerAprPose2, flowerCollectPose2).constant(flowerCollectPose2).with(
                Constants.foresightConfig.maxPathSpeed.at(0.28), // 60% of max achievable speed
                Constants.foresightConfig.maxVelocityConstraint.at(35.0));
    }
    public Path backFromFlower2(){
        return path(line(flowerCollectPose2, flowerAprPose2).linear(flowerCollectPose2, farLaunchPose),line(flowerAprPose2, farLaunchPose).linear(flowerCollectPose2, farLaunchPose));
    }
    public Path toPark(){
        return path(curve(farLaunchPose, flowerAprPose2, parkAprPose).linear(farLaunchPose, parkAprPose), line(parkAprPose, parkPose).constant(parkPose.heading()));
    }
    public Path toFarGoal(){
        return line(launchPose, farLaunchPose).linear(launchPose, farLaunchPose);
    }
    public Path toGarden(){
        return line(startPose, gardenPose).constant(gardenPose.heading()).with(
                Constants.foresightConfig.maxPathSpeed.at(0.28), // 60% of max achievable speed
                Constants.foresightConfig.maxVelocityConstraint.at(35.0));
    }
    public Path backFromGarden(){
        return line (gardenPose, startPose).constant(startPose.heading()).with(
                Constants.foresightConfig.maxPathSpeed.at(0.32), // 60% of max achievable speed
                Constants.foresightConfig.maxVelocityConstraint.at(35.0));
    }
    public Path toFarPark(){
        return line (farLaunchPose2, farParkPose).linear(farLaunchPose2.heading(), farParkPose.heading());
    }
    public Path toFarFarLaunch(){
        return line(farStartPose, farLaunchPose2).linear(farStartPose, farLaunchPose2);
    }
}
