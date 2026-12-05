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
    private final Pose parkPose, startPose, launchPose, flowerAprPose, flowerCollectPose, gardenPose, farLaunchPose, flowerAprPose2, flowerCollectPose2;








    public Paths(Alliance alliance){
        this.alliance = alliance;
        if (alliance==  Alliance.BLUE_ALLIANCE){
        p.mirrorX(70.75);
        }
        startPose = p.of(MainTeleOp.RED_RESET_X, MainTeleOp.RED_RESET_Y, MainTeleOp.RED_RESET_HEADING_DEG);
        launchPose = p.of(62, 18, 90);
        farLaunchPose = p.of(62, 125, 90);
        flowerAprPose = p.of(25, 46, 180);
        flowerCollectPose = p.of(12.5, 46, 180);
        flowerAprPose2 = p.of(48, 118.5, 90);
        flowerCollectPose2 = p.of(48, 128, 90);
        gardenPose = p.of(10.5, MainTeleOp.RED_RESET_Y+2, 195);
        parkPose = p.of(15.5, 88, 270);





    }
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
        return path(line(launchPose, farLaunchPose).linear(launchPose, farLaunchPose).with(Constants.foresightConfig.brakeAggression.at(0.8)), line(farLaunchPose, flowerAprPose2).linear(farLaunchPose, flowerAprPose2));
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
        return curve(farLaunchPose, flowerAprPose2, parkPose).linear(farLaunchPose, parkPose);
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
}
