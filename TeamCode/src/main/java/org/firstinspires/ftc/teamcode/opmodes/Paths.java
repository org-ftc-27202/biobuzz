package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Paths {
    private Alliance alliance;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose, launchPose, flowerAprPose, flowerCollectPose, gardenPose, farLaunchPose;








    public Paths(Alliance alliance){
        this.alliance = alliance;
        if (alliance==  Alliance.BLUE_ALLIANCE){
        p.mirrorX(70.75);
        }
        startPose = p.of(MainTeleOp.RED_RESET_X, MainTeleOp.RED_RESET_Y, MainTeleOp.RED_RESET_HEADING_DEG);
        launchPose = p.of(59, 18, 90);
        farLaunchPose = p.of(59, 110, 90);
        flowerAprPose = p.of(25, 46, 180);
        flowerCollectPose = p.of(12, 46, 180);
        gardenPose = p.of(10.5, MainTeleOp.RED_RESET_Y+2, 195);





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
