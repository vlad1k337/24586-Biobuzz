package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.misc.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class PoseVault {

    public Pose startPose;
    public Pose endPose;

    public Pose startPosePark;
    public Pose parkControl;
    public Pose endPosePark;

    public Pose garden;
    public Pose shootFar;
    public Pose shootFarAngled;

    public Pose flowerFarReady;
    public Pose flowerFarHalfway;
    public Pose flowerFarPickUp;

    public Pose flowerCloseReady;
    public Pose flowerClosePickUp;

    public Path parkFromStart;
    public Path pickGarden;

    public Path gardenToShootClose;
    public Path gardenToShootFar;
    public Path gardenToShootFarAngled;

    public Path moveToShootFar;
    public Path parkFromFar;
    public Path parkFromFarAngled;

    public Path angledToIntakeFarFlower;
    public Path startToIntakeFarFlower;
    public Path intakeFarFlower;
    public Path shootFarFlower;
    public Path shootFarFlowerAngled;

    public Path startToIntakeCloseFlower;
    public Path angledToIntakeCloseFlower;
    public Path intakeCloseFlower;
    public Path shootCloseFlower;
    public Path shootCloseFlowerAngled;

    public Pose startPoseFar;
    public Path farStartToShoot;

    public PoseVault(Alliance alliance) {
        PoseFactory poseFactory;

        if (alliance == Alliance.RED) {
            poseFactory = PoseFactory.degrees();
        } else {
            poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);
        }

        startPose = poseFactory.of(58, 8, 270);
        startPoseFar = poseFactory.of(59, 133, 90);
        endPose = poseFactory.of(15, 120, 0);

        startPosePark = poseFactory.of(36, 133, 270);
        parkControl = poseFactory.of(30, 30, 0);
        endPosePark = poseFactory.of(15, 120, 0);

        garden = poseFactory.of(8, 8, 270);
        shootFar = poseFactory.of(59, 130, 90);
        shootFarAngled = poseFactory.of(34, 129, 125);

        flowerFarReady  = poseFactory.of(47, 105, 90);
        flowerFarHalfway = poseFactory.of(47, 120, 90);
        flowerFarPickUp = poseFactory.of(47, 130, 90);

        flowerCloseReady = poseFactory.of(31, 47, 180);
        flowerClosePickUp = poseFactory.of(8, 47, 180);

        parkFromStart = curve(startPose, parkControl, endPose).linear(startPose, endPose);
        parkFromFarAngled = line(shootFarAngled, endPose).linear(shootFarAngled, endPose);
        pickGarden = curve(startPose, poseFactory.of(25, 51, 0), garden).linear(startPose, garden);

        gardenToShootClose = curve(garden, poseFactory.of(25, 51, 0), startPose).linear(garden, startPose);
        gardenToShootFar  = curve(garden, poseFactory.of(28, 107, 0), shootFar).linear(garden, shootFar);
        gardenToShootFarAngled = line(garden, shootFarAngled).linear(garden, shootFarAngled);

        moveToShootFar = curve(startPose, poseFactory.of(71, 71, 0), shootFar).heading(
                Interpolator.piecewise()
                        .until(0.9, Interpolator.tangent.reverse())
                        .until(1, Interpolator.linear(startPose, shootFar))
        );

        parkFromFar = curve(shootFar, poseFactory.of(61, 108, 0), endPose).linear(shootFar, endPose);

        angledToIntakeFarFlower = line(shootFarAngled, flowerFarReady).linear(shootFarAngled, flowerFarReady);
        startToIntakeFarFlower = line(shootFar, flowerFarReady).linear(shootFar, flowerFarReady);
        intakeFarFlower = line(flowerFarReady, flowerFarPickUp).linear(flowerFarReady, flowerFarPickUp).with(Constants.foresightConfig.brakeAtEnd.at(false));
        shootFarFlower = Paths.path(
                line(flowerFarPickUp, flowerFarReady).linear(flowerFarPickUp, flowerFarReady),
                line(flowerFarReady, shootFar).linear(flowerFarReady, shootFar)
        );
        shootFarFlowerAngled = Paths.path(
                line(flowerFarPickUp, flowerFarHalfway).linear(flowerFarPickUp, flowerFarHalfway),
                line(flowerFarHalfway, shootFarAngled).linear(flowerFarHalfway, shootFarAngled)
        );

        angledToIntakeCloseFlower = line(shootFarAngled, flowerCloseReady).linear(shootFarAngled, flowerCloseReady);
        startToIntakeCloseFlower = line(startPose, flowerCloseReady).linear(startPose, flowerCloseReady);
        intakeCloseFlower = line(flowerCloseReady, flowerClosePickUp).linear(flowerCloseReady, flowerClosePickUp).with(Constants.foresightConfig.brakeAtEnd.at(false));
        shootCloseFlower = Paths.path(
                line(flowerClosePickUp, flowerCloseReady).linear(flowerClosePickUp, flowerCloseReady),
                line(flowerCloseReady, startPose).linear(flowerCloseReady, startPose)
        );
        shootCloseFlowerAngled = Paths.path(
                line(flowerClosePickUp, flowerCloseReady).linear(flowerClosePickUp, flowerCloseReady),
                line(flowerCloseReady, shootFarAngled).linear(flowerCloseReady, shootFarAngled)
        );

        farStartToShoot = line(startPoseFar, shootFar).linear(startPoseFar, shootFar);
    }
}
