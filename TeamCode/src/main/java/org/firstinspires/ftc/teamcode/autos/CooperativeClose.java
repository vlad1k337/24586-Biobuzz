package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.misc.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.GaslightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class CooperativeClose extends OpMode {
    private final Alliance alliance;

    private Follower follower;

    private Shooter shooter;
    private Intake intake;
    private GaslightSubsystem camera;

    private PoseVault poses;

    public CooperativeClose(Alliance alliance)
    {
        this.alliance = alliance;
    }

    private Command shoot4()
    {
        return sequential(
                intake.stopCommand,
                shooter.startPollenCommand,
                intake.openGateCommand,
                waitMs(1000),
                intake.startCommand,

                waitMs(2000),
                shooter.stopPollenCommand,

                intake.stopCommand,
                intake.closeGateCommand
        );
    }

    private Command autoRoutine()
    {
        return sequential(
                // shoot preload
                intake.closeGateCommand,
                intake.flowerUpCommand,
                shoot4(),

                // intake garden
                intake.startCommand,
                deadline(
                        waitMs(3500),
                        parallel(
                                follow(follower, poses.pickGarden),
                                waitMs(2500)
                        )
                ),
                intake.stopCommand,

                // shoot garden
                follow(follower, poses.gardenToShootClose),
                waitMs(1000),

                waitUntil(
                        () -> camera.canSeeApriltag(alliance)
                ).raceWith(
                        waitMs(15000)
                ),

                conditional(
                        () -> camera.canSeeApriltag(alliance),

                        // teammate tipped :)
                        sequential(
                                // shoot garden
                                waitMs(500),
                                shoot4(),

                                // pck up flower
                                intake.startCommand,
                                intake.flowerDownCommand,
                                follow(follower, poses.startToIntakeCloseFlower),
                                waitMs(500),
                                deadline(
                                        waitMs(1000),
                                        follow(follower, poses.intakeCloseFlower)
                                ),
                                waitMs(1500),
                                intake.stopCommand,

                                intake.flowerUpCommand,
                                // shoot flower
                                follow(follower, poses.shootCloseFlower),
                                shoot4()
                        ),

                        // race timed out, still didn't tip :(
                        sequential(
                                // do nothing
                        )
                ),

                // finish with parking
                follow(follower, poses.parkFromStart)
        );
    }

    @Override
    public void init()
    {
        Scheduler.reset();

        poses = new PoseVault(alliance);

        follower = Constants.create(hardwareMap);
        follower.setPose(poses.startPose);
        follower.update();

        shooter = new Shooter(hardwareMap);
        intake  = new Intake(hardwareMap);
        camera  = new GaslightSubsystem(hardwareMap);
        camera.start();
    }

    @Override
    public void start()
    {
        schedule(autoRoutine());
    }

    @Override
    public void loop()
    {
        shooter.updateFeedforward();
        follower.update();

        Scheduler.execute();
    }

    @Override
    public void stop()
    {
        camera.stop();
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
