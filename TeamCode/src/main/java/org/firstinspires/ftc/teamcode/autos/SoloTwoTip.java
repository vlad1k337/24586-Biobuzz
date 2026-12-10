package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.misc.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.GaslightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class SoloTwoTip extends OpMode {
    private final Alliance alliance;

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private GaslightSubsystem camera;

    private PoseVault poses;

    public SoloTwoTip(Alliance alliance)
    {
        this.alliance = alliance;
    }

    private Command shoot4()
    {
        return sequential(
                intake.stopCommand,
                shooter.startPollenCommand,
                intake.openGateCommand,
                waitUntil(() -> shooter.atTarget()),
                intake.startCommand,

                waitMs(1750),
                shooter.stopPollenCommand,

                intake.stopCommand,
                intake.closeGateCommand
        );
    }

    private Command autoRoutine()
    {
        return sequential(
                // shoot preloads
                intake.flowerUpCommand,
                intake.closeGateCommand,
                shoot4(),

                // intake garden
                intake.startCommand,
                deadline(
                        waitMs(3000),
                        parallel(
                                follow(follower, poses.pickGarden),
                                waitMs(2000)
                        )
                ),
                intake.stopCommand,

                // shoot garden
                follow(follower, poses.gardenToShootFarAngled),
                shoot4(),

                // intake far flower
                intake.startCommand,
                intake.flowerDownCommand,
                follow(follower, poses.angledToIntakeFarFlower),
                deadline(
                        waitMs(1000),
                        follow(follower, poses.intakeFarFlower)
                ),
                waitMs(1500),

                // shoot far flower
                parallel(
                        follow(follower, poses.shootFarFlowerAngled),
                        sequential(
                                // wait until robot drives out of the flower
                                waitMs(500),
                                intake.flowerUpCommand
                        )
                ),
                shoot4(),

                // intake close flower
                intake.startCommand,
                intake.flowerDownCommand,
                follow(follower, poses.angledToIntakeCloseFlower),
                deadline(
                        waitMs(1000),
                        follow(follower, poses.intakeCloseFlower)
                ),
                waitMs(1000),

                // move to shoot close flower
                parallel(
                        deadline(
                                waitMs(4500),
                                follow(follower, poses.shootCloseFlowerAngled)
                        ),
                        sequential(
                                waitMs(500),
                                intake.flowerUpCommand
                        )
                ),

                waitMs(500),
                conditional(
                        () -> camera.canSeeApriltag(alliance),

                        // can still see the tag, shoot close flower
                        shoot4(),

                        // can't see the flower, save the flower for teleop
                        sequential(
                                // do nothing !
                        )
                ),

                // park
                follow(follower, poses.parkFromFarAngled)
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
