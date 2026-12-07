package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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
                waitMs(1500),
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

                // look at the tag
                follow(follower, poses.gardenToShootClose),
                waitMs(750),

                conditional(
                        () -> camera.canSeeApriltag(alliance),

                        // still see tag, did not tip :(
                        sequential(
                                // shoot garden, 1st tip
                                shoot4(),
                                intake.flowerShieldCommand,
                                follow(follower, poses.moveToShootFar)
                        ),

                        // tipped yay :)
                        sequential(
                                // shoot garden, for 2nd tip
                                intake.flowerShieldCommand,
                                follow(follower, poses.moveToShootFar),
                                shoot4()
                        )
                ),

                // intake far flower
                intake.startCommand,
                intake.flowerDownCommand,
                follow(follower, poses.moveToIntakeFarFlower),
                waitMs(500),
                deadline(
                        waitMs(1000),
                        follow(follower, poses.intakeFarFlower)
                ),
                waitMs(1500),

                // shoot flower
                parallel(
                        follow(follower, poses.shootFarFlower),
                        sequential(
                                waitMs(500),
                                intake.flowerUpCommand
                        )
                ),
                shoot4(),

                // park
                follow(follower, poses.parkFromFar)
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
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
