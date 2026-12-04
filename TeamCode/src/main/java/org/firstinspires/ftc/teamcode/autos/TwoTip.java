package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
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
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class TwoTip extends OpMode {
    private final Alliance alliance;

    private Follower follower;
    private Shooter shooter;
    private Intake intake;

    private PoseVault poses;

    public TwoTip(Alliance alliance)
    {
        this.alliance = alliance;
    }

    private Command shoot4()
    {
        return sequential(
                shooter.startPollenCommand,
                intake.openGateCommand,
                waitMs(1500),
                intake.startCommand,

                waitMs(2500),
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
                follow(follower, poses.pickGarden),
                waitMs(1500),
                intake.stopCommand,

                // shoot garden
                follow(follower, poses.gardenToShootFar),
                shoot4(),

                // intake flower
                intake.startCommand,
                intake.flowerDownCommand,
                follow(follower, poses.moveToIntakeFlower),
                waitMs(500),
                deadline(
                        waitMs(1000),
                        follow(follower, poses.intakeFarFlower)
                ),
                waitMs(1500),
                intake.stopCommand,

                // shoot flower
                follow(follower, poses.shootFarFlower),
                shoot4(),

                // park
                parallel(
                        follow(follower, poses.parkFromFar),
                        intake.flowerUpCommand
                )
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
