package org.firstinspires.ftc.teamcode.teleops;

import static org.firstinspires.ftc.teamcode.misc.MathUtils.smooth;

import com.pedropathing.controllers.PIDController;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.apache.commons.math3.util.FastMath;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.misc.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

public class Tele2P extends OpMode {
    private final Alliance alliance;

    private Follower follower;
    private Intake intake;
    private Shooter shooter;

    private PIDController headingController;
    private boolean headingLock = false;

    private LynxModule[] allHubs;

    private double hiveX;
    private ElapsedTime loopTimer;

    public Tele2P(Alliance alliance)
    {
        this.alliance = alliance;
    }

    @Override
    public void init()
    {
        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        headingController = new PIDController(1.5, 0, 0.1);

        intake  = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

        allHubs = hardwareMap.getAll(LynxModule.class).toArray(new LynxModule[0]);

        for (LynxModule allHub : allHubs) {
            allHub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        hiveX = alliance == Alliance.RED ? 59 : 83;
        loopTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
        telemetry.setMsTransmissionInterval(2500);
    }

    public void updateDrive()
    {
        if(gamepad1.leftStickButtonWasPressed())
        {
            headingLock = !headingLock;
        }

        double forward = smooth(-gamepad1.left_stick_y, 2.2);
        double lateral = smooth(-gamepad1.left_stick_x, 2.2);

        if(headingLock)
        {
            double poseX = follower.pose().x();
            double poseY = follower.pose().y();
            double poseHeading = follower.pose().heading();

            double targetHeading;
            if(poseY < 70.75)
            {
                double hiveCloseY = 52.75;
                targetHeading = FastMath.atan2(
                        hiveCloseY - poseY,
                        hiveX - poseX) + Math.PI;
            } else {
                double hiveFarY = 88.75;
                targetHeading = FastMath.atan2(
                        hiveFarY - poseY,
                        hiveX - poseX) + Math.PI;

            }
            double headingError  = AngleUnit.normalizeRadians(targetHeading - poseHeading);

            follower.manual(
                    forward,
                    lateral,
                    headingController.calculate(targetHeading, headingError)
            );
        } else {
            double turn = smooth(-0.67 * gamepad1.right_stick_x, 1.5);

            follower.manual(
                    forward,
                    lateral,
                    turn
            );
        }
    }

    @Override
    public void loop()
    {
        double timeBeginning = loopTimer.milliseconds();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        updateDrive();

        intake.update(gamepad1, gamepad2);
        shooter.update(gamepad1, gamepad2);
        follower.update();

        double loopTime = loopTimer.milliseconds() - timeBeginning;
        loopTimer.reset();

        telemetry.addData("Loop ms", loopTime);
        telemetry.update();
    }

    @Override
    public void stop()
    {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
