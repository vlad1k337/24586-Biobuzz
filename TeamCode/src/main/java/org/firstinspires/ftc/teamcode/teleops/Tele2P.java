package org.firstinspires.ftc.teamcode.teleops;

import static org.firstinspires.ftc.teamcode.misc.Alliance.BLUE;
import static org.firstinspires.ftc.teamcode.misc.Alliance.RED;
import static org.firstinspires.ftc.teamcode.misc.MathUtils.smooth;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.misc.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

// Remove config and ftcdashboard slop on comp day
public class Tele2P extends OpMode {
    private final Alliance alliance;

    private Follower follower;
    private Intake intake;
    private Shooter shooter;

    private PIDController headingController;
    private boolean headingLock = false;

    private LynxModule[] allHubs;

    private ElapsedTime loopTimer;
    private Pose hiveClose, hiveFar;

    public static double redCloseX = 57.5, redCloseY = 53.5;
    public static double redFarX   = 57.5, redFarY = 86;

    public static double blueCloseX = 85, blueCloseY = 53.5;
    public static double blueFarX   = 85, blueFarY = 85;

    public Tele2P(Alliance alliance)
    {
        this.alliance = alliance;
    }

    @Override
    public void init()
    {
        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        headingController = new PIDController(1.3, 0, 0.1);

        intake  = new Intake(hardwareMap);
        intake.flowerUp();
        intake.closeGate();
        shooter = new Shooter(hardwareMap);

        allHubs = hardwareMap.getAll(LynxModule.class).toArray(new LynxModule[0]);

        for (LynxModule allHub : allHubs) {
            allHub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        if(alliance == RED)
        {
            hiveClose = new Pose(redCloseX, redCloseY);
            hiveFar   = new Pose(redFarX, redFarY);
        } else {
            hiveClose = new Pose(blueCloseX, blueCloseY);
            hiveFar   = new Pose(blueFarX, blueFarY);
        }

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
                targetHeading = Math.atan2(
                        hiveClose.y() - poseY,
                        hiveClose.x() - poseX) + Math.PI;
            } else {
                targetHeading = Math.atan2(
                        hiveFar.y() - poseY,
                        hiveFar.x() - poseX) + Math.PI;

            }
            double headingError  = AngleUnit.normalizeRadians(targetHeading - poseHeading);

            // reverse driving when standing on blue side
            if(alliance == BLUE)
            {
                forward *= -1;
                lateral *= -1;
            }

            DrivePowers powers = ManualDrive.fieldCentric(
                    forward,
                    lateral,
                    headingController.calculate(targetHeading, headingError),
                    poseHeading
            );

            follower.manual(powers);
        } else {
            double turn = smooth(-0.8 * gamepad1.right_stick_x, 1.5);

            ManualDrive.driveOrHold(
                    follower,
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
