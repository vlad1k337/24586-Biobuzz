package org.firstinspires.ftc.teamcode.teleops;

import static org.firstinspires.ftc.teamcode.misc.MathUtils.smooth;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.misc.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.GaslightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

@TeleOp
@Config
public class TestTele2P extends OpMode {
    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private GaslightSubsystem camera;

    private boolean headingLock = false;
    public static double kP = 1.5, kD = 0.4;

    private List<LynxModule> allHubs;

    private Pose hiveClose;
    private Pose hiveFar;

    private ElapsedTime loopTimer;
    private double currentAvgLoopMs = 0;
    private int currentLoopIter = 1;

    @Override
    public void init()
    {
        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        intake  = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        camera  = new GaslightSubsystem(hardwareMap);
        camera.start();

        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        hiveClose = new Pose(59, 52.75);
        hiveFar   = new Pose(59, 88.75);

        loopTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);

        telemetry.setMsTransmissionInterval(250);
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

            FtcDashboard dashboard = FtcDashboard.getInstance();

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Heading Error", headingError);
            packet.put("Heading Current", poseHeading);
            packet.put("Heading Target", targetHeading);
            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("Target", Math.toDegrees(targetHeading));
            telemetry.addData("Error", Math.toDegrees(headingError));
            telemetry.addData("Heading", Math.toDegrees(poseHeading));
            telemetry.addData("X", poseX);
            telemetry.addData("Y", poseY);

            PIDController headingController = new PIDController(kP, 0, kD);

            DrivePowers powers = ManualDrive.fieldCentric(
                    forward,
                    lateral,
                    headingController.calculate(targetHeading, headingError),
                    poseHeading
            );

            follower.manual(powers);
        } else {
            double turn = smooth(-0.7 * gamepad1.right_stick_x, 1.5);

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
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        double timeBeginning = loopTimer.milliseconds();

        updateDrive();

        intake.update(gamepad1, gamepad2);
        shooter.update(gamepad1, gamepad2);

        intake.updateTelemetry(telemetry);
        shooter.updateTelemetry(telemetry);

        follower.update();

        telemetry.addData("Heading Lock", headingLock);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Red tag visible", camera.canSeeApriltag(Alliance.RED));
        telemetry.addData("Blue tag visible", camera.canSeeApriltag(Alliance.BLUE));

        // pornographic materials stuff
        double loopTime = loopTimer.milliseconds() - timeBeginning;
        currentAvgLoopMs += ((loopTime - currentAvgLoopMs) / (currentLoopIter++));

        telemetry.addData("Loop ms", loopTime);
        telemetry.addData("Avg ms", currentAvgLoopMs);
        telemetry.update();

        loopTimer.reset();
    }

    @Override
    public void stop()
    {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
