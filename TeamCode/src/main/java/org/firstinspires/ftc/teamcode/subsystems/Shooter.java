package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class Shooter {
    private final CachedMotor flywheelPollen, flywheelNectar;
    public static double pkS = 0.04, pkV = 0.0003937, pkP = 0.003;
    public static double nkS = 0.054, nkV = 0.00046, nkP = 0.005;

    public static double powerThreshold = 100;
    private long atSpeedSince = -1;

    public static double POLLEN_VELOCITY = 1260;
    public static double NECTAR_VELOCITY = 1340;

    private double pollenTargetVelocity = 0;
    private double nectarTargetVelocity = 0;

    public Shooter(HardwareMap hardwareMap)
    {
        flywheelPollen = new CachedMotor(hardwareMap.get(DcMotorEx.class, "FlywheelPollen"), 0.005);
        MotorConfigurationType pollenConfig = flywheelPollen.raw().getMotorType().clone();
        pollenConfig.setAchieveableMaxRPMFraction(1.0);
        flywheelPollen.raw().setMotorType(pollenConfig);
        flywheelPollen.raw().setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        flywheelNectar = new CachedMotor(hardwareMap.get(DcMotorEx.class, "FlywheelNectar"), 0.005);
        MotorConfigurationType nectarConfig = flywheelNectar.raw().getMotorType().clone();
        nectarConfig.setAchieveableMaxRPMFraction(1.0);
        flywheelNectar.raw().setMotorType(nectarConfig);
        flywheelNectar.raw().setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheelNectar.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void update(Gamepad gamepad1, Gamepad gamepad2)
    {
        if(gamepad1.yWasPressed() || gamepad2.yWasPressed())
        {
            pollenTargetVelocity = POLLEN_VELOCITY;
            nectarTargetVelocity = NECTAR_VELOCITY;
        }

        if(gamepad1.xWasPressed() || gamepad2.xWasPressed())
        {
            pollenTargetVelocity = 0;
            nectarTargetVelocity = 0;
            flywheelPollen.setPower(0);
            flywheelNectar.setPower(0);
        }

        if(gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed())
        {
            pollenTargetVelocity += 20;
            nectarTargetVelocity += 20;
        }

        if(gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed())
        {
            pollenTargetVelocity -= 20;
            nectarTargetVelocity -= 20;
        }

        if(gamepad1.rightStickButtonWasPressed() || gamepad2.rightStickButtonWasPressed())
        {
            pollenTargetVelocity = -200;
            nectarTargetVelocity = -200;
        }

        updateFeedforward();
    }

    public void updateFeedforward()
    {
        double pollenVelocity = flywheelPollen.raw().getVelocity();
        double pollenError = pollenTargetVelocity - pollenVelocity;
        if(Math.abs(pollenError) < powerThreshold)
        {
            if(atSpeedSince < 0)
            {
                atSpeedSince = System.nanoTime();
            }
        } else {
            atSpeedSince = -1;
        }

        double pollenPower;
        if(Math.abs(pollenError) > powerThreshold)
        {
            pollenPower = pollenTargetVelocity > pollenVelocity ? 1 : 0;
        } else {
            pollenPower = (pkV * pollenTargetVelocity) + (pkP * pollenError) + pkS * Math.signum(pollenTargetVelocity);
        }
        flywheelPollen.setPower(pollenPower);

        double nectarError = nectarTargetVelocity - flywheelNectar.raw().getVelocity()  ;
        flywheelNectar.setPower((nkV * nectarTargetVelocity) + (nkP * nectarError) + nkS * Math.signum(nectarTargetVelocity));
    }

    public void updateDash()
    {
        FtcDashboard dashboard = FtcDashboard.getInstance();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Pollen Velocity", flywheelPollen.raw().getVelocity());
        packet.put("Nectar Velocity", flywheelNectar.raw().getVelocity());
        dashboard.sendTelemetryPacket(packet);
    }

    public void updateTelemetry(Telemetry telemetry)
    {
        telemetry.addData("Pollen Actual", flywheelPollen.raw().getVelocity());
        telemetry.addData("Pollen Target", pollenTargetVelocity);

        telemetry.addData("Nectar Actual", flywheelNectar.raw().getVelocity());
        telemetry.addData("Nectar Target", nectarTargetVelocity);

        telemetry.addData("Pollen Current (A)", flywheelPollen.raw().getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Nectar Current (A)", flywheelNectar.raw().getCurrent(CurrentUnit.AMPS));
    }

    public boolean atTarget() {
        // faithfully stolen from Astra Machina!
        double settleMs = 20;
        return atSpeedSince >= 0 && System.nanoTime() - atSpeedSince >= (long) (settleMs * 1e6);
    }

    public void setPollenTargetVelocity(double newVelocity)
    {
        pollenTargetVelocity = newVelocity;
    }
    public void setNectarTargetVelocity(double newVelocity) { nectarTargetVelocity = newVelocity; }

    public CommandBuilder startPollenCommand = instant(() -> setPollenTargetVelocity(POLLEN_VELOCITY));
    public CommandBuilder stopPollenCommand = instant(() -> setPollenTargetVelocity(0));
}
