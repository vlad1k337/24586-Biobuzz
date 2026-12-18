package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Intake {
    private final CachedMotor motor;
    private final CRServo servo;
    private final Servo gate;
    private final Servo flower;
    private final LED gateIndicator;

    final double INTAKE_POWER = 1.0, REVERSE_INTAKE_POWER = -0.5;
    final double SERVO_POWER = 1.0, REVERSE_SERVO_POWER = -1.0;

    public double FLOWER_POSITION_LOW = 0.0;

    public Intake(HardwareMap hardwareMap)
    {
        motor = new CachedMotor(hardwareMap.get(DcMotorEx.class, "MotorIntake"), 0.05);
        MotorConfigurationType secondMotorConfig = motor.raw().getMotorType().clone();
        secondMotorConfig.setAchieveableMaxRPMFraction(1.0);
        motor.raw().setMotorType(secondMotorConfig);

        servo = hardwareMap.get(CRServo.class, "ServoIntake");
        servo.setDirection(DcMotorSimple.Direction.REVERSE);

        flower = hardwareMap.get(Servo.class, "ServoFlower");
        gate = hardwareMap.get(Servo.class, "PollenGate");

        gateIndicator = hardwareMap.get(LED.class, "GateIndicator");
        // maybe i should set it to the default position here,
        // along with the gate being closed (?)
    }

    public void update(Gamepad gamepad1, Gamepad gamepad2)
    {
        if(gamepad1.aWasPressed() || gamepad2.aWasPressed())
        {
            start();
        }

        if(gamepad1.bWasPressed() || gamepad2.bWasPressed())
        {
            stop();
        }

        if(gamepad1.rightStickButtonWasPressed() || gamepad2.rightStickButtonWasPressed())
        {
            reverse();
        }

        if(gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed())
        {
            closeGate();
        }

        if(gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed())
        {
            openGate();
        }

        if(gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed())
        {
            flowerDown();
        }

        if(gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed())
        {
            flowerUp();
        }
    }

    public void updateTelemetry(Telemetry telemetry)
    {
        telemetry.addData("Range", flower.getController().getPwmStatus());
        telemetry.addData("Intake Current (A)", motor.raw().getCurrent(CurrentUnit.AMPS));
    }

    public void start()
    {
        motor.setPower(INTAKE_POWER);
        servo.setPower(SERVO_POWER);
    }

    public void reverse()
    {
        motor.setPower(REVERSE_INTAKE_POWER);
        servo.setPower(REVERSE_SERVO_POWER);
    }

    public void stop()
    {
        motor.setPower(0);
        servo.setPower(0);
    }

    public void openGate()
    {
        gate.setPosition(1.0);
        gateIndicator.enable(true);
    }
    public void closeGate()
    {
        gate.setPosition(0.0);
        gateIndicator.enable(false);
    }

    public void flowerUp() { flower.setPosition(1.0); }
    public void flowerDown() {flower.setPosition(FLOWER_POSITION_LOW); }
    public void flowerShield() {flower.setPosition(0.05);}

    public CommandBuilder startCommand = instant(this::start);
    public CommandBuilder stopCommand  = instant(this::stop);

    public CommandBuilder openGateCommand = instant(this::openGate);
    public CommandBuilder closeGateCommand = instant(this::closeGate);

    public CommandBuilder flowerDownCommand = instant(this::flowerDown);
    public CommandBuilder flowerUpCommand = instant(this::flowerUp);
    public CommandBuilder flowerShieldCommand = instant(this::flowerShield);

}
