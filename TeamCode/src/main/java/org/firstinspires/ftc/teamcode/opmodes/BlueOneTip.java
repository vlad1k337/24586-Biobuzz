package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.autos.OneTip;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.misc.Alliance;

@Autonomous(preselectTeleOp = "BlueTele2P")
public class BlueOneTip extends OneTip {
    public BlueOneTip()
    {
        super(Alliance.BLUE);
    }
}
