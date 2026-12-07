package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.autos.OneTip;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.misc.Alliance;

@Autonomous(preselectTeleOp = "RedTele2P")
public class RedOneTip extends OneTip {
    public RedOneTip()
    {
        super(Alliance.RED);
    }
}
