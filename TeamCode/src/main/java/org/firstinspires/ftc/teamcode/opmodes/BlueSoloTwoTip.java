package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.SoloTwoTip;
import org.firstinspires.ftc.teamcode.misc.Alliance;

@Autonomous(preselectTeleOp = "BlueTele2P")
public class BlueSoloTwoTip extends SoloTwoTip {
    public BlueSoloTwoTip()
    {
        super(Alliance.BLUE);
    }
}
