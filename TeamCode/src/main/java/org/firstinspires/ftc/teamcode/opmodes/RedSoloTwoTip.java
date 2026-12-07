package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.SoloTwoTip;
import org.firstinspires.ftc.teamcode.misc.Alliance;

@Autonomous(preselectTeleOp = "RedTele2P")
public class RedSoloTwoTip extends SoloTwoTip {
    public RedSoloTwoTip()
    {
        super(Alliance.RED);
    }
}
