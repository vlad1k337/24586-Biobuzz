package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.CooperativeClose;
import org.firstinspires.ftc.teamcode.misc.Alliance;

@Autonomous(preselectTeleOp = "BlueTele2P")
public class CooperativeCloseBlue extends CooperativeClose {
    public CooperativeCloseBlue()
    {
        super(Alliance.BLUE);
    }
}
