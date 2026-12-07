package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.CooperativeFar;
import org.firstinspires.ftc.teamcode.misc.Alliance;

@Autonomous(preselectTeleOp = "BlueTele2P")
public class CooperativeFarBlue extends CooperativeFar {
    public CooperativeFarBlue()
    {
        super(Alliance.BLUE);
    }
}
