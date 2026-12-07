package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autos.CooperativeClose;
import org.firstinspires.ftc.teamcode.misc.Alliance;

@Autonomous(preselectTeleOp = "RedTele2P")
public class CooperativeCloseRed extends CooperativeClose {
    public CooperativeCloseRed()
    {
        super(Alliance.RED);
    }
}
