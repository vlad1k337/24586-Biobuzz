package org.firstinspires.ftc.teamcode.misc;

public class MathUtils {
    public static double smooth(double input, double p)
    {
        // don't question cuh (this is a normalized exponential function, shifted down by 1)
        // our driver fw it therefore we keep it
        return Math.signum(input)*
                (Math.expm1(p*Math.abs(input))/Math.expm1(p));
    }
}
