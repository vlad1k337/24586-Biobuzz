package org.firstinspires.ftc.teamcode.misc;

import org.apache.commons.math3.util.FastMath;

public class MathUtils {
    public static double smooth(double input, double p)
    {
        // don't question cuh (this is a normalized exponential function, shifted down by 1)
        // our driver fw it therefore we keep it
        return FastMath.signum(input)*((FastMath.exp(p*FastMath.abs(input)) - 1)/(FastMath.exp(p) - 1));
    }
}
