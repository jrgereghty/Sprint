package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.PIDFCoefficients;

public class SafetyBounds {
    public static final double MIN_P = 0.01, MAX_P = 0.4;
    public static final double MIN_I = 0.00, MAX_I = 0.05;
    public static final double MIN_D = 0.00, MAX_D = 0.1;

    public static PIDFCoefficients clamp(PIDFCoefficients input) {
        return new PIDFCoefficients(
                Math.max(MIN_P, Math.min(input.P, MAX_P)),
                Math.max(MIN_I, Math.min(input.I, MAX_I)),
                Math.max(MIN_D, Math.min(input.D, MAX_D)),
                input.F
        );
    }
}
