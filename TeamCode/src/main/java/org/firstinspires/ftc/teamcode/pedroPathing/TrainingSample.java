package org.firstinspires.ftc.teamcode.pedroPathing;

public class TrainingSample {
    public final double error;
    public final double dError;
    public final double iError;
    public final double output;
    public final double velocity;
    public final double kp, ki, kd;

    public TrainingSample(double error, double dError, double iError, double output,
                          double velocity, double kp, double ki, double kd) {
        this.error = error;
        this.dError = dError;
        this.iError = iError;
        this.output = output;
        this.velocity = velocity;
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
    }

    /**
     * Normalizes data into a [-1, 1] or  range for the neural network.
     */
    public double[] toNormalizedArray() {
        return new double[] {
            error / 10.0,      // Assume 10 inch max tracking error
            dError / 5.0,      // Rate of change
            iError / 50.0,     // Accumulated bias
            output,            // Already [-1, 1]
            velocity / 60.0,   // Assume 60 in/s max velocity
            kp / 0.5,          // Normalized to max safe P
            ki / 0.1,
            kd / 0.1
        };
    }
}
