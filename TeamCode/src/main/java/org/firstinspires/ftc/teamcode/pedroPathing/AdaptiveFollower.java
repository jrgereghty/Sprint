package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.control.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicReference;

public class AdaptiveFollower {
    public final Follower follower;
    private final NeuralTuner tuner;
    private final ConcurrentLinkedQueue<TrainingSample> buffer = new ConcurrentLinkedQueue<>();
    private final AtomicReference<PIDFCoefficients> suggestedPID = new AtomicReference<>(null);
    private boolean isTraining = true;
    private double prevError = 0;

    public AdaptiveFollower(HardwareMap hardwareMap) {
        this.follower = Constants.createFollower(hardwareMap);
        this.tuner = new NeuralTuner(8, 12, 3); // Light MLP

        // Background Learner Thread
        Thread trainingThread = new Thread(() -> {
            while (!Thread.interrupted()) {
                if (buffer.size() >= 32) {
                    for (int i = 0; i < 32; i++) {
                        TrainingSample s = buffer.poll();
                        if (s == null) continue;

                        // Heuristic: If error > 1.0, suggest increasing P
                        double targetDP = (Math.abs(s.error) > 1.0)? 0.01 : -0.001;
                        double targetDD = (Math.abs(s.velocity) > 20 && Math.abs(s.error) < 0.5)? 0.005 : 0;

                        tuner.train(s.toNormalizedArray(), new double[] {targetDP, 0, targetDD});
                    }

                    // After training, suggest new gains based on current state
                    double[] adjustments = tuner.predict(new double[] {0.1, 0, 0, 0.5, 0.5, 0.2, 0, 0});
                    PIDFCoefficients current = follower.constants.coefficientsTranslationalPIDF;
                    PIDFCoefficients next = new PIDFCoefficients(
                            current.P + adjustments[0] * 0.01,
                            current.I + adjustments[1] * 0.001,
                            current.D + adjustments[2] * 0.005,
                            current.F
                    );
                    suggestedPID.set(SafetyBounds.clamp(next));
                }
                try { Thread.sleep(50); } catch (InterruptedException e) { break; }
            }
        });
        trainingThread.setPriority(Thread.MIN_PRIORITY);
        trainingThread.start();
    }

    public void update() {
        follower.update();

        // Live update if tuner has a suggestion
        PIDFCoefficients next = suggestedPID.getAndSet(null);
        if (next!= null) follower.constants.coefficientsTranslationalPIDF = next;

        // Data Collection (Observer)
        double currentError = follower.getTranslationalError().getMagnitude();
        double velocity = follower.getVelocity().getMagnitude();

        if (velocity > 1.0 || currentError > 0.5) {
            buffer.add(new TrainingSample(
                    currentError, (currentError - prevError), 0,
                    0.5, velocity, // Simplified for code sample
                    follower.constants.coefficientsTranslationalPIDF.P,
                    follower.constants.coefficientsTranslationalPIDF.I,
                    follower.constants.coefficientsTranslationalPIDF.D
            ));
        }
        prevError = currentError;
    }
}
