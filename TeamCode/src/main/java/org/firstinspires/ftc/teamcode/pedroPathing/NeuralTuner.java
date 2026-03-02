package org.firstinspires.ftc.teamcode.pedroPathing;

import java.util.Random;

/**
 * A lightweight 3-layer Multi-Layer Perceptron (MLP) for on-device PID adjustment.
 */
public class NeuralTuner {
    private final int inputSize, hiddenSize, outputSize;
    private final double[][] w1, w2; // Weights
    private final double[] b1, b2;   // Biases
    private double learningRate = 0.005;

    public NeuralTuner(int inputSize, int hiddenSize, int outputSize) {
        this.inputSize = inputSize;
        this.hiddenSize = hiddenSize;
        this.outputSize = outputSize;

        w1 = new double[inputSize][hiddenSize];
        w2 = new double[hiddenSize][outputSize];
        b1 = new double[hiddenSize];
        b2 = new double[outputSize];

        Random rand = new Random();
        for (int i = 0; i < inputSize; i++)
            for (int j = 0; j < hiddenSize; j++) w1[i][j] = rand.nextGaussian() * 0.1;
        for (int i = 0; i < hiddenSize; i++)
            for (int j = 0; j < outputSize; j++) w2[i][j] = rand.nextGaussian() * 0.1;
    }

    private double sigmoid(double x) { return 1.0 / (1.0 + Math.exp(-x)); }
    private double sigmoidDeriv(double x) { return x * (1.0 - x); }
    private double tanhDeriv(double x) { return 1.0 - (x * x); }

    public double[] predict(double[] inputs) {
        double[] hidden = new double[hiddenSize];
        for (int j = 0; j < hiddenSize; j++) {
            double sum = b1[j];
            for (int i = 0; i < inputSize; i++) sum += inputs[i] * w1[i][j];
            hidden[j] = sigmoid(sum);
        }

        double[] output = new double[outputSize];
        for (int k = 0; k < outputSize; k++) {
            double sum = b2[k];
            for (int j = 0; j < hiddenSize; j++) sum += hidden[j] * w2[j][k];
            output[k] = Math.tanh(sum); // range [-1, 1]
        }
        return output;
    }

    public void train(double[] inputs, double[] targets) {
        // Forward pass with activation storage
        double[] hidden = new double[hiddenSize];
        for (int j = 0; j < hiddenSize; j++) {
            double sum = b1[j];
            for (int i = 0; i < inputSize; i++) sum += inputs[i] * w1[i][j];
            hidden[j] = sigmoid(sum);
        }

        double[] outputs = new double[outputSize];
        for (int k = 0; k < outputSize; k++) {
            double sum = b2[k];
            for (int j = 0; j < hiddenSize; j++) sum += hidden[j] * w2[j][k];
            outputs[k] = Math.tanh(sum);
        }

        // Backpropagation
        double[] outGradients = new double[outputSize];
        for (int k = 0; k < outputSize; k++) {
            outGradients[k] = (targets[k] - outputs[k]) * tanhDeriv(outputs[k]);
        }

        double[] hiddenGradients = new double[hiddenSize];
        for (int j = 0; j < hiddenSize; j++) {
            double error = 0;
            for (int k = 0; k < outputSize; k++) error += outGradients[k] * w2[j][k];
            hiddenGradients[j] = error * sigmoidDeriv(hidden[j]);
        }

        // Weight updates
        for (int k = 0; k < outputSize; k++) {
            b2[k] += learningRate * outGradients[k];
            for (int j = 0; j < hiddenSize; j++) w2[j][k] += learningRate * outGradients[k] * hidden[j];
        }
        for (int j = 0; j < hiddenSize; j++) {
            b1[j] += learningRate * hiddenGradients[j];
            for (int i = 0; i < inputSize; i++) w1[i][j] += learningRate * hiddenGradients[j] * inputs[i];
        }
    }
}