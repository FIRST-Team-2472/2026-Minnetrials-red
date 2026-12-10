package frc.robot;

import edu.wpi.first.math.MathUtil;

public class AccelLimiter {
    double maxIncrease;
    double maxDecrease;
    double previousOutput = 0;

    public AccelLimiter(double maxIncrease, double maxDecrease) {
        this.maxIncrease = maxIncrease;
        this.maxDecrease = maxDecrease;
    }

    public double calculate(double wantedDrive) {
        double delta = 0;
        delta = wantedDrive - previousOutput;

        delta = MathUtil.clamp(delta, -maxDecrease, maxIncrease);

        previousOutput += delta;
        return previousOutput;
    }
}