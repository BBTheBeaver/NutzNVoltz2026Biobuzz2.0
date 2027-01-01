package org.firstinspires.ftc.teamcode.Configs.Helper;

import com.qualcomm.robotcore.util.Range;

public class VelocityController {

    // Low-pass filter strength for the measured velocity (1 = no filtering, lower = smoother)
    public static final double VELOCITY_FILTER_ALPHA = 0.5;

    public double kS, kV, kP, kI, kD;

    // Max power the integral term can contribute (anti-windup)
    private final double integralLimit = 0.25;

    private double integral = 0;
    private double lastMeasured = 0;
    private long lastNanos = 0;
    private boolean first = true;

    public VelocityController(double kS, double kV, double kP, double kI, double kD) {
        setCoefficients(kS, kV, kP, kI, kD);
    }

    public void setCoefficients(double kS, double kV, double kP, double kI, double kD) {
        this.kS = kS;
        this.kV = kV;
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
    }

    public void reset() {
        integral = 0;
        first = true;
    }

    public double calculate(double target, double measured) {
        if (target <= 0) {
            reset();
            return 0;
        }

        long now = System.nanoTime();
        double dt = first ? 0.02 : (now - lastNanos) / 1e9;
        dt = Range.clip(dt, 0.001, 0.1);
        lastNanos = now;

        double error = target - measured;

        // Derivative on the measurement so changing the target doesn't cause a kick
        double derivative = first ? 0 : -(measured - lastMeasured) / dt;
        lastMeasured = measured;
        first = false;

        integral = Range.clip(integral + kI * error * dt, -integralLimit, integralLimit);

        double power = kS + kV * target + kP * error + integral + kD * derivative;
        return Range.clip(power, 0, 1);
    }
}