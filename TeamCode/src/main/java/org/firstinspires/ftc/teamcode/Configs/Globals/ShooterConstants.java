package org.firstinspires.ftc.teamcode.Configs.Globals;

public class ShooterConstants {

    // Paired by index: DISTANCES[i] maps to SPEEDS[i] (sorted smallest to largest distance)
    private static final double[] DISTANCES = {38, 43, 48, 53};
    private static final double[] SPEEDS   = {655, 675, 695, 700}; // replace with your tested values

    private static final double D_MIN = 10;     // smallest distance you'll shoot from
    private static final double D_MAX = 80;
    private static final double MIN_SPEED = 0;  // placeholders, use your tested values
    private static final double MAX_SPEED = 5000;

    // Calculates flywheel speed using index-paired linear interpolation instead of regression
    public static double flywheelSpeed(double distance) {
        double clampedDistance = clamp(distance, D_MIN, D_MAX);
        double speed = interpolateByIndex(clampedDistance, DISTANCES, SPEEDS);
        return clamp(speed, MIN_SPEED, MAX_SPEED);
    }

    public static double interpolateByIndex(double currentDistance, double[] distances, double[] speeds) {
        if (distances == null || speeds == null || distances.length == 0 || distances.length != speeds.length) {
            return 0.0;
        }

        int last = distances.length - 1;

        if (currentDistance <= distances[0]) {
            return speeds[0];
        }

        if (currentDistance >= distances[last]) {
            return speeds[last];
        }

        for (int i = 0; i < last; i++) {
            double d0 = distances[i];
            double d1 = distances[i + 1];

            if (currentDistance >= d0 && currentDistance <= d1) {
                if (d1 == d0) {
                    return speeds[i];
                }
                double t = (currentDistance - d0) / (d1 - d0);
                return speeds[i] + t * (speeds[i + 1] - speeds[i]);
            }
        }

        return speeds[last];
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public static double ballFlightTime(double distance) {
        double x = clamp(distance, D_MIN, D_MAX);
        return (((8.06981e-7 * x + 0.000156793) * x - 0.01136) * x + 0.38197) * x - 4.37576;
    }
}