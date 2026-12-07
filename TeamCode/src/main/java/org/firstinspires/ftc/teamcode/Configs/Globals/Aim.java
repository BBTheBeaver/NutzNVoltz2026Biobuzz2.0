package org.firstinspires.ftc.teamcode.Configs.Globals;

import com.pedropathing.controllers.PIDController;

public class Aim {

    // ═════════════════════════ CONSTANTS ═════════════════════════
    private final PIDController headingController = new PIDController(1.2, 0.0, 0.1);


    // ═════════════════════════ VARIABLES ═════════════════════════
    private double headingError = 0;
    private double headingLockDistanceToGoal = 0;
    private double speedDistanceToGoal = 0;
    private double angleOffset = 0;
    private double autoAngleOffset = 0;


    // ═════════════════════════ AIM UPDATE ═════════════════════════
    public double update(
            Robot robot,
            boolean headingLock,
            double[] headingGoalPose,
            double[] speedGoalPose,
            double stickTurn
    ) {
        double x = robot.follower.pose().x();
        double y = robot.follower.pose().y();

        double headingGoalX = headingGoalPose[0];
        double headingGoalY = y > 75 ? 95 : 55.0;
        double speedGoalX = speedGoalPose[0];
        double speedGoalY = y > 75 ? 95 : 47;

        // Distance used for flywheel speed interpolation
        speedDistanceToGoal = Math.hypot(speedGoalX - x, speedGoalY - y);

        // Virtual target for moving-shot heading lead
        double tof = 0.5;
        double vgx = headingGoalX - robot.follower.velocity().vx * tof;
        double vgy = headingGoalY - robot.follower.velocity().vy * tof;

        double dx = vgx - x; // robot to virtual heading goal
        double dy = vgy - y;
        headingLockDistanceToGoal = Math.hypot(dx, dy);

        if (!headingLock) {
            headingError = 0;
            return stickTurn;
        }

        double kV = -0.75; // tune sign/magnitude while strafing
        double denom = dx * dx + dy * dy;
        double headingVelFF = denom > 1e-6
                ? (dx * robot.follower.velocity().vy - dy * robot.follower.velocity().vx) / denom
                : 0;

        headingError = normalizeAngle(Math.atan2(dy, dx) + Math.PI - robot.follower.pose().heading() + angleOffset + autoAngleOffset);

        if (Math.abs(headingError) < Math.toRadians(1)) {
            return 0;
        }

        return headingController.calculate(0, headingError) + kV * headingVelFF;
    }


    // ═════════════════════════ GETTERS ═════════════════════════
    public double getHeadingDistanceToGoal() {
        return headingLockDistanceToGoal;
    }

    public double getSpeedDistanceToGoal() {
        return speedDistanceToGoal;
    }

    public double getDistanceToGoal() {
        return speedDistanceToGoal;
    }

    public double getHeadingError() {
        return headingError;
    }

    public void setAngleOffset(int x) {
        angleOffset = Math.toRadians(x);
    }

    public void setAutoAngleOffset(int x) {
        autoAngleOffset = Math.toRadians(x);
    }


    // ═════════════════════════ HELPER METHODS ═════════════════════════
    private static double normalizeAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}