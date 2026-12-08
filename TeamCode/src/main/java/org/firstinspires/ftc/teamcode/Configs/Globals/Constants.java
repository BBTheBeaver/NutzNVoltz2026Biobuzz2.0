package org.firstinspires.ftc.teamcode.Configs.Globals;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class Constants {

    // ═════════════════════════ LAUNCHER ═════════════════════════

    public static final int LAUNCHER_TARGET_VELOCITY = 1150; // 2678 RPM
    public static final int LAUNCHER_MIN_VELOCITY = 1100; // 2571 RPM


    // ═════════════════════════ INTAKE ═════════════════════════

    public static final double INTAKE_FORWARD = 1.0;
    public static final double INTAKE_REVERSE = -1.0;


    // ═════════════════════════ SERVOS ═════════════════════════

    public static final double GATE_OPEN = 0;
    public static final double GATE_CLOSE = 1;

    public static final double RAMP_DOWN = 90.0 / 300.0;
    public static final double RAMP_UP = 0.0 / 300.0;


    // ═════════════════════════ GOAL POSES ═════════════════════════

    // Goal pose [x_inches, y_inches] (Pedro field coordinates)
    // Blue alliance default — mirrored for Red in TeleOp initialize()
    public static double[] GOAL_POSE_BLUE = { 83, 47.0 }; // -50 for the other side
    public static double[] GOAL_POSE_RED = { 61.5, 47.0 }; // -50 for the other side //Return to 57 and amke vertuial goals and stuff.
    public static double[] GOAL_POSE_BLUE_SPEED = { 84, 47.0 }; // -50 for the other side
    public static double[] GOAL_POSE_RED_SPEED = { 55, 47.0 }; // -50 for the other side //Return to 57 and amke vertuial goals and stuff.

    public static double[] mirror(double[] coords) {
        return new double[]{
                2 * 70.75 - coords[0],
                2 * 70.75 - coords[1]
        };
    }

    private static final PoseFactory poseFactory = PoseFactory.degrees();
    public static final Pose RESET_GARDEN = poseFactory.of(6.75, 8.5, 270);
    public static final Pose RESET_GOAL = poseFactory.of(37, 70.5, 0);
    public static final Pose RESET_TOP = poseFactory.of(6.75, 133, 270);


    // ═════════════════════════ LAUNCH ZONES ═════════════════════════

    public static double[] redLaunchZone1 = {
            22.53, 141.5,
            22.53, 105,
            119, 105,
            119, 141.5
    };

    public static double[] redLaunchZone2 = {
            118.97, 0,
            118.97, 30,
            22.5, 30,
            22.5, 0
    };
}