
package org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;

public class Turret {

    // ───────────────────────── Subsystem Variables ─────────────────────────
    private final Servo left;
    private final Servo right;

    private double distanceToGoal = 0;
    private double virtualGoalX = 0;
    private double virtualGoalY = 0;
    private double turretAngleDeg = 0;
    private double headingError = 0;
    private double headingLockDistanceToGoal = 0;
    private double speedDistanceToGoal = 0;


    // ───────────────────────── Gear Constants ─────────────────────────
    private static final double TURRET_SERVO_GEAR_TEETH = 40;
    private static final double TURRET_SHAFT_INPUT_GEAR_TEETH = 20;
    private static final double TURRET_SHAFT_OUTPUT_GEAR_TEETH = 62;
    private static final double TURRET_RING_GEAR_TEETH = 160;


    // ───────────────────────── Calibration Constants ─────────────────────────
    private static final double SERVO_TRAVEL_DEG = 320;
    private static final double CENTER_DEG = 0;
    private static final double CENTER_POSITION = 0.5;

    // Set to 180 if turret 0 deg points at the REAR of the robot. Test with the robot standing still.
    private static final double TURRET_ZERO_OFFSET_DEG = 0;
    // Manually set the offset in the teleop
    private double TURRET_ANGLE_OFFSET = 0;

    // Ball flight time in seconds (tune this, or replace with a distance-based fit)
    private static final double BALL_FLIGHT_TIME = 0.5;


    // ───────────────────────── Calculated Constants ─────────────────────────
    // Calculate turret rotation from servo rotation
    private static final double DEG_PER_SERVO_DEG =
            (TURRET_SERVO_GEAR_TEETH / TURRET_SHAFT_INPUT_GEAR_TEETH)
                    * (TURRET_SHAFT_OUTPUT_GEAR_TEETH / TURRET_RING_GEAR_TEETH);

    private static final double TURRET_TRAVEL_DEG = SERVO_TRAVEL_DEG * DEG_PER_SERVO_DEG;
    private static final double POSITION_PER_DEG = 1.0 / TURRET_TRAVEL_DEG;


    // ═════════════════════════ CONSTRUCTOR ═════════════════════════
    public Turret(Servo left, Servo right) {
        this.left = left;
        this.right = right;
    }


    // ═════════════════════════ UPDATE ═════════════════════════
    // Call every loop. Works out the virtual goal, shooting distance, and turret angle.
    public void update(Robot robot, double[] headingGoalPose, double[] speedGoalPose) {
        double x = robot.follower.pose().x();
        double y = robot.follower.pose().y();
        double heading = robot.follower.pose().heading();

        double headingGoalX = headingGoalPose[0];
        double headingGoalY = y > 75 ? 95 : 55.0;
        double speedGoalX = speedGoalPose[0];
        double speedGoalY = y > 75 ? 95 : 47;

        speedDistanceToGoal = Math.hypot(speedGoalX - x, speedGoalY - y);

        double tof = 0.5;
        double vgx = headingGoalX - robot.follower.velocity().vx * tof;
        double vgy = headingGoalY - robot.follower.velocity().vy * tof;

        double dx = vgx - x;
        double dy = vgy - y;

        headingLockDistanceToGoal = Math.hypot(virtualGoalX - x, virtualGoalY - y);

        turretAngleDeg = normalizeDeg(bearingToGoal(dx, dy, heading, virtualGoalX, virtualGoalY) + TURRET_ANGLE_OFFSET);
        aimAt(turretAngleDeg);
    }


    // ═════════════════════════ AIMING METHODS ═════════════════════════
    // Calculates the turret angle toward a field target
    public static double bearingToGoal(double dx, double dy, double headingRad, double goalX, double goalY) {
        double fieldBearingDeg = Math.toDegrees(Math.atan2(dy, dx));

        return normalizeDeg(fieldBearingDeg - Math.toDegrees(headingRad) + TURRET_ZERO_OFFSET_DEG);
    }

    // Moves the turret to the target angle
    public void aimAt(double targetDeg) {
        double position = CENTER_POSITION + (targetDeg - CENTER_DEG) * POSITION_PER_DEG;
        position = Range.clip(position, 0, 1);

        left.setPosition(position);
        right.setPosition(position);
    }


    // ═════════════════════════ GETTERS ═════════════════════════
    public double getHeadingDistanceToGoal() {
        return headingLockDistanceToGoal;
    }

    public double getSpeedDistanceToGoal() {
        return speedDistanceToGoal;
    }

    public double getVirtualGoalX() {
        return virtualGoalX;
    }

    public double getVirtualGoalY() {
        return virtualGoalY;
    }

    public double getTurretAngleDeg() {
        return turretAngleDeg;
    }

    public void setAngleOffset(double angleOffsetAmount){
        TURRET_ANGLE_OFFSET = angleOffsetAmount;
    }


    // ═════════════════════════ HELPER METHODS ═════════════════════════
    private static double normalizeDeg(double deg) {
        double w = (deg + 180) % 360;
        if (w < 0) w += 360;
        return w - 180;
    }
}
