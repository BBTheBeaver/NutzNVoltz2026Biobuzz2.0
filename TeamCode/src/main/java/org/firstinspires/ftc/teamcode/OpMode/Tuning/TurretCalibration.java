package org.firstinspires.ftc.teamcode.OpMode.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;

/**
 * Calibrates a servo-driven turret.
 *
 * STAGE 1 (HOLD CENTER): both servos are held at 0.5 so you can mesh the gears with the
 *                        turret pointing straight forward. Press A when it is mounted.
 *
 * STAGE 2 (TEST):        command angles and measure them, then tune CENTER_POSITION and
 *                        SERVO_TRAVEL_DEG until the real angles match the commanded ones.
 *                        Copy the final values into Turret.java.
 *
 * Controls in TEST:
 *   Dpad up/down      angle +/- 1 deg
 *   Dpad right/left   angle +/- 10 deg
 *   Y / B / X         angle 0 / +90 / -90
 *   A                 start/stop auto sweep (0, +90, 0, -90, ... 3 s each)
 *   Bumpers           center position +/- 0.01
 *   Triggers          center position +/- 0.001
 *   Right/Left stick button   servo travel +/- 5 deg
 *   Back              return to STAGE 1 (to remount)
 */
@TeleOp(name = "Turret Calibration", group = "Tuning")
public class TurretCalibration extends OpMode {

    // ═════════════════════════ GEARING (keep in sync with Turret.java) ═════════════════════════

    private static final double TURRET_SERVO_GEAR_TEETH = 60;
    private static final double TURRET_SHAFT_INPUT_GEAR_TEETH = 20;
    private static final double TURRET_SHAFT_OUTPUT_GEAR_TEETH = 62;
    private static final double TURRET_RING_GEAR_TEETH = 160;

    // Turret degrees per servo degree
    private static final double GEAR_RATIO =
            (TURRET_SERVO_GEAR_TEETH / TURRET_SHAFT_INPUT_GEAR_TEETH)
                    * (TURRET_SHAFT_OUTPUT_GEAR_TEETH / TURRET_RING_GEAR_TEETH);

    private static final double SWEEP_HOLD_SECONDS = 3.0;
    private static final double[] SWEEP_ANGLES = {0, 90, 0, -90};


    // ═════════════════════════ STATE ═════════════════════════

    private enum Stage { HOLD_CENTER, TEST }
    private Stage stage = Stage.HOLD_CENTER;

    private Servo left;
    private Servo right;

    // These are the values you are tuning (copy into Turret.java at the end)
    private double centerPosition = 0.5;
    private double servoTravelDeg = 300;

    private double angleDeg = 0;
    private boolean sweeping = false;
    private final ElapsedTime sweepTimer = new ElapsedTime();

    private boolean lastLeftTrigger = false;
    private boolean lastRightTrigger = false;


    // ═════════════════════════ INIT ═════════════════════════

    @Override
    public void init() {
        Robot robot = new Robot(hardwareMap);
        left = robot.leftTurretServo;
        right = robot.rightTurretServo;
    }

    @Override
    public void init_loop() {
        // Start holding 0.5 during init so the servos are in place before you press play
        setServos(0.5);
        telemetry.addLine("Servos holding 0.5. Press PLAY to begin.");
        telemetry.update();
    }


    // ═════════════════════════ LOOP ═════════════════════════

    @Override
    public void loop() {
        if (stage == Stage.HOLD_CENTER) {
            holdCenter();
        } else {
            runTests();
        }
        telemetry.update();
    }


    // ═════════════════════════ STAGE 1 ═════════════════════════

    private void holdCenter() {
        setServos(0.5);

        if (gamepad1.aWasPressed()) {
            stage = Stage.TEST;
            angleDeg = 0;
            sweeping = false;
        }

        telemetry.addLine("STAGE 1: MOUNT THE TURRET");
        telemetry.addLine("Both servos are held at 0.5. Do not force anything.");
        telemetry.addLine("1. Turn the turret by hand so it points straight forward.");
        telemetry.addLine("2. Mesh the gears. If a tooth will not seat, lift it and shift one tooth.");
        telemetry.addLine("3. Check both servos turn the turret the SAME way (no fighting).");
        telemetry.addLine();
        telemetry.addLine("Press A when the turret is mounted.");
    }


    // ═════════════════════════ STAGE 2 ═════════════════════════

    private void runTests() {
        // Back to stage 1
        if (gamepad1.backWasPressed()) {
            stage = Stage.HOLD_CENTER;
            return;
        }

        // Sweep toggle
        if (gamepad1.aWasPressed()) {
            sweeping = !sweeping;
            sweepTimer.reset();
        }

        // Manual angle (ignored while sweeping)
        if (!sweeping) {
            if (gamepad1.dpadUpWasPressed())    angleDeg += 1;
            if (gamepad1.dpadDownWasPressed())  angleDeg -= 1;
            if (gamepad1.dpadRightWasPressed()) angleDeg += 10;
            if (gamepad1.dpadLeftWasPressed())  angleDeg -= 10;
            if (gamepad1.yWasPressed())         angleDeg = 0;
            if (gamepad1.bWasPressed())         angleDeg = 90;
            if (gamepad1.xWasPressed())         angleDeg = -90;
        }

        // Tune center position: bumpers coarse, triggers fine
        if (gamepad1.rightBumperWasPressed()) centerPosition += 0.01;
        if (gamepad1.leftBumperWasPressed())  centerPosition -= 0.01;

        boolean rightTrigger = gamepad1.right_trigger > 0.5;
        boolean leftTrigger = gamepad1.left_trigger > 0.5;
        if (rightTrigger && !lastRightTrigger) centerPosition += 0.001;
        if (leftTrigger && !lastLeftTrigger)   centerPosition -= 0.001;
        lastRightTrigger = rightTrigger;
        lastLeftTrigger = leftTrigger;
        centerPosition = Range.clip(centerPosition, 0.0, 1.0);

        // Tune servo travel
        if (gamepad1.rightStickButtonWasPressed()) servoTravelDeg += 5;
        if (gamepad1.leftStickButtonWasPressed())  servoTravelDeg = Math.max(30, servoTravelDeg - 5);

        // Pick the angle to command
        double commanded = angleDeg;
        if (sweeping) {
            int index = (int) (sweepTimer.seconds() / SWEEP_HOLD_SECONDS) % SWEEP_ANGLES.length;
            commanded = SWEEP_ANGLES[index];
        }

        // Convert angle -> servo position (same math as Turret.aimAt)
        double turretTravelDeg = servoTravelDeg * GEAR_RATIO;
        double positionPerDeg = 1.0 / turretTravelDeg;
        double rawPosition = centerPosition + commanded * positionPerDeg;
        double position = Range.clip(rawPosition, 0.0, 1.0);
        setServos(position);

        telemetry.addLine("STAGE 2: TEST");
        telemetry.addLine("Dpad = angle, Y/B/X = 0/+90/-90, A = sweep, Back = remount");
        telemetry.addLine("Bumpers/triggers = center position, stick buttons = servo travel");
        telemetry.addLine();
        telemetry.addData("Commanded angle (deg)", "%.1f%s", commanded, sweeping ? "  (sweeping)" : "");
        telemetry.addData("Servo position", "%.3f", position);
        if (rawPosition != position) {
            telemetry.addLine("WARNING: angle is past the servo's range, position is clipped");
        }
        telemetry.addLine();
        telemetry.addData("Turret travel (deg)", "%.1f (+/- %.1f from center)", turretTravelDeg, turretTravelDeg / 2.0);
        telemetry.addLine();
        telemetry.addLine("COPY INTO Turret.java WHEN IT MATCHES:");
        telemetry.addData("CENTER_POSITION", "%.3f", centerPosition);
        telemetry.addData("SERVO_TRAVEL_DEG", "%.1f", servoTravelDeg);
        telemetry.addLine();
        telemetry.addLine("Tip: if 0 deg is off, fix CENTER_POSITION. If +90 turns too far/short,");
        telemetry.addLine("change SERVO_TRAVEL_DEG (turns too far = travel is too small).");
    }


    // ═════════════════════════ HELPERS ═════════════════════════

    private void setServos(double position) {
        left.setPosition(position);
        right.setPosition(position);
    }
}