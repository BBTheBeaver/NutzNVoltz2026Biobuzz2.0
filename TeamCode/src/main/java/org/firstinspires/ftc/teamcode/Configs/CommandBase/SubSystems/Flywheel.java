package org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.LAUNCHER_MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.LAUNCHER_TARGET_VELOCITY;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Configs.Helper.ShooterConstants;

import dev.nextftc.control.feedback.PIDCoefficients;
import dev.nextftc.control.feedback.PIDController;
import dev.nextftc.control.feedforward.SimpleFFCoefficients;
import dev.nextftc.control.feedforward.SimpleFeedforward;

public class Flywheel {

    // ═════════════════════════ TUNED VALUES (copy these from the PIDF tuner) ═════════════════════════

    // Starting guess: kV from your old SDK F of 17  (17 / 32767 = 0.00052). Tune the rest.
    public static double KS = 0.0;
    public static double KV = 0.00052;
    public static double KP = 0.0004;
    public static double KI = 0.0;
    public static double KD = 0.0;

    // Low-pass filter on the measured velocity (1 = no filtering, lower = smoother)
    public static double VELOCITY_FILTER_ALPHA = 0.5;


    // ═════════════════════════ SUBSYSTEM VARIABLES ═════════════════════════

    private final DcMotorEx motor;
    private final DcMotorEx motor2;

    // NextFTC controllers (rebuilt only when a tuned value changes)
    private PIDController pid;
    private SimpleFeedforward feedforward;

    private double lastKP = Double.NaN, lastKI = Double.NaN, lastKD = Double.NaN;
    private double lastKS = Double.NaN, lastKV = Double.NaN;

    private double targetVelocity = 0;
    private double filteredVelocity = 0;


    // ═════════════════════════ CONSTRUCTOR ═════════════════════════

    public Flywheel(DcMotorEx motor, DcMotorEx motor2) {
        this.motor = motor;
        this.motor2 = motor2;

        // NextFTC does the control now, so turn off the SDK's built-in velocity PID
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        syncGains();
    }


    // ═════════════════════════ FLYWHEEL CONTROL METHODS ═════════════════════════

    // Spins up the flywheel (call every loop)
    public void spinUp() {
        targetVelocity = LAUNCHER_TARGET_VELOCITY;
        update();
    }

    // Spins the flywheel at the speed for this distance (call every loop)
    public void spin(double distanceToGoal) {
        targetVelocity = ShooterConstants.flywheelSpeed(distanceToGoal);
        update();
    }

    // Stops the flywheel
    public void stop() {
        targetVelocity = 0;
        pid.reset();
        motor.setPower(0);
        motor2.setPower(0);
    }

    // One control step toward the current target
    public void update() {
        double raw = motor.getVelocity();
        filteredVelocity += VELOCITY_FILTER_ALPHA * (raw - filteredVelocity);

        syncGains();

        if (targetVelocity <= 0) {
            pid.reset();
            motor.setPower(0);
            motor2.setPower(0);
            return;
        }

        double power = feedforward.calculate(targetVelocity, 0.0)
                + pid.calculate(targetVelocity - filteredVelocity);
        power = Range.clip(power, 0, 1);

        motor.setPower(power);
        motor2.setPower(power);
    }

    // Builds new controllers only if a tuned value changed
    private void syncGains() {
        if (KP != lastKP || KI != lastKI || KD != lastKD) {
            pid = new PIDController(new PIDCoefficients(KP, KI, KD));
            lastKP = KP;
            lastKI = KI;
            lastKD = KD;
        }
        if (KS != lastKS || KV != lastKV) {
            feedforward = new SimpleFeedforward(new SimpleFFCoefficients(KS, KV, 0.0));
            lastKS = KS;
            lastKV = KV;
        }
    }


    // ═════════════════════════ STATUS METHODS ═════════════════════════

    // Checks whether the flywheel is ready to shoot
    public boolean isAtSpeed() {
        return motor.getVelocity() >= LAUNCHER_MIN_VELOCITY;
    }

    // Returns the current flywheel velocity
    public double getVelocity() {
        return motor.getVelocity();
    }
}