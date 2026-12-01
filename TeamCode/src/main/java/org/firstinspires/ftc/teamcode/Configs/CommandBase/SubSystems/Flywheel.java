
package org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.LAUNCHER_MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.LAUNCHER_TARGET_VELOCITY;

public class Flywheel {


    // ═════════════════════════ CONSTANTS ═════════════════════════

    private static final double P = 52.6;
    private static final double DEFAULT_F = 11.7;
    private static double CURRENT_F;
    private static final double MAX_VOLTAGE = 13;
    // ═════════════════════════ SUBSYSTEM VARIABLES ═════════════════════════

    private final DcMotorEx motor;
    private final VoltageSensor batteryVoltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();


    // ═════════════════════════ CONSTRUCTOR ═════════════════════════

    public Flywheel(DcMotorEx motor, VoltageSensor batteryVoltageSensor) {
        this.motor = motor;
        this.batteryVoltageSensor = batteryVoltageSensor;
    }


    // ═════════════════════════ FLYWHEEL CONTROL METHODS ═════════════════════════

    // Spins up the flywheel
    public void spinUp() {
        motor.setVelocity(LAUNCHER_TARGET_VELOCITY);
    }

    // Stops the flywheel
    public void stop() {
        motor.setVelocity(0);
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
    public double getVoltage(){
        return batteryVoltageSensor.getVoltage();
    }

    public void setPIDF(double voltage)
    {
        CURRENT_F = DEFAULT_F * (voltage/ MAX_VOLTAGE);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, CURRENT_F));
    }
}
