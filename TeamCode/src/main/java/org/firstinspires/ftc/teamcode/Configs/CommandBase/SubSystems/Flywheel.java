
package org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Flywheel {


    // ═════════════════════════ CONSTANTS ═════════════════════════

    private static final double P = 52.6;
    private static final double DEFAULT_F = 11.7;
    private static double CURRENT_F;
    private static final double MAX_VOLTAGE = 13;
    // ═════════════════════════ SUBSYSTEM VARIABLES ═════════════════════════

    private final DcMotorEx motor;
    private final ElapsedTime voltageTimer = new ElapsedTime();


    // ═════════════════════════ CONSTRUCTOR ═════════════════════════

    public Flywheel(DcMotorEx motor) {
        this.motor = motor;
    }


    // ═════════════════════════ FLYWHEEL CONTROL METHODS ═════════════════════════

    // Spins up the flywheel
    public void spinUp() {
        motor.setVelocity(665);
    }

    // Stops the flywheel
    public void stop() {
        motor.setVelocity(0);
    }


    // ═════════════════════════ STATUS METHODS ═════════════════════════

    // Checks whether the flywheel is ready to shoot
    public boolean isAtSpeed() {
        return motor.getVelocity() >= 660;
    }

    // Returns the current flywheel velocity
    public double getVelocity() {
        return motor.getVelocity();
    }
    public void setPIDF(double voltage)
    {
        CURRENT_F = DEFAULT_F * (voltage/ MAX_VOLTAGE);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, CURRENT_F));
    }
}
