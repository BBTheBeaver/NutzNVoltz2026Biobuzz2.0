
package org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.LAUNCHER_MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.LAUNCHER_TARGET_VELOCITY;

import org.firstinspires.ftc.teamcode.Configs.Helper.ShooterConstants;

public class Flywheel {

    // ═════════════════════════ SUBSYSTEM VARIABLES ═════════════════════════

    private final DcMotorEx motor;
    private final DcMotorEx motor2;



    // ═════════════════════════ CONSTRUCTOR ═════════════════════════

    public Flywheel(DcMotorEx motor, DcMotorEx motor2) {
        this.motor = motor;
        this.motor2 = motor2;
    }


    // ═════════════════════════ FLYWHEEL CONTROL METHODS ═════════════════════════

    // Spins up the flywheel
    public void spinUp() {
        motor.setVelocity(LAUNCHER_TARGET_VELOCITY);
        motor2.setVelocity(LAUNCHER_TARGET_VELOCITY);
    }

    public void spin(double distanceToGoal){
        motor.setVelocity(ShooterConstants.flywheelSpeed(distanceToGoal));
        motor2.setVelocity(ShooterConstants.flywheelSpeed(distanceToGoal));
    }

    // Stops the flywheel
    public void stop() {
        motor.setVelocity(0);
        motor2.setVelocity(0);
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
