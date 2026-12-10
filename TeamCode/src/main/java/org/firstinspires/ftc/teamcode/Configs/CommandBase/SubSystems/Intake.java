
package org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.INTAKE_FORWARD;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.INTAKE_REVERSE;

public class Intake {

    // ═════════════════════════ SUBSYSTEM VARIABLES ═════════════════════════

    private final DcMotorEx motor;


    // ═════════════════════════ CONSTRUCTOR ═════════════════════════

    public Intake(DcMotorEx motor) {
        this.motor = motor;
    }


    // ═════════════════════════ INTAKE CONTROL METHODS ═════════════════════════

    // Turns on the intake
    public void on() {
        motor.setPower(INTAKE_FORWARD);
    }

    // Reverses the intake
    public void reverse() {
        motor.setPower(INTAKE_REVERSE);
    }

    public void slow(){motor.setPower(0.7);}

    // Stops the intake
    public void off() {
        motor.setPower(0);
    }

    public boolean full(){
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        if(amps > 5.3){
            return true;
        }
        else{
            return false;
        }

    }
    public double getCurrent(){{
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        return amps;
    }
    }
}
