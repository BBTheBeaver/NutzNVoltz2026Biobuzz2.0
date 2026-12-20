package org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Configs.Helper.ShooterConstants;

public class Hood {

    Servo hood;
    public Hood(Servo hood){
        this.hood = hood;
    }

    public void setPosition(double distance){
        hood.setPosition(ShooterConstants.hoodAngle(distance));
    }
}
