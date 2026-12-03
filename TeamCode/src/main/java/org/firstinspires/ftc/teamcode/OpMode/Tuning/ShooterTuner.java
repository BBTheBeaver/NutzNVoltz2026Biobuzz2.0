package org.firstinspires.ftc.teamcode.OpMode.Tuning;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.*;


import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Aim;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;


@TeleOp(name = "Shooter Tuner", group = "Tuning")
public class ShooterTuner extends OpMode {
    int Shooter_speed = 1230;
    Robot robot;

    Aim aim;
    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        Scheduler.reset();
        telemetry.addData("Status", "Initialized");
        aim = new Aim();

    }

    @Override
    public void loop() {
        robot.periodic();
        Scheduler.execute(); // runs anything scheduled — nothing's scheduled yet, but it's plugged in and ready

        robot.flywheel.setVelocity(Shooter_speed);

        robot.intake.setPower(1);

        if(gamepad1.y){
            robot.transfer.setPower(1);
            robot.intake.setPower(1);
        }
        else{
            robot.transfer.setPower(0);
        }


        if (gamepad1.dpadUpWasPressed()) {
            Shooter_speed += 100;
        }
        if (gamepad1.dpadDownWasPressed()) {
            Shooter_speed -= 100;
        }
        if (gamepad1.xWasPressed()) {
            Shooter_speed -= 10;
        }
        if (gamepad1.bWasPressed()) {
            Shooter_speed += 10;
        }
        if(gamepad1.leftBumperWasPressed()){
            Shooter_speed-=5;
        }
        if(gamepad1.rightBumperWasPressed()){
            Shooter_speed+=5;
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.follower.pose().heading()
        );

        robot.follower.manual(powers);

        telemetry.addData("Speed", Shooter_speed);
        telemetry.addData("Distance from goal, ", aim.getDistanceToGoal());
        telemetry.addLine("Dpad up/down for increments of 100");
        telemetry.addLine("Dpad x/b for increments of 10");
        telemetry.addLine("Left bumper to remove 5 and Right bumper to add five");
    }
}
