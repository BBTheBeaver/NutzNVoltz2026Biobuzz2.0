package org.firstinspires.ftc.teamcode.OpMode.Tuning;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.*;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;


@TeleOp(name = "Shooter Tuner", group = "Tuning")
public class ShooterTuner extends OpMode {

    // ═════════════════════════ TUNING VALUES ═════════════════════════

    int Shooter_speed = 1230;
    double hoodPosition = 0.5;   // 0.0 - 1.0 servo position

    // Used to turn the triggers into one-shot button presses
    boolean lastLeftTrigger = false;
    boolean lastRightTrigger = false;

    Robot robot;


    // ═════════════════════════ INIT ═════════════════════════

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        Scheduler.reset();
        telemetry.addData("Status", "Initialized");
    }


    // ═════════════════════════ LOOP ═════════════════════════

    @Override
    public void loop() {
        robot.periodic();
        Scheduler.execute();


        // ───────────── Hood angle (dpad) ─────────────
        // Up / Down = +/- 0.1, Right / Left = +/- 0.01
        if (gamepad1.dpadUpWasPressed())    hoodPosition += 0.1;
        if (gamepad1.dpadDownWasPressed())  hoodPosition -= 0.1;
        if (gamepad1.dpadRightWasPressed()) hoodPosition += 0.01;
        if (gamepad1.dpadLeftWasPressed())  hoodPosition -= 0.01;

        // Round to 2 decimals so repeated adds don't drift (0.30000000004), then keep in servo range
        hoodPosition = Range.clip(Math.round(hoodPosition * 100) / 100.0, 0.0, 1.0);
        robot.hood.setPosition(hoodPosition);


        // ───────────── Flywheel speed (triggers, face buttons, bumpers) ─────────────
        // Triggers = +/- 100, X / B = -/+ 10, Bumpers = -/+ 5
        boolean leftTrigger = gamepad1.left_trigger > 0.5;
        boolean rightTrigger = gamepad1.right_trigger > 0.5;

        if (rightTrigger && !lastRightTrigger) Shooter_speed += 100;
        if (leftTrigger && !lastLeftTrigger)   Shooter_speed -= 100;
        lastLeftTrigger = leftTrigger;
        lastRightTrigger = rightTrigger;

        if (gamepad1.xWasPressed())            Shooter_speed -= 10;
        if (gamepad1.bWasPressed())            Shooter_speed += 10;
        if (gamepad1.leftBumperWasPressed())   Shooter_speed -= 5;
        if (gamepad1.rightBumperWasPressed())  Shooter_speed += 5;

        Shooter_speed = Math.max(0, Shooter_speed);

        robot.flywheel.setVelocity(Shooter_speed);
        robot.flywheel2.setVelocity(Shooter_speed);


        // ───────────── Shooting ─────────────
        if (gamepad1.y) {
            robot.transfer.setPower(1);
            robot.intake.setPower(0.75);
        } else {
            robot.intake.setPower(1);
            robot.transfer.setPower(-1);
        }


        // ───────────── Pose reset ─────────────
        if (gamepad1.rightStickButtonWasPressed()) {
            robot.follower.setPose(RESET_GARDEN);
        }


        // ───────────── Driving ─────────────
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.follower.pose().heading()
        );

        robot.follower.manual(powers);


        // ───────────── Telemetry ─────────────
        telemetry.addData("Speed", Shooter_speed);
        telemetry.addData("Actual velocity", robot.flywheel.getVelocity());
        telemetry.addData("Hood", hoodPosition);
        telemetry.addLine("Hood: Dpad up/down = 0.1, Dpad right/left = 0.01");
        telemetry.addLine("Speed: Triggers = 100, X/B = 10, Bumpers = 5");
        telemetry.addLine("Hold Y to shoot");
    }
}