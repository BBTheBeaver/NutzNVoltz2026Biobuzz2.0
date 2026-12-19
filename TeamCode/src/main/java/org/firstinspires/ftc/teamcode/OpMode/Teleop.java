package org.firstinspires.ftc.teamcode.OpMode;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.ColorSensor;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Gate;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Light;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Limelight;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Transfer;
import org.firstinspires.ftc.teamcode.Configs.Globals.Aim;
import org.firstinspires.ftc.teamcode.Configs.Globals.PoseStorage;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;
import org.firstinspires.ftc.teamcode.Configs.Globals.ShooterConstants;
import org.firstinspires.ftc.teamcode.Configs.Globals.Zone;

import java.util.Objects;

@TeleOp(name = "Teleop", group = "StarterBot")
//@Disabled
public class Teleop extends OpMode {

    // ═════════════════════════ ROBOT & SUBSYSTEMS ═════════════════════════
    Robot robot;
    Flywheel flywheel;
    Intake intake;
    Transfer transfer;
    Ramp ramp;
    Gate gate;
    ColorSensor colorSensor;
    Light intakeLight;
    Light shooterLight;
    Aim aim;
    Limelight limelight;


    // ═════════════════════════ ALLIANCE SELECT ═════════════════════════
    final String[] options = {"Blue", "Red"};
    int selectedOption = 0;
    boolean upLast = false;
    boolean downLast = false;
    boolean isBlue;


    // ═════════════════════════ DRIVE / AIMING ═════════════════════════
    boolean headingLock = false;
    double[] headingGoal = GOAL_POSE_BLUE;
    double[] speedGoal = GOAL_POSE_BLUE_SPEED;
    double turnPower;
    double flip;
    int angleOffset;
    int autoAngleOffset;
    int totalOffset;


    // ═════════════════════════ INTAKE / RAMP STATE ═════════════════════════
    boolean intakeOn = false;
    boolean reverseOn = false;
    boolean ramp_on = false;
    boolean lastFull = false; // field, outside loop()
    boolean full;
    boolean intakeStopPending = false;


    // ═════════════════════════ ZONES ═════════════════════════
    boolean zone1;
    boolean zone2;


    // ═════════════════════════ TIMER ═════════════════════════
    ElapsedTime shootTimer = new ElapsedTime();
    double shootSecs;
    double shootWaitTime = 1.5; //Second

    ElapsedTime intakeTimer = new ElapsedTime();
    double intakeSecs;
    double intakeWaitTime = 1.5; //Second


    // ═════════════════════════ POSE MIRRORING ═════════════════════════
    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);


    // ═════════════════════════ INIT ═════════════════════════
    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        Scheduler.reset();
        telemetry.addData("Status", "Initialized");

        flywheel = new Flywheel(robot.flywheel);
        intake = new Intake(robot.intake);
        transfer = new Transfer(robot.transfer);
        ramp = new Ramp(robot.left_ramp_servo, robot.right_ramp_servo);
        gate = new Gate(robot.gate);
        colorSensor = new ColorSensor(robot.colorSensor);
        intakeLight = new Light(robot.intakeLight);
        shooterLight = new Light(robot.shooterLight);
        aim = new Aim();
        limelight = new Limelight(robot.limelight);
    }


    // ═════════════════════════ INIT LOOP ═════════════════════════
    @Override
    public void init_loop() {
        if (gamepad1.dpad_down && !downLast) selectedOption = (selectedOption + 1) % options.length;
        if (gamepad1.dpad_up && !upLast) selectedOption = (selectedOption - 1 + options.length) % options.length;

        upLast = gamepad1.dpad_up;
        downLast = gamepad1.dpad_down;

        telemetry.addLine("=== ALLIANCE SELECT ===");

        for (int i = 0; i < options.length; i++) {
            telemetry.addData(i == selectedOption ? "> " : "  ", options[i]);
        }

        telemetry.addLine("DPAD up/down to switch, Start to begin");
        telemetry.update();
    }


    // ═════════════════════════ START ═════════════════════════
    @Override
    public void start() {
        isBlue = Objects.equals(options[selectedOption], "Blue");

        headingGoal = isBlue ? GOAL_POSE_BLUE : GOAL_POSE_RED;
        speedGoal = isBlue ? GOAL_POSE_BLUE_SPEED : GOAL_POSE_RED_SPEED;

        if (PoseStorage.lastAutoPose != null) {
            robot.follower.setPose(PoseStorage.lastAutoPose);
        }
    }


    // ═════════════════════════ LOOP ═════════════════════════
    @Override
    public void loop() {
        robot.periodic();
        Scheduler.execute(); // runs anything scheduled — nothing's scheduled yet, but it's plugged in and ready

        if (gamepad2.xWasPressed()) {
            robot.follower.setPose(m(RESET_GARDEN));
        }

        if (gamepad2.leftBumperWasPressed()) {
            angleOffset -= 1;
        }

        if (gamepad2.rightBumperWasPressed()) {
            angleOffset += 1;
        }

        int sign = isBlue ? -1 : 1;
        aim.setAngleOffset(sign * angleOffset);

        //region Drive
        if (gamepad1.rightBumperWasPressed()) {
            headingLock = !headingLock;
        }
        //endregion


        //region Shoot

        turnPower = aim.update(robot, headingLock, headingGoal, speedGoal, -gamepad1.right_stick_x);

        flip = isBlue ? 1 : -1;

        DrivePowers powers = ManualDrive.fieldCentric(
                flip * gamepad1.left_stick_y,
                flip * gamepad1.left_stick_x,
                turnPower,
                robot.follower.pose().heading()
        );
        robot.follower.manual(powers);

        if (gamepad1.y || gamepad1.a) {
            gate.open();
            transfer.on();
        } else {
            gate.close();
            transfer.reverse();
        }

        if (intake.full()) {
            full = true;
        }


        if(gamepad1.y){
            full = false;
        }


        if (gamepad1.left_trigger > 0.5) {
            intake.reverse();
            full = false;
        } else if (gamepad1.a) {
            intake.slow();
            full = false;
        } else if (gamepad1.y || gamepad1.left_bumper) {
            intake.on();
        } else {
            intake.off();
        }
        //endregion

        if(full){
            intakeLight.green();
        }
        else{
            intakeLight.red();
        }

        //region Ramp
        if (gamepad1.rightStickButtonWasPressed()) {
            ramp_on = !ramp_on;
        }

        if (ramp_on) {
            ramp.down();
        } else {
            ramp.up();
        }
        //endregion

        totalOffset = angleOffset + autoAngleOffset;

        robot.flywheel.setVelocity(ShooterConstants.flywheelSpeed(aim.getSpeedDistanceToGoal()));


        //region Telemetry
        telemetry.addLine("=== LIMELIGHT ===");
        LLResult r = robot.limelight.getLatestResult();
        telemetry.addData("null", r == null);
        telemetry.addData("valid", r != null && r.isValid());
        telemetry.addData("pipeline", r != null ? r.getPipelineIndex() : -1);
        if (r != null) {
            for (LLResultTypes.FiducialResult t : r.getFiducialResults())
                telemetry.addData("saw id", t.getFiducialId());
        }
        telemetry.update();
        telemetry.addLine("=== SHOOTER & AIM ===");
        telemetry.addData("Target Speed", "%.1f", ShooterConstants.flywheelSpeed(aim.getSpeedDistanceToGoal()));
        telemetry.addData("Actual Speed", "%.1f", robot.flywheel.getVelocity());
        telemetry.addData("Heading Lock", headingLock ? "ON" : "OFF");
        telemetry.addData("Heading Error (deg)", "%.1f", Math.toDegrees(aim.getHeadingError()));
        telemetry.addData("Speed Dist", "%.1f", aim.getSpeedDistanceToGoal());
        telemetry.addData("Heading Dist", "%.1f", aim.getHeadingDistanceToGoal());
        telemetry.addData("Offset (Total / Man / Auto)", "%d / %d / %d", totalOffset, angleOffset, autoAngleOffset);

        telemetry.addLine("=== POSE & LOOP ===");
        telemetry.addData("Alliance", isBlue ? "Blue" : "Red");
        telemetry.addData("Pose (X, Y)", "%.1f, %.1f", robot.follower.pose().x(), robot.follower.pose().y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(robot.follower.pose().heading()));
        telemetry.addData("Loop Hz", "%.1f", robot.getLoopTimeHz());

        telemetry.addLine("=== INTAKE & RAMP ===");
        telemetry.addData("Intake State", intakeOn ? "ON" : "OFF");
        telemetry.addData("Intake Full", full);
        telemetry.addData("Intake Stop Pending", intakeStopPending);
        telemetry.addData("Intake Amps", "%.2f", intake.getCurrent());
        telemetry.addData("Ramp", ramp_on ? "DOWN" : "UP");

        telemetry.addLine("=== RESETS ===");
        telemetry.addLine("Dpad Down: Garden | Dpad Up: Top | Dpad Left/Right: Goal");
        telemetry.update();
        //endregion
    }


    // ═════════════════════════ HELPERS ═════════════════════════
    private static double normalizeAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private Pose m(Pose pose) {
        if (isBlue) {
            return mirroredFactory.of(pose.x(), pose.y(), pose.heading());
        }
        return pose;
    }

    private static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }
}