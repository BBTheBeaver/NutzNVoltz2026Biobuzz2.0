
package org.firstinspires.ftc.teamcode.OpMode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.*;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.GOAL_POSE_BLUE_SPEED;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.GOAL_POSE_RED_SPEED;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Gate;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Hood;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Transfer;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.Configs.Helper.ButtonBinder;
import org.firstinspires.ftc.teamcode.Configs.Helper.PoseStorage;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;
import org.firstinspires.ftc.teamcode.Configs.Helper.ShooterConstants;

@TeleOp(name = "Teleop", group = "StarterBot")
public class Teleop extends OpMode {

    // ───────────────────────── Robot & subsystems ─────────────────────────
    private Robot robot;
    private Intake intake;
    private Transfer transfer;
    private Ramp ramp;
    private Gate gate;
    private Turret turret;
    private Flywheel flywheel;
    private Hood hood;

    // ───────────────────────── Button bindings ─────────────────────────
    private final ButtonBinder binder = new ButtonBinder();

    // ───────────────────────── State ─────────────────────────
    private final String[] options = {"Blue", "Red"};
    private int selectedOption = 0;
    private boolean isBlue;

    private boolean headingLock = false;
    private boolean intakeOn = false;
    private boolean rampDown = false;
    private double turretAngelOffset = 0;
    double[] headingGoal = GOAL_POSE_BLUE;
    double[] speedGoal = GOAL_POSE_BLUE_SPEED;
    double flip;
    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);


    // ═════════════════════════ INIT ═════════════════════════
    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        Scheduler.reset();

        intake = new Intake(robot.intake);
        transfer = new Transfer(robot.transfer);
        ramp = new Ramp(robot.left_ramp_servo, robot.right_ramp_servo);
        gate = new Gate(robot.gate);
        turret = new Turret(robot.leftTurretServo, robot.rightTurretServo);
        flywheel = new Flywheel(robot.flywheel, robot.flywheel2);
        hood = new Hood(robot.hood);

        bindControls();

        telemetry.addData("Status", "Initialized");
    }


    // ═════════════════════════ BUTTON BINDINGS ═════════════════════════
    private void bindControls() {

        // Ramp toggle
        binder.onPress(() -> gamepad1.right_stick_button,
                instant(() -> {
                    rampDown = !rampDown;
                    if (rampDown) ramp.down();
                    else ramp.up();
                }));

        // Shoot while Y is held
        binder.whileHeld(() -> gamepad1.y,
                instant(() -> {
                    gate.open();
                    transfer.on();
                }),
                instant(() -> {
                    gate.close();
                    transfer.reverse();
                }));

        binder.onPress(() -> gamepad2.x,
                instant(() -> {
                    robot.follower.setPose(m(RESET_GARDEN));
                }));

        // Decrease turret angle offset
        binder.onPress(() -> gamepad2.left_bumper,
                instant(() -> turretAngelOffset -= 1));

        // Increase turret angle offset
        binder.onPress(() -> gamepad2.right_bumper,
                instant(() -> turretAngelOffset += 1));
    }
    private void updateIntake() {
        if (gamepad1.left_trigger > 0.5) {
            intake.reverse();
        }
        else if (gamepad1.left_bumper || gamepad1.y) {
            intake.on();
        }
        else {
            intake.off();
        }

    }


    // ═════════════════════════ INIT LOOP ═════════════════════════
    @Override
    public void init_loop() {
        if (gamepad1.dpadDownWasPressed())
            selectedOption = (selectedOption + 1) % options.length;
        if (gamepad1.dpadUpWasPressed())
            selectedOption = (selectedOption - 1 + options.length) % options.length;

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
        isBlue = selectedOption == 0;
        headingGoal = isBlue ? GOAL_POSE_BLUE : GOAL_POSE_RED;
        speedGoal = isBlue ? GOAL_POSE_BLUE_SPEED : GOAL_POSE_RED_SPEED;
        flip = isBlue ? 1 : -1;

        if (PoseStorage.lastAutoPose != null) {
            robot.follower.setPose(PoseStorage.lastAutoPose);
        }
        transfer.reverse();
    }


    // ═════════════════════════ LOOP ═════════════════════════
    @Override
    public void loop() {
        robot.periodic();

        binder.update();
        updateIntake();
        Scheduler.execute();

        // Drive

        turret.setAngleOffset(turretAngelOffset);

        turret.update(robot, headingGoal, speedGoal);

        hood.setPosition(turret.getSpeedDistanceToGoal());
        flywheel.spin(840);

        DrivePowers powers = ManualDrive.fieldCentric(
                flip * gamepad1.left_stick_y,
                flip * gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.follower.pose().heading()
        );

        robot.follower.manual(powers);


        telemetry.update();
        telemetry.addLine("=== SHOOTER & AIM ===");
        telemetry.addData("Actual Speed", "%.1f", robot.flywheel.getVelocity());
        telemetry.addData("Heading Lock", headingLock ? "ON" : "OFF");

        telemetry.addLine("=== POSE & LOOP ===");
        telemetry.addData("Alliance", isBlue ? "Blue" : "Red");
        telemetry.addData("Pose (X, Y)", "%.1f, %.1f", robot.follower.pose().x(), robot.follower.pose().y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(robot.follower.pose().heading()));
        telemetry.addData("Loop Hz", "%.1f", robot.getLoopTimeHz());

        telemetry.addLine("=== INTAKE & RAMP ===");
        telemetry.addData("Intake State", intakeOn ? "ON" : "OFF");

        telemetry.addLine("=== RESETS ===");
        telemetry.addLine("Dpad Down: Garden | Dpad Up: Top | Dpad Left/Right: Goal");
        telemetry.update();
    }

    private Pose m(Pose pose) {
        if (isBlue) {
            return mirroredFactory.of(pose.x(), pose.y(), pose.heading());
        }
        return pose;
    }
}
