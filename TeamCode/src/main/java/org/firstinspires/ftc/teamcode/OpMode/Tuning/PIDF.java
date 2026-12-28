package org.firstinspires.ftc.teamcode.OpMode.Tuning;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.GATE_CLOSE;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.GATE_OPEN;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;

@TeleOp(name = "PIDF Tuner", group = "Tuning")
public class PIDF extends OpMode {

    // ═════════════════════════ MODES ═════════════════════════

    private enum Mode { FLYWHEEL, TURRET }
    private Mode mode = Mode.FLYWHEEL;


    // ═════════════════════════ HARDWARE ═════════════════════════

    private Robot robot;
    private DcMotorEx launcher;
    private Turret turret;


    // ═════════════════════════ SHARED STATE ═════════════════════════

    private boolean intakeOn = false;


    // ═════════════════════════ FLYWHEEL TUNING STATE ═════════════════════════

    // Start with everything off except a rough F
    private double p = 0, i = 0, d = 0, f = 32;
    private double targetVelocity = 670; // ticks/sec
    private boolean running = false;

    private final String[] names = {"F", "P", "I", "D"};
    private int selected = 0; // start on F

    private double step = 1.0; // multiplier for the value step


    // ═════════════════════════ TURRET TEST STATE ═════════════════════════

    // About half of the turret's travel from your gear numbers (320 deg servo * 0.775 = 248 deg total)
    private static final double TURRET_LIMIT_DEG = 120;
    private double turretAngleDeg = 0;


    // ═════════════════════════ INIT ═════════════════════════

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        launcher = robot.flywheel;
        turret = new Turret(robot.leftTurretServo, robot.rightTurretServo);
        applyPIDF();
    }

    private void applyPIDF() {
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, i, d, f)
        );
    }

    private double baseStep(int index) {
        // F, P, I, D
        switch (index) {
            case 0: return 0.1;   // F
            case 1: return 1.0;   // P
            case 2: return 0.1;   // I
            default: return 0.1;  // D
        }
    }

    private void change(double amount) {
        switch (selected) {
            case 0: f = Math.max(0, f + amount); break;
            case 1: p = Math.max(0, p + amount); break;
            case 2: i = Math.max(0, i + amount); break;
            case 3: d = Math.max(0, d + amount); break;
        }
        applyPIDF();
    }


    // ═════════════════════════ LOOP ═════════════════════════

    @Override
    public void loop() {

        // ───────────── Mode switch (Back button) ─────────────
        if (gamepad1.backWasPressed()) {
            mode = (mode == Mode.FLYWHEEL) ? Mode.TURRET : Mode.FLYWHEEL;
            running = false;          // always stop the flywheel when switching
            launcher.setPower(0);
        }

        // ───────────── Intake toggle (left stick button), works in both modes ─────────────
        if (gamepad1.leftStickButtonWasPressed()) intakeOn = !intakeOn;

        // ───────────── Feeding (Y), works in both modes ─────────────
        if (gamepad1.y) {
            robot.transfer.setPower(1);
            robot.intake.setPower(1);
            robot.gate.setPosition(GATE_OPEN);
        } else {
            robot.transfer.setPower(-1);
            robot.intake.setPower(intakeOn ? 1 : 0);
            robot.gate.setPosition(GATE_CLOSE);
        }

        // ───────────── Mode-specific tuning ─────────────
        if (mode == Mode.FLYWHEEL) {
            tuneFlywheel();
        } else {
            tuneTurret();
        }

        telemetry.update();
    }


    // ═════════════════════════ FLYWHEEL MODE ═════════════════════════

    private void tuneFlywheel() {
        // Select which value to edit
        if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % names.length;
        if (gamepad1.dpadLeftWasPressed())  selected = (selected - 1 + names.length) % names.length;

        // Change selected value
        if (gamepad1.dpadUpWasPressed())   change(baseStep(selected) * step);
        if (gamepad1.dpadDownWasPressed()) change(-baseStep(selected) * step);

        // Step size (x0.1 / x10)
        if (gamepad1.leftBumperWasPressed())  step = Math.max(0.01, step / 10.0);
        if (gamepad1.rightBumperWasPressed()) step = Math.min(100, step * 10.0);

        // Target velocity
        if (gamepad1.bWasPressed()) targetVelocity += 100;
        if (gamepad1.xWasPressed()) targetVelocity = Math.max(0, targetVelocity - 100);

        // Start / stop
        if (gamepad1.aWasPressed()) running = !running;

        if (running) {
            launcher.setVelocity(targetVelocity);
        } else {
            launcher.setPower(0);
        }

        double measured = launcher.getVelocity();
        double error = targetVelocity - measured;

        telemetry.addLine("MODE: FLYWHEEL  (Back = switch to turret)");
        telemetry.addLine("DPAD L/R pick value, UP/DOWN change it");
        telemetry.addLine("Bumpers change step size, X/B change target, A start/stop");
        telemetry.addLine("Hold Y to feed, Left stick button toggles intake");
        telemetry.addLine();
        for (int n = 0; n < names.length; n++) {
            double v = n == 0 ? f : n == 1 ? p : n == 2 ? i : d;
            telemetry.addData((n == selected ? "> " : "  ") + names[n], "%.3f", v);
        }
        telemetry.addData("Step multiplier", step);
        telemetry.addLine();
        telemetry.addData("Running", running);
        telemetry.addData("Intake", intakeOn);
        telemetry.addData("Target", targetVelocity);
        telemetry.addData("Measured", measured);
        telemetry.addData("Error", error);
        if (measured > 1 && running) {
            telemetry.addData("Suggested F (if P/I/D = 0)", "%.2f", f * targetVelocity / measured);
        }
    }


    // ═════════════════════════ TURRET MODE ═════════════════════════

    private void tuneTurret() {
        if (gamepad1.dpadUpWasPressed())    turretAngleDeg += 1;
        if (gamepad1.dpadDownWasPressed())  turretAngleDeg -= 1;
        if (gamepad1.dpadRightWasPressed()) turretAngleDeg += 10;
        if (gamepad1.dpadLeftWasPressed())  turretAngleDeg -= 10;
        if (gamepad1.aWasPressed())         turretAngleDeg = 0;

        turretAngleDeg = Range.clip(turretAngleDeg, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
        turret.aimAt(turretAngleDeg);

        telemetry.addLine("MODE: TURRET  (Back = switch to flywheel)");
        telemetry.addLine("DPAD UP/DOWN = 1 deg, RIGHT/LEFT = 10 deg, A = center");
        telemetry.addLine("Hold Y to feed, Left stick button toggles intake");
        telemetry.addLine();
        telemetry.addData("Commanded angle (deg)", turretAngleDeg);
        telemetry.addData("Intake", intakeOn);
    }


    // ═════════════════════════ STOP ═════════════════════════

    @Override
    public void stop() {
        if (launcher != null) launcher.setPower(0);
    }
}