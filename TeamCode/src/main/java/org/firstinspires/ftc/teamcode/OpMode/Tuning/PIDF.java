package org.firstinspires.ftc.teamcode.OpMode.Tuning;

import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.GATE_CLOSE;
import static org.firstinspires.ftc.teamcode.Configs.Globals.Constants.GATE_OPEN;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;

import dev.nextftc.control.feedback.PIDCoefficients;
import dev.nextftc.control.feedback.PIDController;
import dev.nextftc.control.feedforward.SimpleFFCoefficients;
import dev.nextftc.control.feedforward.SimpleFeedforward;

/**
 * Tunes the flywheel with NextFTC's SimpleFeedforward + PIDController (kS, kV, kP, kI, kD).
 * Copy the final values into the constants at the top of Flywheel.java.
 */
@TeleOp(name = "PIDF Tuner", group = "Tuning")
public class PIDF extends OpMode {

    // ═════════════════════════ HARDWARE ═════════════════════════

    private Robot robot;
    private DcMotorEx launcher;
    private DcMotorEx launcher2;


    // ═════════════════════════ GAINS ═════════════════════════

    // Start values: kV from your old F of 17 (17 / 32767), everything else off
    private double kS = 0.0;
    private double kV = 0.00052;
    private double kP = 0.0;
    private double kI = 0.0;
    private double kD = 0.0;

    private PIDController pid;
    private SimpleFeedforward feedforward;


    // ═════════════════════════ STATE ═════════════════════════

    private double targetVelocity = 670; // ticks/sec
    private boolean running = false;
    private boolean intakeOn = false;

    private double filteredVelocity = 0;
    private double power = 0;

    private final String[] names = {"kV", "kP", "kS", "kI", "kD"};
    private int selected = 0; // start on kV

    private double step = 1.0; // multiplier for the value step


    // ═════════════════════════ INIT ═════════════════════════

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        launcher = robot.flywheel;
        launcher2 = robot.flywheel2;

        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        buildControllers();
    }

    // Fresh controllers from the current gains (also clears the integral)
    private void buildControllers() {
        pid = new PIDController(new PIDCoefficients(kP, kI, kD));
        feedforward = new SimpleFeedforward(new SimpleFFCoefficients(kS, kV, 0.0));
    }

    private double baseStep(int index) {
        switch (index) {
            case 0: return 0.00002;   // kV
            case 1: return 0.0001;    // kP
            case 2: return 0.005;     // kS
            case 3: return 0.00001;   // kI
            default: return 0.00001;  // kD
        }
    }

    private double get(int index) {
        switch (index) {
            case 0: return kV;
            case 1: return kP;
            case 2: return kS;
            case 3: return kI;
            default: return kD;
        }
    }

    private void change(double amount) {
        double value = Math.max(0, get(selected) + amount);
        switch (selected) {
            case 0: kV = value; break;
            case 1: kP = value; break;
            case 2: kS = value; break;
            case 3: kI = value; break;
            case 4: kD = value; break;
        }
        buildControllers();
    }


    // ═════════════════════════ LOOP ═════════════════════════

    @Override
    public void loop() {

        // ───────────── Intake toggle (left stick button) ─────────────
        if (gamepad1.leftStickButtonWasPressed()) intakeOn = !intakeOn;

        // ───────────── Feeding (hold Y) ─────────────
        if (gamepad1.y) {
            robot.transfer.setPower(1);
            robot.intake.setPower(1);
            robot.gate.setPosition(GATE_OPEN);
        } else {
            robot.transfer.setPower(-1);
            robot.intake.setPower(intakeOn ? 1 : 0);
            robot.gate.setPosition(GATE_CLOSE);
        }

        // ───────────── Select / change values ─────────────
        if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % names.length;
        if (gamepad1.dpadLeftWasPressed())  selected = (selected - 1 + names.length) % names.length;

        if (gamepad1.dpadUpWasPressed())   change(baseStep(selected) * step);
        if (gamepad1.dpadDownWasPressed()) change(-baseStep(selected) * step);

        // ───────────── Step size (x0.1 / x10) ─────────────
        if (gamepad1.leftBumperWasPressed())  step = Math.max(0.01, step / 10.0);
        if (gamepad1.rightBumperWasPressed()) step = Math.min(100, step * 10.0);

        // ───────────── Target velocity ─────────────
        if (gamepad1.bWasPressed()) targetVelocity += 100;
        if (gamepad1.xWasPressed()) targetVelocity = Math.max(0, targetVelocity - 100);

        // ───────────── Start / stop ─────────────
        if (gamepad1.aWasPressed()) {
            running = !running;
            pid.reset();
        }

        // ───────────── Control ─────────────
        double raw = launcher.getVelocity();
        filteredVelocity += Flywheel.VELOCITY_FILTER_ALPHA * (raw - filteredVelocity);

        if (running && targetVelocity > 0) {
            power = feedforward.calculate(targetVelocity, 0.0)
                    + pid.calculate(targetVelocity - filteredVelocity);
            power = Range.clip(power, 0, 1);
        } else {
            power = 0;
            pid.reset();
        }
        launcher.setPower(power);
        launcher2.setPower(power);

        double error = targetVelocity - filteredVelocity;

        // ───────────── Telemetry ─────────────
        telemetry.addLine("DPAD L/R pick value, UP/DOWN change it");
        telemetry.addLine("Bumpers change step size, X/B change target, A start/stop");
        telemetry.addLine("Hold Y to feed, Left stick button toggles intake");
        telemetry.addLine();
        for (int n = 0; n < names.length; n++) {
            telemetry.addData((n == selected ? "> " : "  ") + names[n], "%.6f", get(n));
        }
        telemetry.addData("Step multiplier", step);
        telemetry.addLine();
        telemetry.addData("Running", running);
        telemetry.addData("Intake", intakeOn);
        telemetry.addData("Target", targetVelocity);
        telemetry.addData("Measured (filtered)", "%.0f", filteredVelocity);
        telemetry.addData("Raw", "%.0f", raw);
        telemetry.addData("Error", "%.0f", error);
        telemetry.addData("Power", "%.3f", power);
        if (filteredVelocity > 50 && running && kP == 0 && kI == 0 && kD == 0 && kS == 0) {
            telemetry.addData("Suggested kV (P/I/D/S = 0)", "%.6f", kV * targetVelocity / filteredVelocity);
        }
        telemetry.update();
    }


    // ═════════════════════════ STOP ═════════════════════════

    @Override
    public void stop() {
        if (launcher != null) launcher.setPower(0);
        if (launcher2 != null) launcher2.setPower(0);
    }
}