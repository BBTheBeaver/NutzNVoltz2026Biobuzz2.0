package org.firstinspires.ftc.teamcode.OpMode;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Configs.Autos.AutoRoutine;
import org.firstinspires.ftc.teamcode.Configs.Autos.ClosePartnerAuto;
import org.firstinspires.ftc.teamcode.Configs.Autos.FarPartnerAuto;
import org.firstinspires.ftc.teamcode.Configs.Autos.ParkAuto;
import org.firstinspires.ftc.teamcode.Configs.Autos.SoloAuto;
import org.firstinspires.ftc.teamcode.Configs.Autos.SoloAutoWithCamera;
import org.firstinspires.ftc.teamcode.Configs.Helper.AutoConfig;
import org.firstinspires.ftc.teamcode.Configs.Helper.PoseStorage;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;

@Autonomous(name = "Auto", group = "Autos")
public class Auto extends OpMode {

    // ───────────────────────── Robot ─────────────────────────
    private Robot robot;

    // ───────────────────────── Selection stages ─────────────────────────
    // Selection stages: each one only starts after the previous is confirmed
    private enum Stage { ALLIANCE, AUTO, PARK, READY }
    private Stage stage = Stage.ALLIANCE;

    // ───────────────────────── Alliance ─────────────────────────
    private final String[] options = {"Blue", "Red"};
    private int selectedOption_Alliance = 0; // 0 = Blue, 1 = Red

    // ───────────────────────── Autos ─────────────────────────
    private final AutoRoutine[] red_autos = {
            new SoloAuto(false),
            new SoloAutoWithCamera(false),
            new FarPartnerAuto(false),
            new ClosePartnerAuto(false),
            new ParkAuto(false)

            // Add more autos here
    };

    private final AutoRoutine[] blue_auto = {
            new SoloAuto(true),
            new SoloAutoWithCamera(true),
            new FarPartnerAuto(true),
            new ClosePartnerAuto(true),
            new ParkAuto(true)
            // Add more autos here
    };

    private int selectedIndex = 0;
    private AutoRoutine selectedAuto;

    // ───────────────────────── Park ─────────────────────────
    private final String[] parkOptions = {"Top", "Bottom"};
    private int selectedPark = 1;
    private boolean parkTop = false; // false = bottom

    // ═════════════════════════ INIT ═════════════════════════
    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        PoseStorage.lastAutoPose = null;
        Scheduler.reset();
        selectedAuto = currentList()[selectedIndex];
    }

    // ═════════════════════════ INIT LOOP ═════════════════════════
    @Override
    public void init_loop() {
        boolean up = gamepad1.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed();
        boolean a = gamepad1.aWasPressed();
        boolean b = gamepad1.bWasPressed();

        switch (stage) {
            case ALLIANCE:
                if (down) selectedOption_Alliance = (selectedOption_Alliance + 1) % options.length;
                if (up)   selectedOption_Alliance = (selectedOption_Alliance - 1 + options.length) % options.length;
                if (a) {
                    selectedIndex = 0;
                    selectedAuto = currentList()[selectedIndex];
                    stage = Stage.AUTO;
                }
                telemetry.addLine("=== ALLIANCE SELECT ===");
                for (int i = 0; i < options.length; i++) {
                    telemetry.addData(i == selectedOption_Alliance ? "> " : "  ", options[i]);
                }
                telemetry.addLine("DPAD up/down, A to confirm");
                break;

            case AUTO:
                AutoRoutine[] list = currentList();
                if (down) selectedIndex = (selectedIndex + 1) % list.length;
                if (up)   selectedIndex = (selectedIndex - 1 + list.length) % list.length;
                selectedAuto = list[selectedIndex];
                if (a) stage = Stage.PARK;      // park choice only starts now
                if (b) stage = Stage.ALLIANCE;
                telemetry.addLine("=== AUTO SELECT ===");
                telemetry.addData("Alliance", options[selectedOption_Alliance]);
                telemetry.addData("Auto", selectedAuto.getClass().getSimpleName());
                telemetry.addLine("DPAD up/down, A to confirm, B to go back");
                break;

            case PARK:
                if (down) selectedPark = (selectedPark + 1) % parkOptions.length;
                if (up)   selectedPark = (selectedPark - 1 + parkOptions.length) % parkOptions.length;
                if (a) stage = Stage.READY;
                if (b) stage = Stage.AUTO;
                telemetry.addLine("=== PARK SELECT ===");
                telemetry.addData("Alliance", options[selectedOption_Alliance]);
                telemetry.addData("Auto", selectedAuto.getClass().getSimpleName());
                for (int i = 0; i < parkOptions.length; i++) {
                    telemetry.addData(i == selectedPark ? "> " : "  ", parkOptions[i]);
                }
                telemetry.addLine("DPAD up/down, A to confirm, B to go back");
                break;

            case READY:
                if (b) stage = Stage.PARK;
                telemetry.addLine("=== READY ===");
                telemetry.addData("Alliance", options[selectedOption_Alliance]);
                telemetry.addData("Auto", selectedAuto.getClass().getSimpleName());
                telemetry.addData("Park", parkTop ? "TOP" : "BOTTOM");
                telemetry.addLine("Press START to run (B to edit)");
                break;
        }
        telemetry.update();
    }

    // ═════════════════════════ START ═════════════════════════
    @Override
    public void start() {
        AutoConfig.parkTop = parkTop;       // must be set BEFORE build()
        robot.follower.setPose(selectedAuto.getStartPose());
        Scheduler.schedule(selectedAuto.build(robot));
    }

    // ═════════════════════════ LOOP ═════════════════════════
    @Override
    public void loop() {
        robot.periodic();
        Scheduler.execute();

        PoseStorage.save(robot.follower.pose());
    }

    // ═════════════════════════ STOP ═════════════════════════
    @Override
    public void stop() {
        if (robot != null) {
            PoseStorage.save(robot.follower.pose());
        }
    }

    // ═════════════════════════ HELPERS ═════════════════════════
    private AutoRoutine[] currentList() {
        return selectedOption_Alliance == 0 ? blue_auto : red_autos;
    }
}