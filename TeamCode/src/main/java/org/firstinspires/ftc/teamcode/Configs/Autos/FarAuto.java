package org.firstinspires.ftc.teamcode.Configs.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.Commands.Shoot;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.Commands.SpinFlywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Gate;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Limelight;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Transfer;
import org.firstinspires.ftc.teamcode.Configs.Globals.AutoConfig;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;

import java.util.function.BooleanSupplier;

public class FarAuto implements AutoRoutine {

    // ═════════════════════════ POSE FACTORIES ═════════════════════════

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();


    // ═════════════════════════ PATH POSES ═════════════════════════

    private final Pose start = poseFactory.of(63.7249, 132.8241, 90);
    private final Pose shoot1 = poseFactory.of(55, 125, 90);
    private final Pose flowerGetReady = poseFactory.of(44.78, 117, 90);
    private final Pose flowerTake = poseFactory.of(44.78, 127.7, 90);
    private final Pose shoot2 = poseFactory.of(55, 125, 90);
    private final Pose park = poseFactory.of(11.6126, 120.4882, 5.9367);


    // ═════════════════════════ AUTO SETTINGS ═════════════════════════

    private final boolean blue;

    public FarAuto(boolean blue) {
        this.blue = blue;
    }


    // ═════════════════════════ POSE HELPERS ═════════════════════════

    private Pose m(Pose pose) {
        if (blue) {
            return mirroredFactory.of(pose.x(), pose.y(), pose.heading());
        }
        return pose;
    }

    @Override
    public Pose getStartPose() {
        return m(start);
    }


    // ═════════════════════════ AUTO BUILD ═════════════════════════
    public Command build(Robot robot) {
        Flywheel flywheel = new Flywheel(robot.flywheel);
        Intake intake = new Intake(robot.intake);
        Transfer transfer = new Transfer(robot.transfer);
        Ramp ramp = new Ramp(robot.left_ramp_servo, robot.right_ramp_servo);
        Gate gate = new Gate(robot.gate);
        Limelight limelight = new Limelight(robot.limelight);

        Command rampDown = instant(ramp::down);
        Command rampUp = instant(ramp::up);
        Command intakeOn = instant(intake::on);
        Command intakeOff = instant(intake::off);
        Command shoot = Shoot.auto(gate, intake, transfer);
        BooleanSupplier seesTag = () -> limelight.hasTag(blue);

        return deadline(
                sequential(

                        follow(robot.follower, shoot1()),
                        waitMs(5000),
                        waitMs(800),
                        shoot,

                        follow(robot.follower, flowerGetReady()),
                        intakeOn,
                        rampDown,
                        waitMs(800),
                        deadline(
                                waitMs(1200),
                                follow(robot.follower, flowerTake())
                        ),

                        parallel(
                                follow(robot.follower, shoot2()),
                                sequential(
                                        waitMs(500),
                                        rampUp,
                                        waitMs(500),
                                        intakeOff
                                )
                        ),

                        shoot,

                        follow(robot.follower, park())

                ),
                SpinFlywheel.on(flywheel)
        );
    }


    // ═════════════════════════ PATHS ═════════════════════════

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path flowerGetReady() {
        return Paths.line(shoot1, flowerGetReady).constant(flowerGetReady);
    }

    public Path flowerTake() {
        return Paths.line(flowerGetReady, flowerTake).constant(flowerTake);
    }

    public Path shoot2() {
        return Paths.line(flowerTake, shoot2).constant(shoot2);
    }

    public Path park() {
        return Paths.line(shoot2, park).reverseTangent();
    }
}