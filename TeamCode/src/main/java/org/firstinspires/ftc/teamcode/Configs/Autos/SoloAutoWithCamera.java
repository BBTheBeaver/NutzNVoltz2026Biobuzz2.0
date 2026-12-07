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
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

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
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;

import java.util.function.BooleanSupplier;

public class SoloAutoWithCamera implements AutoRoutine {

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(53.6703, 8.8583, 270);
    private final Pose path1 = poseFactory.of(34.0329, 5.5, 180);
    private final Pose path1Control1 = poseFactory.of(61.8548, 25.9729, 0);
    private final Pose point2 = poseFactory.of(8.5286, 5.5, 180);
    private final Pose point3Start = poseFactory.of(8.5286, 7.0361, 180);
    private final Pose point3 = poseFactory.of(55, 130, 90);
    private final Pose point3Control1 = poseFactory.of(22.9268, 91.2164, 0);
    private final Pose point4 = poseFactory.of(46.78, 117, 90);
    private final Pose point5 = poseFactory.of(44.783, 126, 90);
    private final Pose point6 = poseFactory.of(55, 125, 90);
    private final Pose point6Control1 = poseFactory.of(54.2433, 112.0087, 0);
    private final Pose point7Start = poseFactory.of(55, 130, 90);
    private final Pose point7 = poseFactory.of(22.5336, 46.9187, 180);
    private final Pose point7Control1 = poseFactory.of(64.5148, 117.5485, 0);
    private final Pose point7Control2 = poseFactory.of(5.4902, 99.0999, 0);
    private final Pose point8 = poseFactory.of(12.4396, 46.92, 180);
    private final Pose point9Start = poseFactory.of(12.4396, 46.92, 180);
    private final Pose point9 = poseFactory.of(57, 130, 90);
    private final Pose point9Control1 = poseFactory.of(32.9974, 38.462, 0);
    private final Pose point9Control2 = poseFactory.of(31.1169, 84.6312, 0);
    private final Pose point9Control3 = poseFactory.of(15.9879, 110.8011, 0);
    private final Pose point9Control4 = poseFactory.of(28.8085, 100.3223, 0);

    private final Pose point10Start = poseFactory.of(61.57, 132.25, 90);
    private final Pose point10Top = poseFactory.of(10.929, 119.679, 0);
    private final Pose point10Bottom = poseFactory.of(10.929, 90, 0);
    private final Pose point10Control1 = poseFactory.of(56.7371, 101.4707, 0);

    private final Pose path10Tipped = poseFactory.of(57, 8.8583, 270);
    private final Pose path11Tipped = poseFactory.of(11.5394, 119.5477, 180);
    private final Pose path11TippedControl1 = poseFactory.of(8.5673, 77.7944, 0);
    private final Pose path11TippedSegment1Heading = poseFactory.of(11.5394, 119.5477, 270);
    private final Pose path11TippedSegment2Start = poseFactory.of(11.5394, 119.5477, 270);
    private final Pose path11TippedSegment2End = poseFactory.of(11.5394, 119.5477, 180);

    private final boolean blue;

    public SoloAutoWithCamera(boolean blue) {
        this.blue = blue;
    }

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

    @Override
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
        BooleanSupplier upToSpeed = flywheel::isAtSpeed;

        // Evaluates Limelight at the moment path9 finishes, not at init/start
        Command chooseEnding = instant(() -> {
            if (limelight.hasTag(blue)) {
                Scheduler.schedule(deadline(
                        sequential(
                                shoot,
                                follow(robot.follower, path10())
                        ),
                        SpinFlywheel.on(flywheel)
                ));
            } else {
                Scheduler.schedule(deadline(
                        sequential(
                                follow(robot.follower, path10Tipped()),
                                shoot,
                                follow(robot.follower, path11Tipped())
                        ),
                        SpinFlywheel.on(flywheel)
                ));
            }
        });

        return deadline(
                sequential(
                        waitUntil(upToSpeed),
                        shoot,

                        intakeOn,
                        follow(robot.follower, path1()),
                        follow(robot.follower, path2()),
                        waitMs(1500),

                        intakeOff,
                        follow(robot.follower, path3()),

                        shoot,

                        follow(robot.follower, path4()),
                        intakeOn,
                        rampDown,
                        follow(robot.follower, path5()),
                        waitMs(1500),
                        parallel(
                                follow(robot.follower, path6()),
                                sequential(
                                        waitMs(100),
                                        rampUp,
                                        waitMs(500),
                                        intakeOff
                                )
                        ),

                        shoot,

                        follow(robot.follower, path7()),
                        rampDown,
                        follow(robot.follower, path8()),
                        waitMs(1500),
                        parallel(
                                follow(robot.follower, path9()),
                                sequential(
                                        waitMs(100),
                                        rampUp,
                                        waitMs(500),
                                        intakeOff
                                )
                        ),
                        waitMs(1000),

                        chooseEnding
                ),
                SpinFlywheel.on(flywheel)
        );
    }

    public Path path1() {
        return Paths.curve(m(start), m(path1Control1), m(path1)).linear(m(start), m(path1));
    }

    public Path path2() {
        return Paths.line(m(path1), m(point2)).constant(m(point2)).with(PedroConstants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path path3() {
        return Paths.curve(m(point3Start), m(point3Control1), m(point3)).linear(m(point3Start), m(point3)).with(PedroConstants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path path4() {
        return Paths.line(m(point3), m(point4)).constant(m(point4));
    }

    public Path path5() {
        return Paths.line(m(point4), m(point5)).constant(m(point5));
    }

    public Path path6() {
        return Paths.curve(m(point5), m(point6Control1), m(point6)).constant(m(point6));
    }

    public Path path7() {
        return Paths.curve(m(point7Start), m(point7Control1), m(point7Control2), m(point7)).linear(m(point7Start), m(point7));
    }

    public Path path8() {
        return Paths.line(m(point7), m(point8)).constant(m(point8));
    }

    public Path path9() {
        return Paths.curve(m(point9Start), m(point9Control1), m(point9Control2), m(point9Control3), m(point9Control4), m(point9))
                .linear(m(point9Start), m(point9));
    }

    public Path path10() {
        if (AutoConfig.parkTop) {
            return curve(m(point10Start), m(point10Control1), m(point10Top)).linear(m(point10Start), m(point10Top));
        }
        return curve(m(point10Start), m(point10Control1), m(point10Bottom)).linear(m(point10Start), m(point10Bottom));
    }

    public Path path10Tipped() {
        return Paths.line(m(point9), m(path10Tipped)).constant(m(path10Tipped));
    }

    public Path path11Tipped() {
        return Paths.curve(m(path10Tipped), m(path11TippedControl1), m(path11Tipped))
                .heading(Interpolator.piecewise()
                        .until(0.6103, Interpolator.constant(m(path11TippedSegment1Heading)))
                        .until(1, Interpolator.linear(m(path11TippedSegment2Start), m(path11TippedSegment2End))));
    }
}