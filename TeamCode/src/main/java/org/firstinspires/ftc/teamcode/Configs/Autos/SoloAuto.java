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
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.Commands.Shoot;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.Commands.SpinFlywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Gate;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Transfer;
import org.firstinspires.ftc.teamcode.Configs.Globals.AutoConfig;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;

import java.util.function.BooleanSupplier;

public class SoloAuto implements AutoRoutine {

    // ═════════════════════════ POSE FACTORIES ═════════════════════════

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();


    // ═════════════════════════ PATH POSES ═════════════════════════

    private final Pose start = poseFactory.of(53.6703, 8.8583, 270);
    private final Pose gardenPosition = poseFactory.of(18, 5.5, 180);
    private final Pose gardenPositionControl1 = poseFactory.of(46.0781, 18.5916, 0);
    private final Pose intakeGarden = poseFactory.of(7.2, 5.5, 180);
    private final Pose gardenDriveShoot = poseFactory.of(55, 125, 90);
    private final Pose gardenDriveShootControl1 = poseFactory.of(26.735, 81.7976, 0);
    private final Pose gardenDriveShootControl2 = poseFactory.of(28.2555, 94.2747, 0);
    private final Pose gardenDriveShootSegment1Start = poseFactory.of(55, 125, 180);
    private final Pose gardenDriveShootSegment1End = poseFactory.of(55, 125, 76);
    private final Pose gardenDriveShootSegment3Start = poseFactory.of(55, 125, 52.0024);
    private final Pose gardenDriveShootSegment3End = poseFactory.of(55, 125, 90);
    private final Pose flowerGetReady = poseFactory.of(44.78, 117, 90);
    private final Pose flowerTake1 = poseFactory.of(44.783, 127.2, 90);
    private final Pose flowerToShoot = poseFactory.of(55, 125, 90);
    private final Pose driveToFlower = poseFactory.of(22.5336, 46.9187, -180);
    private final Pose driveToFlowerControl1 = poseFactory.of(50.058, 113.3173, 0);
    private final Pose driveToFlowerControl2 = poseFactory.of(21.1203, 95.668, 0);
    private final Pose driveToFlowerSegment1Start = poseFactory.of(22.5336, 46.9187, 90);
    private final Pose driveToFlowerSegment1End = poseFactory.of(22.5336, 46.9187, -123);
    private final Pose driveToFlowerSegment3Start = poseFactory.of(22.5336, 46.9187, -95.3173);
    private final Pose driveToFlowerSegment3End = poseFactory.of(22.5336, 46.9187, 180);
    private final Pose flowerTake2 = poseFactory.of(12.1, 46.92, 180);
    private final Pose flowerToShoot2 = poseFactory.of(55, 125, 90);
    private final Pose flowerToShoot2Control1 = poseFactory.of(38.1677, 45.0752, 0);
    private final Pose flowerToShoot2Control2 = poseFactory.of(18.1063, 76.8121, 0);
    private final Pose flowerToShoot2Control3 = poseFactory.of(32.4142, 96.6471, 0);
    private final Pose flowerToShoot2Control4 = poseFactory.of(36.885, 96.2628, 0);
    private final Pose flowerToShoot2Segment1Heading = poseFactory.of(55, 125, 180);
    private final Pose flowerToShoot2Segment2Start = poseFactory.of(55, 125, 180);
    private final Pose flowerToShoot2Segment2End = poseFactory.of(55, 125, 75);
    private final Pose flowerToShoot2Segment4Start = poseFactory.of(55, 125, 56.5577);
    private final Pose flowerToShoot2Segment4End = poseFactory.of(55, 125, 90);
    private final Pose driveToPark = poseFactory.of(11.1742, 75.7821, 48.3167);
    private final Pose parkTop = poseFactory.of(10.929, 119.679, 0);
    private final Pose parkBottom = poseFactory.of(10.929, 95, 0);



    // ═════════════════════════ AUTO SETTINGS ═════════════════════════

    private final boolean blue;

    public SoloAuto(boolean blue) {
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

        Command rampDown = instant(ramp::down);
        Command rampUp = instant(ramp::up);
        Command intakeOn = instant(intake::on);
        Command intakeOff = instant(intake::off);
        Command shoot = Shoot.auto(gate, intake, transfer);
        BooleanSupplier upToSpeed = flywheel::isAtSpeed;

        return deadline(
                sequential(
                        waitUntil(upToSpeed),
                        waitMs(100),
                        shoot,

                        intakeOn,
                        follow(robot.follower, gardenPosition()),

                        deadline(
                                waitMs(2000),
                                follow(robot.follower, intakeGarden())
                        ),



                        intakeOff,
                        follow(robot.follower, gardenDriveShoot()),

                        shoot,

                        follow(robot.follower, flowerGetReady()),
                        intakeOn,
                        rampDown,
                        waitMs(800),
                        deadline(
                                waitMs(1500),
                                follow(robot.follower, flowerTake1())
                        ),
                        parallel(
                                follow(robot.follower, flowerToShoot()),
                                sequential(
                                        waitMs(100),
                                        rampUp,
                                        waitMs(500),
                                        intakeOff
                                )
                        ),
                        waitMs(200),
                        shoot,

                        follow(robot.follower, driveToFlower()),
                        intakeOn,
                        rampDown,
                        waitMs(800),
                        deadline(
                                waitMs(1500),
                                follow(robot.follower, flowerTake2())
                        ),
                        parallel(
                                follow(robot.follower, flowerToShoot2()),
                                sequential(
                                        waitMs(200),
                                        rampUp,
                                        waitMs(500),
                                        intakeOff
                                )
                        ),
                        waitMs(200),
                        shoot,

                        follow(robot.follower, driveToPark()),
                        follow(robot.follower, park())

                ),
                SpinFlywheel.on(flywheel)
        );
    }


    // ═════════════════════════ PATH 1–10 ═════════════════════════

    public Path gardenPosition() {
        return Paths.curve(m(start), m(gardenPositionControl1), m(gardenPosition)).linear(m(start), m(gardenPosition));
    }

    public Path intakeGarden() {
        return Paths.line(m(gardenPosition), m(intakeGarden)).constant(m(intakeGarden)).with(PedroConstants.foresightConfig.maxPathSpeed.at(0.4));
    }

    public Path gardenDriveShoot() {
        return Paths.curve(m(intakeGarden), m(gardenDriveShootControl1), m(gardenDriveShootControl2), m(gardenDriveShoot)).heading(Interpolator.piecewise().until(0.3016, Interpolator.linear(m(gardenDriveShootSegment1Start), m(gardenDriveShootSegment1End))).until(0.9012, Interpolator.tangent).until(1, Interpolator.linear(m(gardenDriveShootSegment3Start), m(gardenDriveShootSegment3End)))).with(PedroConstants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path flowerGetReady() {
        return Paths.line(m(gardenDriveShoot), m(flowerGetReady)).constant(m(flowerGetReady));
    }

    public Path flowerTake1() {
        return Paths.line(m(flowerGetReady), m(flowerTake1)).constant(m(flowerTake1));
    }

    public Path flowerToShoot() {
        return Paths.line(m(flowerTake1), m(flowerToShoot)).constant(m(flowerToShoot));
    }

    public Path driveToFlower() {
        return Paths.curve(m(flowerToShoot), m(driveToFlowerControl1), m(driveToFlowerControl2), m(driveToFlower)).heading(Interpolator.piecewise().until(0.1627, Interpolator.linear(m(driveToFlowerSegment1Start), m(driveToFlowerSegment1End))).until(0.8456, Interpolator.tangent).until(1, Interpolator.linear(m(driveToFlowerSegment3Start), m(driveToFlowerSegment3End))));
    }

    public Path flowerTake2() {
        return Paths.line(m(driveToFlower), m(flowerTake2)).constant(m(flowerTake2));
    }

    public Path flowerToShoot2() {
        return Paths.curve(m(flowerTake2), m(flowerToShoot2Control1), m(flowerToShoot2Control2), m(flowerToShoot2Control3), m(flowerToShoot2Control4), m(flowerToShoot2)).heading(Interpolator.piecewise().until(0.0845, Interpolator.constant(m(flowerToShoot2Segment1Heading))).until(0.1904, Interpolator.linear(m(flowerToShoot2Segment2Start), m(flowerToShoot2Segment2End))).until(0.9272, Interpolator.tangent).until(1, Interpolator.linear(m(flowerToShoot2Segment4Start), m(flowerToShoot2Segment4End))));
    }
    public Path driveToPark() {
        return Paths.line(m(flowerToShoot2), m(driveToFlower)).reverseTangent();
    }

    public Path park() {
        if(AutoConfig.parkTop){
            return Paths.line(m(driveToFlower), m(parkTop)).constant(m(parkTop));
        }
        return Paths.line(m(driveToFlower), m(parkBottom)).constant(m(parkBottom));
    }

}