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
    private final Pose gardenPosition = poseFactory.of(34.0329, 5.5, 180);
    private final Pose gardenPositionControl1 = poseFactory.of(46.0781, 18.5916, 0);
    private final Pose intakeGarden = poseFactory.of(7.5, 5.5, 180);
    private final Pose gardenDriveShoot = poseFactory.of(55, 125, 90);
    private final Pose gardenDriveShootControl1 = poseFactory.of(26.735, 81.7976, 0);
    private final Pose gardenDriveShootControl2 = poseFactory.of(28.2555, 94.2747, 0);
    private final Pose gardenDriveShootSegment1Start = poseFactory.of(55, 125, 180);
    private final Pose gardenDriveShootSegment1End = poseFactory.of(55, 125, 76);
    private final Pose gardenDriveShootSegment3Start = poseFactory.of(55, 125, 52.0422);
    private final Pose gardenDriveShootSegment3End = poseFactory.of(55, 125, 90);
    private final Pose flowerGetReady = poseFactory.of(44.78, 117, 90);
    private final Pose flowerTake1 = poseFactory.of(44.783, 126, 90);
    private final Pose flowerToShoot = poseFactory.of(55, 125, 90);
    private final Pose driveToFlower = poseFactory.of(22.5336, 46.9187, -180);
    private final Pose driveToFlowerControl1 = poseFactory.of(50.058, 113.3173, 0);
    private final Pose driveToFlowerControl2 = poseFactory.of(21.1203, 95.668, 0);
    private final Pose driveToFlowerSegment1Start = poseFactory.of(22.5336, 46.9187, 90);
    private final Pose driveToFlowerSegment1End = poseFactory.of(22.5336, 46.9187, -123);
    private final Pose driveToFlowerSegment3Start = poseFactory.of(22.5336, 46.9187, -95.3173);
    private final Pose driveToFlowerSegment3End = poseFactory.of(22.5336, 46.9187, 180);
    private final Pose flowerTake2 = poseFactory.of(12.4396, 46.92, 180);
    private final Pose flowerToScanAndShoot = poseFactory.of(58.3, 125, 90);
    private final Pose flowerToScanAndShootControl1 = poseFactory.of(38.1677, 45.0752, 0);
    private final Pose flowerToScanAndShootControl2 = poseFactory.of(18.1063, 76.8121, 0);
    private final Pose flowerToScanAndShootControl3 = poseFactory.of(32.4142, 96.6471, 0);
    private final Pose flowerToScanAndShootControl4 = poseFactory.of(36.885, 96.2628, 0);
    private final Pose flowerToScanAndShootSegment1Heading = poseFactory.of(58.3, 125, 180);
    private final Pose flowerToScanAndShootSegment2Start = poseFactory.of(58.3, 125, 180);
    private final Pose flowerToScanAndShootSegment2End = poseFactory.of(58.3, 125, 75);
    private final Pose flowerToScanAndShootSegment4Start = poseFactory.of(58.3, 125, 52.2795);
    private final Pose flowerToScanAndShootSegment4End = poseFactory.of(58.3, 125, 90);
    private final Pose shoot = poseFactory.of(57.5, 8.6, 270);

    private final Pose parkTop = poseFactory.of(10.929, 119.679, 0);
    private final Pose parkBottom = poseFactory.of(10.929, 95, 0);

    private final Pose parkTippedControl1 = poseFactory.of(8.2546, 58.0129, 0);
    private final Pose parkTippedSegment1Start = poseFactory.of(12.6477, 93.8097, 270);
    private final Pose parkTippedSegment1End = poseFactory.of(12.6477, 93.8097, 127);
    private final Pose parkTippedSegment3Start = poseFactory.of(12.6477, 93.8097, 96.5638);
    private final Pose parkTippedSegment3End = poseFactory.of(12.6477, 93.8097, 0);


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
                                follow(robot.follower, park())
                        ),
                        SpinFlywheel.on(flywheel)
                ));
            } else {
                Scheduler.schedule(deadline(
                        sequential(
                                follow(robot.follower, shootTipped()),
                                shoot,
                                follow(robot.follower, parkTipped())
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
                        follow(robot.follower, gardenPosition()),
                        follow(robot.follower, intakeGarden()),
                        waitMs(1500),

                        intakeOff,
                        follow(robot.follower, gardenDriveShoot()),

                        shoot,

                        follow(robot.follower, flowerGetReady()),
                        intakeOn,
                        rampDown,
                        waitMs(1000),
                        follow(robot.follower, flowerTake1()),
                        waitMs(1500),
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
                        waitMs(1000),
                        follow(robot.follower, flowerTake2()),
                        waitMs(2000),
                        parallel(
                                follow(robot.follower, flowerToScanAndShoot()),
                                sequential(
                                        waitMs(100),
                                        rampUp,
                                        waitMs(500),
                                        intakeOff
                                )
                        ),
                        waitMs(200),
                        shoot,


                        chooseEnding
                ),
                SpinFlywheel.on(flywheel)
        );
    }

    public Path gardenPosition() {
        return Paths.curve(start, gardenPositionControl1, gardenPosition).linear(start, gardenPosition);
    }

    public Path intakeGarden() {
        return Paths.line(gardenPosition, intakeGarden).constant(intakeGarden);
    }

    public Path gardenDriveShoot() {
        return Paths.curve(intakeGarden, gardenDriveShootControl1, gardenDriveShootControl2, gardenDriveShoot).heading(Interpolator.piecewise().until(0.3016, Interpolator.linear(gardenDriveShootSegment1Start, gardenDriveShootSegment1End)).until(0.9012, Interpolator.tangent).until(1, Interpolator.linear(gardenDriveShootSegment3Start, gardenDriveShootSegment3End)));
    }

    public Path flowerGetReady() {
        return Paths.line(gardenDriveShoot, flowerGetReady).constant(flowerGetReady);
    }

    public Path flowerTake1() {
        return Paths.line(flowerGetReady, flowerTake1).constant(flowerTake1);
    }

    public Path flowerToShoot() {
        return Paths.line(flowerTake1, flowerToShoot).constant(flowerToShoot);
    }

    public Path driveToFlower() {
        return Paths.curve(flowerToShoot, driveToFlowerControl1, driveToFlowerControl2, driveToFlower).heading(Interpolator.piecewise().until(0.1627, Interpolator.linear(driveToFlowerSegment1Start, driveToFlowerSegment1End)).until(0.8456, Interpolator.tangent).until(1, Interpolator.linear(driveToFlowerSegment3Start, driveToFlowerSegment3End)));
    }

    public Path flowerTake2() {
        return Paths.line(driveToFlower, flowerTake2).constant(flowerTake2);
    }

    public Path flowerToScanAndShoot() {
        return Paths.curve(flowerTake2, flowerToScanAndShootControl1, flowerToScanAndShootControl2, flowerToScanAndShootControl3, flowerToScanAndShootControl4, flowerToScanAndShoot).heading(Interpolator.piecewise().until(0.0845, Interpolator.constant(flowerToScanAndShootSegment1Heading)).until(0.1904, Interpolator.linear(flowerToScanAndShootSegment2Start, flowerToScanAndShootSegment2End)).until(0.9272, Interpolator.tangent).until(1, Interpolator.linear(flowerToScanAndShootSegment4Start, flowerToScanAndShootSegment4End)));
    }

    public Path park() {
        if(AutoConfig.parkTop){
            return Paths.line(flowerToScanAndShoot, parkTop).constant(parkTop);
        }
        return Paths.line(flowerToScanAndShoot, parkBottom).constant(parkBottom);
    }

    public Path shootTipped() {
        return Paths.line(flowerToScanAndShoot, shoot).constant(shoot);
    }

    public Path parkTipped() {
        if(AutoConfig.parkTop) {
            return Paths.curve(shoot, parkTippedControl1, parkTop).heading(Interpolator.piecewise().until(0.2653, Interpolator.linear(parkTippedSegment1Start, parkTippedSegment1End)).until(0.8783, Interpolator.tangent).until(1, Interpolator.linear(parkTippedSegment3Start, parkTippedSegment3End)));
        }
        return Paths.curve(shoot, parkTippedControl1, parkBottom).heading(Interpolator.piecewise().until(0.2653, Interpolator.linear(parkTippedSegment1Start, parkTippedSegment1End)).until(0.8783, Interpolator.tangent).until(1, Interpolator.linear(parkTippedSegment3Start, parkTippedSegment3End)));


    }
}