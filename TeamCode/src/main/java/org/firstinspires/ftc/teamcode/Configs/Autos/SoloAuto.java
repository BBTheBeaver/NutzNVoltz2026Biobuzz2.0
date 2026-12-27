
package org.firstinspires.ftc.teamcode.Configs.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Gate;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Hood;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Transfer;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.Configs.Globals.Constants;
import org.firstinspires.ftc.teamcode.Configs.Helper.AutoConfig;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;

public class SoloAuto implements AutoRoutine {

    // ═════════════════════════ POSE FACTORIES ═════════════════════════

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();


    // ═════════════════════════ PATH POSES ═════════════════════════

    private final Pose start = poseFactory.of(55.0581, 6.2416, 90);
    private final Pose intakeGarden = poseFactory.of(8.5286, 6.6, 180);
    private final Pose intakeGardenSlowStart = poseFactory.of(20, 6.47, 180);
    private final Pose gardenDriveShoot = poseFactory.of(46.6213, 120.9297, 90);
    private final Pose gardenDriveShootControl1 = poseFactory.of(26.735, 81.7976, 0);
    private final Pose gardenDriveShootSegment1Start = poseFactory.of(46.6213, 120.9297, 180);
    private final Pose gardenDriveShootSegment1End = poseFactory.of(46.6213, 120.9297, 76);
    private final Pose gardenDriveShootSegment3Start = poseFactory.of(46.6213, 120.9297, 65.8251);
    private final Pose gardenDriveShootSegment3End = poseFactory.of(46.6213, 120.9297, 90);
    private final Pose intakeFlowerAndShoot = poseFactory.of(46.62, 127.2, 90);
    private final Pose driveToFlower = poseFactory.of(16.9295, 46.5424, 180);
    private final Pose driveToFlowerSegment1Heading = poseFactory.of(16.9295, 46.5424, 90);
    private final Pose driveToFlowerSegment3Start = poseFactory.of(16.9295, 46.5424, 69.7911);
    private final Pose driveToFlowerSegment3End = poseFactory.of(16.9295, 46.5424, 180);
    private final Pose intakeFlower = poseFactory.of(13.6806, 46.509, 180);
    private final Pose flowerToShoot = poseFactory.of(57.1823, 125.1852, 35.0605);
    private final Pose flowerToShootControl1 = poseFactory.of(30.741, 42.1923, 0);
    private final Pose flowerToShootControl2 = poseFactory.of(24.8948, 102.5264, 0);
    private final Pose flowerToShootSegment1Heading = poseFactory.of(57.1823, 125.1852, 180);

    private final Pose driveToPark = poseFactory.of(11.1742, 75.7821, 48.3167);
    private final Pose parkTop = poseFactory.of(10.929, 119.679, 0);
    private final Pose parkBottom = poseFactory.of(10.929, 95, 0);




    // ═════════════════════════ AUTO SETTINGS ═════════════════════════

    private final boolean blue;
    private final double[] goal;
    private final double[] speedGoal;

    public SoloAuto(boolean blue) {
        this.blue = blue;
        this.goal = blue ? Constants.GOAL_POSE_BLUE : Constants.GOAL_POSE_RED;
        this.speedGoal = blue ? Constants.GOAL_POSE_BLUE_SPEED : Constants.GOAL_POSE_RED_SPEED;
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
        Flywheel flywheel = new Flywheel(robot.flywheel, robot.flywheel2);
        Intake intake = new Intake(robot.intake);
        Transfer transfer = new Transfer(robot.transfer);
        Ramp ramp = new Ramp(robot.left_ramp_servo, robot.right_ramp_servo);
        Gate gate = new Gate(robot.gate);
        Turret turret = new Turret(robot.leftTurretServo, robot.rightTurretServo);
        Hood hood = new Hood(robot.hood);

        Command rampDown = instant(ramp::down);
        Command rampUp = instant(ramp::up);
        Command intakeOn = instant(intake::on);
        Command intakeOff = instant(intake::off);
        Command shoot = Shoot.auto(gate, intake, transfer);

        Command aimAndSpin = infinite(() -> {
            turret.update(robot, goal, speedGoal);
            flywheel.spin(turret.getSpeedDistanceToGoal());
            hood.setPosition(turret.getSpeedDistanceToGoal());
        });

        Command parkRoutine;

        if (AutoConfig.parkTop) {
            parkRoutine = follow(robot.follower, park());
        } else {
            parkRoutine = sequential(
                    follow(robot.follower, driveToPark()),
                    follow(robot.follower, park())
            );
        }

        return deadline(
                sequential(
                        shoot,

                        intakeOn,
                        follow(robot.follower, intakeGarden()),
                        waitMs(750),

                        intakeOff,
                        follow(robot.follower, gardenDriveShoot()),

                        parallel(
                                shoot,
                                rampDown
                        ),

                        intakeOn,
                        follow(robot.follower, intakeFlowerAndShoot()),
                        waitMs( 700),
                        shoot,
                        intakeOff,

                        follow(robot.follower, driveToFlower()),
                        intakeOn,
                        follow(robot.follower, intakeFlower()),

                        parallel(
                                follow(robot.follower, flowerToShoot()),
                                sequential(
                                        waitMs(500),
                                        intakeOff
                                )
                        ),
                        shoot,

                        rampUp,
                        parkRoutine
                ),
                aimAndSpin
        );
    }


    // ═════════════════════════ PATH 1–5 ═════════════════════════

    public Path intakeGarden() {
        Path fast = Paths.line(start, intakeGardenSlowStart)
                .constant(intakeGardenSlowStart);

        Path slow = Paths.line(intakeGardenSlowStart, intakeGarden)
                .constant(intakeGarden)
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(0.4));

        return Paths.path(fast, slow);
    }

    public Path gardenDriveShoot() {
        return Paths.curve(intakeGarden, gardenDriveShootControl1, gardenDriveShoot).heading(Interpolator.piecewise().until(0.3016, Interpolator.linear(gardenDriveShootSegment1Start, gardenDriveShootSegment1End)).until(0.9012, Interpolator.tangent).until(1, Interpolator.linear(gardenDriveShootSegment3Start, gardenDriveShootSegment3End)));
    }

    public Path intakeFlowerAndShoot() {
        return Paths.line(gardenDriveShoot, intakeFlowerAndShoot).constant(intakeFlowerAndShoot);
    }

    public Path driveToFlower() {
        return Paths.line(intakeFlowerAndShoot, driveToFlower).heading(Interpolator.piecewise().until(0.1193, Interpolator.constant(driveToFlowerSegment1Heading)).until(0.75, Interpolator.tangent.reverse()).until(1, Interpolator.linear(driveToFlowerSegment3Start, driveToFlowerSegment3End)));
    }

    public Path intakeFlower() {
        return Paths.line(driveToFlower, intakeFlower).constant(intakeFlower);
    }

    public Path flowerToShoot() {
        return Paths.curve(intakeFlower, flowerToShootControl1, flowerToShootControl2, flowerToShoot).heading(Interpolator.piecewise().until(0.0882, Interpolator.constant(flowerToShootSegment1Heading)).until(1, Interpolator.tangent));
    }

    public Path driveToPark() {
        return Paths.line(m(flowerToShoot), m(driveToPark)).reverseTangent();
    }

    public Path park() {
        if (AutoConfig.parkTop) {
            return Paths.line(m(flowerToShoot), m(parkTop)).constant(m(parkTop));
        }
        return Paths.line(m(driveToPark), m(parkBottom)).constant(m(parkBottom));
    }

}
