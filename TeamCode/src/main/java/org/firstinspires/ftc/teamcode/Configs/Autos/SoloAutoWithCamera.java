package org.firstinspires.ftc.teamcode.Configs.Autos;

import static com.pedropathing.ivy.commands.Commands.conditional;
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
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Limelight;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Transfer;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.Configs.Globals.Constants;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;
import org.firstinspires.ftc.teamcode.Configs.Helper.AutoConfig;

public class SoloAutoWithCamera implements AutoRoutine {

    // ═════════════════════════ POSE FACTORIES ═════════════════════════

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();


    // ═════════════════════════ PATH POSES ═════════════════════════

    private final Pose start = poseFactory.of(55.0581, 6.2416, 90);
    private final Pose intakeGarden = poseFactory.of(8.5286, 6.6, 180);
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

    private final Pose ifPreloadsDIdntTipHIve = poseFactory.of(55.3849, 8.5279, -90);
    private final Pose ifPreloadsDIdntTipHIveControl1 = poseFactory.of(64.5565, 120.2829, 0);
    private final Pose ifPreloadsDIdntTipHIveSegment2Start = poseFactory.of(55.3849, 8.5279, -94.2376);
    private final Pose ifPreloadsDIdntTipHIveSegment2End = poseFactory.of(55.3849, 8.5279, 270);
    private final Pose ifPreloadsDidntTipHiveIntakeFlowerAndShoot = poseFactory.of(46.62, 120.93, 90);
    private final Pose ifPreloadsDidntTipHiveIntakeFlowerAndShootControl1 = poseFactory.of(64.56, 120, 0);
    private final Pose ifPreloadsDidntTipHiveIntakeFlowerAndShootSegment2Start = poseFactory.of(46.62, 120.93, -81.742);
    private final Pose ifPreloadsDidntTipHiveIntakeFlowerAndShootSegment2End = poseFactory.of(46.62, 120.93, 90);

    private final Pose ifSecondTipHappened = poseFactory.of(55.7534, 9.2034, 89.2942);
    private final Pose ifSecondTipHappenedPark = poseFactory.of(11.8882, 93.7174, -90);
    private final Pose ifSecondTipHappenedParkSegment1Heading = poseFactory.of(11.8882, 93.7174, 270);
    private final Pose ifSecondTipHappenedParkSegment3Start = poseFactory.of(11.8882, 93.7174, 0);
    private final Pose ifSecondTipHappenedParkSegment3End = poseFactory.of(11.8882, 93.7174, 270);


    // ═════════════════════════ AUTO SETTINGS ═════════════════════════

    private final boolean blue;
    private final double[] goal;
    private final double[] speedGoal;

    public SoloAutoWithCamera(boolean blue) {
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
        Limelight limelight = new Limelight(robot.limelight);

        limelight.start();

        Command rampDown = instant(ramp::down);
        Command rampUp = instant(ramp::up);
        Command intakeOn = instant(intake::on);
        Command intakeOff = instant(intake::off);
        Command shoot = Shoot.auto(gate, intake, transfer);

        // Runs the whole auto: aims the turret, sets flywheel speed and hood from the distance
        Command aimAndSpin = infinite(() -> {
            turret.update(robot, goal, speedGoal);
            flywheel.spin(turret.getSpeedDistanceToGoal());
            hood.setPosition(turret.getSpeedDistanceToGoal());
        });

        // Normal park (no second tip). Top park is one path, bottom park is two.
        Command parkNormal;

        if (AutoConfig.parkTop) {
            parkNormal = follow(robot.follower, park());
        } else {
            parkNormal = sequential(
                    follow(robot.follower, driveToPark()),
                    follow(robot.follower, park())
            );
        }

        // Check if the preloads tipped the hive
        Command tip1 = sequential(
                waitMs(300),
                conditional(
                        () -> limelight.hasTag(blue),
                        parallel(shoot, rampDown),
                        sequential(
                                follow(robot.follower, ifPreloadsDidntTipHive()),
                                shoot,
                                parallel(
                                        follow(robot.follower, ifPreloadsDidntTipHiveIntakeFlowerAndShoot()),
                                        sequential(waitMs(700), rampDown)
                                )
                        )
                )
        );

        // Check if the second tip happened
        Command tip2 = sequential(
                waitMs(300),
                conditional(
                        () -> limelight.hasTag(blue),
                        sequential(parallel(shoot, rampUp), parkNormal),
                        sequential(
                                follow(robot.follower, ifSecondTipHappened()),
                                shoot,
                                follow(robot.follower, ifSecondTipHappenedPark())
                        )
                )
        );

        return deadline(
                sequential(
                        shoot,

                        intakeOn,
                        follow(robot.follower, intakeGarden()),
                        waitMs(750),

                        intakeOff,
                        follow(robot.follower, gardenDriveShoot()),

                        tip1,

                        intakeOn,
                        follow(robot.follower, intakeFlowerAndShoot()),
                        waitMs(700),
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

                        tip2
                ),
                aimAndSpin
        );
    }


    // ═════════════════════════ PATHS ═════════════════════════

    public Path intakeGarden() {
        return Paths.line(m(start), m(intakeGarden))
                .constant(m(intakeGarden));
    }

    public Path gardenDriveShoot() {
        return Paths.curve(m(intakeGarden), m(gardenDriveShootControl1), m(gardenDriveShoot))
                .heading(Interpolator.piecewise()
                        .until(0.3016, Interpolator.linear(m(gardenDriveShootSegment1Start), m(gardenDriveShootSegment1End)))
                        .until(0.9012, Interpolator.tangent)
                        .until(1, Interpolator.linear(m(gardenDriveShootSegment3Start), m(gardenDriveShootSegment3End))));
    }

    public Path intakeFlowerAndShoot() {
        return Paths.line(m(gardenDriveShoot), m(intakeFlowerAndShoot))
                .constant(m(intakeFlowerAndShoot));
    }

    public Path driveToFlower() {
        return Paths.line(m(intakeFlowerAndShoot), m(driveToFlower))
                .heading(Interpolator.piecewise()
                        .until(0.1193, Interpolator.constant(m(driveToFlowerSegment1Heading)))
                        .until(0.75, Interpolator.tangent.reverse())
                        .until(1, Interpolator.linear(m(driveToFlowerSegment3Start), m(driveToFlowerSegment3End))));
    }

    public Path intakeFlower() {
        return Paths.line(m(driveToFlower), m(intakeFlower))
                .constant(m(intakeFlower));
    }

    public Path flowerToShoot() {
        return Paths.curve(m(intakeFlower), m(flowerToShootControl1), m(flowerToShootControl2), m(flowerToShoot))
                .heading(Interpolator.piecewise()
                        .until(0.0882, Interpolator.constant(m(flowerToShootSegment1Heading)))
                        .until(1, Interpolator.tangent));
    }

    public Path driveToPark() {
        return Paths.line(m(flowerToShoot), m(driveToPark))
                .reverseTangent();
    }

    public Path park() {
        if (AutoConfig.parkTop) {
            return Paths.line(m(flowerToShoot), m(parkTop)).constant(m(parkTop));
        }
        return Paths.line(m(driveToPark), m(parkBottom)).constant(m(parkBottom));
    }

    public Path ifPreloadsDidntTipHive() {
        return Paths.curve(m(gardenDriveShoot), m(ifPreloadsDIdntTipHIveControl1), m(ifPreloadsDIdntTipHIve))
                .heading(Interpolator.piecewise()
                        .until(0.9113, Interpolator.tangent)
                        .until(1, Interpolator.linear(m(ifPreloadsDIdntTipHIveSegment2Start), m(ifPreloadsDIdntTipHIveSegment2End))));
    }

    public Path ifPreloadsDidntTipHiveIntakeFlowerAndShoot() {
        return Paths.curve(m(ifPreloadsDIdntTipHIve), m(ifPreloadsDidntTipHiveIntakeFlowerAndShootControl1), m(ifPreloadsDidntTipHiveIntakeFlowerAndShoot))
                .heading(Interpolator.piecewise()
                        .until(0.798, Interpolator.tangent.reverse())
                        .until(1, Interpolator.linear(m(ifPreloadsDidntTipHiveIntakeFlowerAndShootSegment2Start), m(ifPreloadsDidntTipHiveIntakeFlowerAndShootSegment2End))));
    }

    public Path ifSecondTipHappened() {
        return Paths.line(m(flowerToShoot), m(ifSecondTipHappened))
                .reverseTangent();
    }

    public Path ifSecondTipHappenedPark() {
        return Paths.line(m(ifSecondTipHappened), m(ifSecondTipHappenedPark))
                .heading(Interpolator.piecewise()
                        .until(0.069, Interpolator.constant(m(ifSecondTipHappenedParkSegment1Heading)))
                        .until(0.8867, Interpolator.tangent)
                        .until(1, Interpolator.linear(m(ifSecondTipHappenedParkSegment3Start), m(ifSecondTipHappenedParkSegment3End))));
    }
}