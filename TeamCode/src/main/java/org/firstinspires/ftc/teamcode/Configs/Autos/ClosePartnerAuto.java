
package org.firstinspires.ftc.teamcode.Configs.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.infinite;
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
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Gate;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Hood;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Limelight;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Transfer;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.Configs.Globals.Constants;
import org.firstinspires.ftc.teamcode.Configs.Helper.AutoConfig;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;

import java.util.function.BooleanSupplier;

public class ClosePartnerAuto implements AutoRoutine {

    // ═════════════════════════ POSE FACTORIES ═════════════════════════

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();


    // ═════════════════════════ PATH POSES ═════════════════════════

    private final Pose start = poseFactory.of(55.7093, 7.4185, 90);
    private final Pose garden = poseFactory.of(7.8712, 7.4185, 180);
    private final Pose intakeGardenSlowStart = poseFactory.of(20, 6.47, 180);
    private final Pose waitForTip = poseFactory.of(55.71, 7.3315, 180);
    private final Pose driveToFlower = poseFactory.of(18.2937, 47.0805, 180);
    private final Pose flowerTake = poseFactory.of(13.9779, 47.3157, 180);
    private final Pose shoot = poseFactory.of(55.71, 7.33, 180);


    private final Pose readyPark = poseFactory.of(35.3873, 107.6226, 0);
    private final Pose readyParkControl1 = poseFactory.of(27.499, 48.0432, 0);
    private final Pose readyParkSegment1Heading = poseFactory.of(35.3873, 107.6226, 180);
    private final Pose readyParkSegment3Start = poseFactory.of(35.3873, 107.6226, 84.29);
    private final Pose readyParkSegment3End = poseFactory.of(35.3873, 107.6226, 0);

    private final Pose driveToPark = poseFactory.of(11.1742, 75.7821, 48.3167);
    private final Pose parkTop = poseFactory.of(10.929, 119.679, 0);
    private final Pose parkBottom = poseFactory.of(10.929, 95, 0);



    // ═════════════════════════ AUTO SETTINGS ═════════════════════════

    private final boolean blue;
    private final double[] goal;
    private final double[] speedGoal;


    public ClosePartnerAuto(boolean blue) {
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

        Command rampDown = instant(ramp::down);
        Command rampUp = instant(ramp::up);
        Command intakeOn = instant(intake::on);
        Command intakeOff = instant(intake::off);
        Command shoot = Shoot.auto(gate, intake, transfer);

        BooleanSupplier seesTag = () -> limelight.hasTag(blue);

        Command aimAndSpin = infinite(() -> {
            turret.update(robot, goal, speedGoal);
            flywheel.spin(turret.getSpeedDistanceToGoal());
            hood.setPosition(turret.getSpeedDistanceToGoal());
        });

        Command parkRoutine;

        parkRoutine = follow(robot.follower, park());

        return deadline(
                sequential(
                        shoot,
                        intakeOn,

                        follow(robot.follower, garden()),
                        waitMs(1000),
                        follow(robot.follower, waitForTip()),

                        parallel(
                                waitUntil(seesTag),
                                intakeOff
                        ),
                        shoot,

                        parallel(
                                follow(robot.follower, driveToFlower()),
                                sequential(
                                        waitMs( 500),
                                        rampDown
                                )
                        ),

                        intakeOn,
                        follow(robot.follower, flowerTake()),
                        waitMs(750),

                        parallel(
                                follow(robot.follower, shoot()),
                                sequential(
                                        waitMs( 500),
                                        rampUp
                                )
                        ),
                        shoot,

                        follow(robot.follower, readyPark()),

                        follow(robot.follower, park())
                        //add Park
                ),
                aimAndSpin

        );
    }


    // ═════════════════════════ PATHS ═════════════════════════

    public Path garden() {
        Path fast = Paths.line(start, intakeGardenSlowStart)
                .constant(intakeGardenSlowStart);

        Path slow = Paths.line(intakeGardenSlowStart, garden)
                .constant(garden)
                .with(PedroConstants.foresightConfig.maxPathSpeed.at(0.3));

        return Paths.path(fast, slow);
    }

    public Path waitForTip() {
        return Paths.line(garden, waitForTip).constant(waitForTip);
    }

    public Path driveToFlower() {
        return Paths.line(waitForTip, driveToFlower).constant(driveToFlower);
    }

    public Path flowerTake() {
        return Paths.line(driveToFlower, flowerTake).constant(flowerTake);
    }

    public Path shoot() {
        return Paths.line(flowerTake, shoot).constant(shoot);
    }

    public Path readyPark() {
        return Paths.curve(shoot, readyParkControl1, readyPark).heading(Interpolator.piecewise().until(0.0517, Interpolator.constant(readyParkSegment1Heading)).until(0.936, Interpolator.tangent).until(1, Interpolator.linear(readyParkSegment3Start, readyParkSegment3End)));
    }

    public Path park() {
        if (AutoConfig.parkTop) {
            return Paths.line(m(driveToPark), m(parkTop)).constant(m(parkTop));
        }
        return Paths.line(m(driveToPark), m(parkBottom)).constant(m(parkBottom));
    }


}
