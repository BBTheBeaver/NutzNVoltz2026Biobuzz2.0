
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

import java.util.function.BooleanSupplier;

public class FarPartnerAuto implements AutoRoutine {

    // ═════════════════════════ POSE FACTORIES ═════════════════════════

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();


    // ═════════════════════════ PATH POSES ═════════════════════════

    private final Pose start = poseFactory.of(63.8755, 132.082, 90);
    private final Pose waitForTip = poseFactory.of(46.82, 121.8945, 90);
    private final Pose flowerTake = poseFactory.of(46.6606, 128.5607, 90);
    private final Pose readyToPark = poseFactory.of(46.5407, 121.89, 90);

    private final Pose driveToPark = poseFactory.of(11.1742, 75.7821, 48.3167);
    private final Pose parkTop = poseFactory.of(10.929, 119.679, 0);
    private final Pose parkBottom = poseFactory.of(10.929, 95, 0);



    // ═════════════════════════ AUTO SETTINGS ═════════════════════════

    private final boolean blue;
    private final double[] goal;
    private final double[] speedGoal;


    public FarPartnerAuto(boolean blue) {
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
                        follow(robot.follower, waitForTip()),
                        rampDown,
                        waitUntil(seesTag),
                        shoot,

                        intakeOn,
                        follow(robot.follower, flowerTake()),
                        waitMs(1000),

                        shoot,
                        intakeOff,

                        follow(robot.follower, readyToPark()),
                        rampUp,

                        parkRoutine

                        //add Park
                ),
                aimAndSpin

        );
    }


    // ═════════════════════════ PATHS ═════════════════════════

    public Path waitForTip() {
        return Paths.line(start, waitForTip).constant(waitForTip);
    }

    public Path flowerTake() {
        return Paths.line(waitForTip, flowerTake).constant(flowerTake);
    }

    public Path readyToPark() {
        return Paths.line(flowerTake, readyToPark).constant(readyToPark);
    }


    public Path driveToPark() {
        return Paths.line(m(driveToPark), m(driveToPark)).reverseTangent();
    }

    public Path park() {
        if (AutoConfig.parkTop) {
            return Paths.line(m(driveToPark), m(parkTop)).constant(m(parkTop));
        }
        return Paths.line(m(driveToPark), m(parkBottom)).constant(m(parkBottom));
    }


}
