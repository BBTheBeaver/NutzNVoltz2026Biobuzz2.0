
package org.firstinspires.ftc.teamcode.Configs.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Flywheel;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.Configs.CommandBase.SubSystems.Ramp;
import org.firstinspires.ftc.teamcode.Configs.Globals.AutoConfig;
import org.firstinspires.ftc.teamcode.Configs.Globals.Robot;
import org.firstinspires.ftc.teamcode.OpMode.Auto;

public class ParkAuto implements AutoRoutine {

    // ═════════════════════════ POSE FACTORIES ═════════════════════════

    private final PoseFactory mirroredFactory = PoseFactory.radians().mirrorX(70.75).mirrorY(70.75);
    private final PoseFactory poseFactory = PoseFactory.degrees();


    // ═════════════════════════ PATH POSES ═════════════════════════

    private final Pose start = poseFactory.of(23.8731, 132.3843, 270);
    private final Pose path1 = poseFactory.of(13, 132.3843, 270);
    private final Pose point2Bottom = poseFactory.of(13, 95, 270);
    private final Pose point2Top = poseFactory.of(13, 119, 270);


    // ═════════════════════════ AUTO SETTINGS ═════════════════════════

    private final boolean blue;

    public ParkAuto(boolean blue) {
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

    @Override
    public Command build(Robot robot) {
        Flywheel flywheel = new Flywheel(robot.flywheel);
        Intake intake = new Intake(robot.intake);
        Ramp ramp = new Ramp(robot.left_ramp_servo, robot.right_ramp_servo);

        return sequential(
                follow(robot.follower, path1()),
                waitMs(25000),
                follow(robot.follower,path2())
        );
    }


    // ═════════════════════════ PATHS ═════════════════════════


    public Path path1() {
        return Paths.line(m(start), m(path1)).constant(m(path1));
    }

    public Path path2() {
        if(AutoConfig.parkTop){
            return Paths.line(m(path1), m(point2Top)).constant(m(point2Top));
        }
        return Paths.line(m(path1), m(point2Bottom)).constant(m(point2Bottom));
    }

}
