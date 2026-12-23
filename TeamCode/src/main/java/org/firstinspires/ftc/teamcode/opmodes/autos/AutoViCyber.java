package org.firstinspires.ftc.teamcode.opmodes.autos;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.AutoOpMode;

@Autonomous(name = "ViCyber", group = "Autonomous")
public class AutoViCyber extends AutoOpMode {

    private final Pose start = poseFactory.of(7.7662, 130.7187, -90);
    private final Pose path1 = poseFactory.of(7.8454, 95.6833, -90);

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                /* DELAY FOR SYSTEM INIT */
                waitMs(1000),
                /* == FOLLOW PARK PATH == */
                follow(Robot.follower, path1()),
                /* == STOP == */
                AutoCommands.stopOpMode(this));
    }
}
