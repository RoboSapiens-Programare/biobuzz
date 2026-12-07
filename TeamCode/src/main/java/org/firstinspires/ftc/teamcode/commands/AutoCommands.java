package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.robot.Robot;

public final class AutoCommands {
    private AutoCommands() {}

    public static Command wiggle(double distance, int rep) {
        Pose p = Robot.follower.pose();
        double dx = Math.cos(p.heading()) * distance / 2.0;
        double dy = Math.sin(p.heading()) * distance / 2.0;

        Pose a = p.plus(new Pose(-dx, -dy));
        Pose b = p.plus(new Pose(dx, dy));

        Path leave = Paths.line(p, a);
        Path back = Paths.line(a, b);
        Path fwd = Paths.line(b, a);
        Path rejoin = Paths.line(a, p);

        Command finalCommand = follow(Robot.follower, leave);

        int count = Math.max(0, rep);
        for (int i = 0; i < count; i++) {
            finalCommand.then(follow(Robot.follower, back));
            finalCommand.then(follow(Robot.follower, fwd));
        }

        finalCommand.then(follow(Robot.follower, rejoin));

        return finalCommand;
    }
}
