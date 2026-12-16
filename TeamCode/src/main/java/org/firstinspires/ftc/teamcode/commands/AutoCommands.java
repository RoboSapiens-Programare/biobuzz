package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Tracker;

public final class AutoCommands {
    private AutoCommands() {}

    public static Command fireShot(Robot robot) {
        return instant(() -> Tracker.setTrackingFrequency(80))
                .then(guardShot(robot))
                .then(waitUntil(robot.outtake::shootReady))
                .then(guardShot(robot))
                .then(RobotCommands.fireShooter(robot.outtake, robot.intake, robot.ledDriver)
                        .raceWith(waitMs(1500).then(RobotCommands.shooterTimeout(robot.intake, 500))));
    }

    private static Command guardShot(Robot robot) {
        return instant(() -> {
            if (robot.outtake.isShotSuppressed()) {
                Pose pose = Robot.follower.pose();
                robot.failAuto(String.format("Shot suppressed in no-fire zone at (%.1f, %.1f)", pose.x(), pose.y()));
            }
        });
    }

    public static Command followWithIntake(Path p, Robot robot, boolean wiggle) {
        Command c = sequential(RobotCommands.pullBalls(robot.intake), follow(Robot.follower, p));

        if (wiggle) {
            c = c.then(wiggle(1.0, 4)
                    .raceWith(RobotCommands.intakeTimeout(robot.intake, 1000)
                            .then(RobotCommands.idleIntake(robot.intake))));
        } else {
            c = c.then(RobotCommands.intakeTimeout(robot.intake, 1000).then(RobotCommands.idleIntake(robot.intake)));
        }

        return c;
    }

    public static Command followWithIntake(Path p, Robot robot) {

        return followWithIntake(p, robot, true);
    }

    public static Command followThenShoot(Path p, Robot robot) {
        return sequential(follow(Robot.follower, p), fireShot(robot));
    }

    public static Command wiggle(double distance, int rep) {
        return lazy(() -> {
            Pose p = Robot.follower.pose();
            double dx = Math.cos(p.heading()) * distance / 2.0;
            double dy = Math.sin(p.heading()) * distance / 2.0;

            Pose a = p.plus(new Pose(-dx, -dy));
            Pose b = p.plus(new Pose(dx, dy));

            Path leave = Paths.line(p, a).constant(p);
            Path back = Paths.line(a, b).constant(p);
            Path fwd = Paths.line(b, a).constant(p);
            Path rejoin = Paths.line(a, p).constant(p);

            Command command = follow(Robot.follower, leave);

            int count = Math.max(0, rep);
            for (int i = 0; i < count; i++) {
                command = command.then(follow(Robot.follower, back)).then(follow(Robot.follower, fwd));
            }

            return command.then(follow(Robot.follower, rejoin));
        });
    }
}
