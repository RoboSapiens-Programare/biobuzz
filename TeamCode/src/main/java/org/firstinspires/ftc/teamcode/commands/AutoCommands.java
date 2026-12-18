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
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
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
            c = c.then(wiggle(2.0, 6.0, 8)
                    .raceWith(RobotCommands.intakeTimeout(robot.intake, 2500)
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

    public static Command stopOpMode(OpMode opMode) {
        return instant(opMode::requestOpModeStop);
    }

    public static Command wiggle(double distance, int rep) {
        return wiggle(distance, 0.0, rep);
    }

    public static Command wiggle(double distanceIn, double yawDeg, int cycles) {
        return lazy(() -> {
            Pose p = Robot.follower.pose();
            double half = distanceIn / 2.0;
            double yaw = Math.toRadians(yawDeg);
            double cos = Math.cos(p.heading());
            double sin = Math.sin(p.heading());

            Pose frontPlus = new Pose(p.x() + cos * half, p.y() + sin * half, p.heading() + yaw);
            Pose frontMinus = new Pose(p.x() + cos * half, p.y() + sin * half, p.heading() - yaw);
            Pose backMinus = new Pose(p.x() - cos * half, p.y() - sin * half, p.heading() - yaw);
            Pose backPlus = new Pose(p.x() - cos * half, p.y() - sin * half, p.heading() + yaw);

            Path toFrontPlus = Paths.line(p, frontPlus).linear(p, frontPlus);
            Path frontPlusToBackMinus = Paths.line(frontPlus, backMinus).linear(frontPlus, backMinus);
            Path backMinusToFrontMinus = Paths.line(backMinus, frontMinus).linear(backMinus, frontMinus);
            Path frontMinusToBackPlus = Paths.line(frontMinus, backPlus).linear(frontMinus, backPlus);
            Path backPlusToFrontPlus = Paths.line(backPlus, frontPlus).linear(backPlus, frontPlus);
            Path backPlusToCenter = Paths.line(backPlus, p).linear(backPlus, p);

            Command command = follow(Robot.follower, toFrontPlus);

            int count = Math.max(0, cycles);
            for (int i = 0; i < count; i++) {
                command = command.then(follow(Robot.follower, frontPlusToBackMinus))
                        .then(follow(Robot.follower, backMinusToFrontMinus))
                        .then(follow(Robot.follower, frontMinusToBackPlus));
                if (i < count - 1) {
                    command = command.then(follow(Robot.follower, backPlusToFrontPlus));
                }
            }

            return command.then(follow(Robot.follower, backPlusToCenter));
        });
    }
}
