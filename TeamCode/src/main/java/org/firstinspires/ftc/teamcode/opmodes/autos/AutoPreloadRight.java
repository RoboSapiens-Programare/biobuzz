package org.firstinspires.ftc.teamcode.opmodes.autos;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;
import org.firstinspires.ftc.teamcode.robot.subsystems.Tracker;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPreloadRight extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.2, 8.5, -90);
    private final Pose goGrabGarden = poseFactory.of(34.4442, 11.4645, -90);
    private final Pose grabGarden = poseFactory.of(12, 12, -90);
    private final Pose grabGardenControl1 = poseFactory.of(33.1395, 7.0284, 0);
    private final Pose grabGardenSegment1Start = poseFactory.of(12, 12, -90);
    private final Pose grabGardenSegment1End = poseFactory.of(12, 12, -135);
    private final Pose grabGardenSegment2Heading = poseFactory.of(12, 12, -135);
    private final Pose grabGardenSegment3Start = poseFactory.of(12, 12, -135);
    private final Pose grabGardenSegment3End = poseFactory.of(12, 12, -90);
    private final Pose grabGarden2 = poseFactory.of(10, 9.5, -90);
    private final Pose shoot = poseFactory.of(54.7177, 15.5617, -90);
    private final Pose park = poseFactory.of(8.7906, 103.792, 0);
    private final Pose parkControl1 = poseFactory.of(22.808, 52.9807, 0);
    private final Pose parkSegment1Heading = poseFactory.of(8.7906, 103.792, -90);
    private final Pose parkSegment2Start = poseFactory.of(8.7906, 103.792, -90);
    private final Pose parkSegment2End = poseFactory.of(8.7906, 103.792, 0);

    private Command fireShot() {
        return instant(() -> Tracker.setTrackingFrequency(80))
                .then(waitUntil(robot.outtake::shootReady))
                .then(RobotCommands.fireShooter(robot.outtake, robot.intake, robot.ledDriver)
                        .raceWith(waitMs(4500)));
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(1000),
                fireShot(),
                follow(Robot.follower, goGrabGarden()),
                RobotCommands.pullBalls(robot.intake),
                follow(Robot.follower, grabGarden()),
                follow(Robot.follower, grabGarden2()),
                waitMs(1000),
                RobotCommands.idleIntake(robot.intake),
                follow(Robot.follower, shoot()),
                fireShot(),
                follow(Robot.follower, park()));
    }

    @Override
    public void onInit() {
        Robot.follower.setPose(start);
        Robot.follower.update();

        Tracker.setEnabled(true);
        robot.outtake.aimAt(0);
        robot.outtake.stopIdling();

        schedule(autoRoutine());
    }

    @Override
    public void onUpdate() {}

    public Path goGrabGarden() {
        return Paths.line(start, goGrabGarden).constant(goGrabGarden);
    }

    public Path grabGarden() {
        return Paths.curve(goGrabGarden, grabGardenControl1, grabGarden)
                .heading(Interpolator.piecewise()
                        .until(0.1429, Interpolator.linear(grabGardenSegment1Start, grabGardenSegment1End))
                        .until(0.4058, Interpolator.constant(grabGardenSegment2Heading))
                        .until(1, Interpolator.linear(grabGardenSegment3Start, grabGardenSegment3End)));
    }

    public Path grabGarden2() {
        return Paths.line(grabGarden, grabGarden2).constant(grabGarden2);
    }

    public Path shoot() {
        return Paths.line(grabGarden2, shoot).constant(shoot);
    }

    public Path park() {
        return Paths.curve(shoot, parkControl1, park)
                .heading(Interpolator.piecewise()
                        .until(0.7338, Interpolator.constant(parkSegment1Heading))
                        .until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }
}
