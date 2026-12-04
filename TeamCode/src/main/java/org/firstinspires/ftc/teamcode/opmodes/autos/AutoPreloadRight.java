package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.onbotjava.handlers.admin.ResetOnBotJava;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPreloadRight extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.2, 8.5, 90);
    private final Pose goGrabGarden = poseFactory.of(34.4442, 11.4645, -90);
    private final Pose grabGarden = poseFactory.of(12.043, 9.435, -90);
    private final Pose grabGardenControl1 = poseFactory.of(33.1395, 7.0284, 0);
    private final Pose grabGardenSegment1Start = poseFactory.of(12.043, 9.435, -90);
    private final Pose grabGardenSegment1End = poseFactory.of(12.043, 9.435, -135);
    private final Pose grabGardenSegment2Heading = poseFactory.of(12.043, 9.435, -135);
    private final Pose grabGardenSegment3Start = poseFactory.of(12.043, 9.435, -135);
    private final Pose grabGardenSegment3End = poseFactory.of(12.043, 9.435, -90);
    private final Pose grabGarden2 = poseFactory.of(6.5, 7.2, -90);
    private final Pose park = poseFactory.of(8.7906, 103.792, 0);
    private final Pose parkControl1 = poseFactory.of(36.2537, 60.664, 0);
    private final Pose parkSegment1Heading = poseFactory.of(8.7906, 103.792, -90);
    private final Pose parkSegment2Start = poseFactory.of(8.7906, 103.792, -90);
    private final Pose parkSegment2End = poseFactory.of(8.7906, 103.792, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(Robot.follower, goGrabGarden()),
                follow(Robot.follower, grabGarden()),
                follow(Robot.follower, grabGarden2()),
                follow(Robot.follower, park())
        );
    }

    @Override
    public void onInit() {
        Robot.follower.setPose(start);
        Robot.follower.update();

        schedule(autoRoutine());
    }

    @Override
    public void onUpdate() {
    }

    public Path goGrabGarden() {
        return Paths.line(start, goGrabGarden).constant(goGrabGarden);
    }

    public Path grabGarden() {
        return Paths.curve(goGrabGarden, grabGardenControl1, grabGarden).heading(Interpolator.piecewise().until(0.1429, Interpolator.linear(grabGardenSegment1Start, grabGardenSegment1End)).until(0.4058, Interpolator.constant(grabGardenSegment2Heading)).until(1, Interpolator.linear(grabGardenSegment3Start, grabGardenSegment3End)));
    }

    public Path grabGarden2() {
        return Paths.line(grabGarden, grabGarden2).constant(grabGarden2);
    }

    public Path park() {
        return Paths.curve(grabGarden2, parkControl1, park).heading(Interpolator.piecewise().until(0.7338, Interpolator.constant(parkSegment1Heading)).until(1, Interpolator.linear(parkSegment2Start, parkSegment2End)));
    }
}
