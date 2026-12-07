package org.firstinspires.ftc.teamcode;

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
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;

@Autonomous(name = "Auto 2 Tip Solo", group = "Autonomous")
public class Auto2TipSolo extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(38.6335, 7.7554, 180);
    private final Pose goGrabGarden = poseFactory.of(22.857, 14.5977, 225);
    private final Pose grabGarden = poseFactory.of(8.1873, 8.292, 270);
    private final Pose grabGardenSegment1Heading = poseFactory.of(8.1873, 8.292, 235);
    private final Pose grabGardenSegment2Start = poseFactory.of(8.1873, 8.292, 235);
    private final Pose grabGardenSegment2End = poseFactory.of(8.1873, 8.292, 270);
    private final Pose shootLeftStart = poseFactory.of(8.1873, 8.292, 270);
    private final Pose shootLeft = poseFactory.of(46.7459, 126.1059, 90);
    private final Pose shootLeftControl1 = poseFactory.of(25.1759, 34.1984, 0);
    private final Pose shootLeftControl2 = poseFactory.of(14.1971, 102.8916, 0);
    private final Pose grabFlowerOne = poseFactory.of(46.6887, 132.0028, 90);
    private final Pose goGrabFlowerTwo = poseFactory.of(14.6765, 46.325, 180);
    private final Pose goGrabFlowerTwoSegment1Heading = poseFactory.of(14.6765, 46.325, 90);
    private final Pose goGrabFlowerTwoSegment2Start = poseFactory.of(14.6765, 46.325, 0);
    private final Pose goGrabFlowerTwoSegment2End = poseFactory.of(14.6765, 46.325, 180);
    private final Pose goGrabFlowerTwoSegment3Heading = poseFactory.of(14.6765, 46.325, 180);
    private final Pose grabFlowerTwo = poseFactory.of(11.2178, 46.3191, 180);
    private final Pose shootLeft_2 = poseFactory.of(46.7486, 118.4399, 0);
    private final Pose shootLeft_2Segment1Heading = poseFactory.of(46.7486, 118.4399, 180);
    private final Pose shootLeft_2Segment2Start = poseFactory.of(46.7486, 118.4399, 180);
    private final Pose shootLeft_2Segment2End = poseFactory.of(46.7486, 118.4399, 0);
    private final Pose park = poseFactory.of(9.0457, 118.7781, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(Robot.follower, goGrabGarden()),
                follow(Robot.follower, grabGarden()),
                follow(Robot.follower, shootLeft()),
                follow(Robot.follower, grabFlowerOne()),
                AutoCommands.wiggle(1, 4),
                follow(Robot.follower, goGrabFlowerTwo()),
                follow(Robot.follower, grabFlowerTwo()),
                AutoCommands.wiggle(1, 4),
                follow(Robot.follower, shootLeft_2()),
                follow(Robot.follower, park()));
    }

    @Override
    public void onInit() {
        Robot.follower.setPose(start);
        Robot.follower.update();

        schedule(autoRoutine());
    }

    @Override
    public void onUpdate() {}

    public Path goGrabGarden() {
        return Paths.line(start, goGrabGarden).linear(start, goGrabGarden);
    }

    public Path grabGarden() {
        return Paths.line(goGrabGarden, grabGarden)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.constant(grabGardenSegment1Heading))
                        .until(1, Interpolator.linear(grabGardenSegment2Start, grabGardenSegment2End)));
    }

    public Path shootLeft() {
        return Paths.curve(shootLeftStart, shootLeftControl1, shootLeftControl2, shootLeft)
                .linear(shootLeftStart, shootLeft);
    }

    public Path grabFlowerOne() {
        return Paths.line(shootLeft, grabFlowerOne).constant(grabFlowerOne);
    }

    public Path goGrabFlowerTwo() {
        return Paths.line(grabFlowerOne, goGrabFlowerTwo)
                .heading(Interpolator.piecewise()
                        .until(0.2597, Interpolator.constant(goGrabFlowerTwoSegment1Heading))
                        .until(0.8377, Interpolator.linear(goGrabFlowerTwoSegment2Start, goGrabFlowerTwoSegment2End))
                        .until(1, Interpolator.constant(goGrabFlowerTwoSegment3Heading)));
    }

    public Path grabFlowerTwo() {
        return Paths.line(goGrabFlowerTwo, grabFlowerTwo).constant(grabFlowerTwo);
    }

    public Path shootLeft_2() {
        return Paths.line(grabFlowerTwo, shootLeft_2)
                .heading(Interpolator.piecewise()
                        .until(0.2532, Interpolator.constant(shootLeft_2Segment1Heading))
                        .until(1, Interpolator.linear(shootLeft_2Segment2Start, shootLeft_2Segment2End)));
    }

    public Path park() {
        return Paths.line(shootLeft_2, park).constant(park);
    }
}
