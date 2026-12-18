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
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;
import org.firstinspires.ftc.teamcode.robot.subsystems.Tracker;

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
    private final Pose shootLeft = poseFactory.of(48.7459, 124.1059, 90);
    private final Pose shootLeftControl1 = poseFactory.of(25.1759, 34.1984, 0);
    private final Pose shootLeftControl2 = poseFactory.of(14.1971, 102.8916, 0);
    private final Pose grabFlowerOne = poseFactory.of(48.6887, 128.0028, 90);
    private final Pose goGrabFlowerTwo = poseFactory.of(18.6765, 48.325, 180);
    private final Pose goGrabFlowerTwoSegment1Heading = poseFactory.of(18.6765, 48.325, 90);
    private final Pose goGrabFlowerTwoSegment2Start = poseFactory.of(18.6765, 48.325, 90);
    private final Pose goGrabFlowerTwoSegment2End = poseFactory.of(18.6765, 48.325, 180);
    private final Pose goGrabFlowerTwoSegment3Heading = poseFactory.of(18.6765, 48.325, 180);
    private final Pose grabFlowerTwo = poseFactory.of(12.2178, 48.3191, 180);
    private final Pose shootRightStart = poseFactory.of(12.2178, 48.3191, 180);
    private final Pose shootRight = poseFactory.of(38.52, 13.05, 180);
    private final Pose park = poseFactory.of(9.6166, 117.2769, 180);
    private final Pose parkControl1 = poseFactory.of(25.3004, 28.0549, 0);
    private final Pose parkControl2 = poseFactory.of(50.605, 115.2349, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                /* DELAY FOR SYSTEM INIT */
                waitMs(500),
                /* == SHOOT PRELOAD == */
                AutoCommands.fireShot(robot),
                /* == GRAB GARDEN == */
                follow(Robot.follower, goGrabGarden()),
                AutoCommands.followWithIntake(grabGarden(), robot),
                /* == SHOOT LEFT HAND SIDE == */
                RobotCommands.lowerFlower(robot.intake),
                AutoCommands.followThenShoot(shootLeft(), robot),
                /* == GRAB FLOWER == */
                AutoCommands.followWithIntake(grabFlowerOne(), robot),
                /* == SECOND SHOT LEFT HAND SIDE == */
                AutoCommands.fireShot(robot),
                /* == GRAB SECOND FLOWER == */
                follow(Robot.follower, goGrabFlowerTwo()),
                AutoCommands.followWithIntake(grabFlowerTwo(), robot),
                /* == SHOOT RIGHT HAND SIDE == */
                AutoCommands.followThenShoot(shootRight(), robot),
                RobotCommands.raiseFlower(robot.intake),
                /* == GO TO PARK */
                follow(Robot.follower, park()),
                /* == STOP OPMODE */
                AutoCommands.stopOpMode(this));
    }

    @Override
    public void onInit() {
        Robot.follower.setPose(start);
        Robot.follower.update();

        robot.intake.raiseFlower();
        robot.outtake.aimAt(Math.toRadians(100));
        robot.outtake.stopIdling();
        Tracker.setEnabled(true);
        Tracker.setTrackingFrequency(50);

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

    public Path shootRight() {
        return Paths.line(shootRightStart, shootRight).linear(shootRightStart, shootRight);
    }

    public Path park() {
        return Paths.curve(shootRight, parkControl1, parkControl2, park).constant(park);
    }
}
