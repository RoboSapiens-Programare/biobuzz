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
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;
import org.firstinspires.ftc.teamcode.robot.subsystems.Tracker;

@Autonomous(name = "Auto 2 Tip Safe Solo", group = "Autonomous")
public class Auto2TipSafeSolo extends RobotOpMode {

    private ElapsedTime autoTimer = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(38.6335, 7.7554, 180);
    private final Pose goGrabGarden = poseFactory.of(22.857, 14.5977, 225);
    private final Pose grabGarden = poseFactory.of(7.5873, 8.992, 270);
    private final Pose grabGardenSegment1Heading = poseFactory.of(8.1873, 8.292, 235);
    private final Pose grabGardenSegment2Start = poseFactory.of(8.1873, 8.292, 235);
    private final Pose grabGardenSegment2End = poseFactory.of(8.1873, 8.292, 270);

    private final Pose shootRight = poseFactory.of(38.52, 13.05, 180);

    // Flower W (west) = "flower two" from Auto2TipSolo
    private final Pose goGrabFlowerW = poseFactory.of(18.6765, 46.325, 180);
    private final Pose grabFlowerW = poseFactory.of(11.57178, 46.3191, 180);
    private final Pose backFlowerW = poseFactory.of(20.7178, 46.3191, 180);
    private final Pose revertFlowerW = poseFactory.of(18.7178, 46.3191, 180);

    private final Pose shootLeft = poseFactory.of(45.7459, 123.1059, 90);
    // Control points for the long cross-field travel flower W -> shoot left (field-tunable).
    private final Pose shootLeftFromFlowerWControl1 = poseFactory.of(18.0, 75.0, 0);
    private final Pose shootLeftFromFlowerWControl2 = poseFactory.of(32.0, 110.0, 0);

    // Flower N (north) = "flower one" from Auto2TipSolo
    private final Pose grabFlowerN = poseFactory.of(45.6887, 126.2028, 90);
    private final Pose backFlowerN = poseFactory.of(45.6887, 124.0028, 90);
    private final Pose revertFlowerN = poseFactory.of(45.6887, 126.0028, 90);

    // Control points for the long cross-field travel flower N -> shoot right (field-tunable).
    private final Pose park = poseFactory.of(9.6166, 117.2769, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                /* DELAY FOR SYSTEM INIT */
                waitMs(1000),
                /* == SHOOT PRELOAD == */
                AutoCommands.fireShot(robot),
                /* == GRAB GARDEN == */
                follow(Robot.follower, goGrabGarden()),
                AutoCommands.followWithIntake(grabGarden(), robot),
                /* == SHOOT RIGHT == */
                AutoCommands.followThenShoot(shootRightFromGarden(), robot),
                RobotCommands.lowerFlower(robot.intake),
                /* == GRAB FLOWER W (WEST) == */
                follow(Robot.follower, goGrabFlowerW()),
                AutoCommands.followWithIntake(grabFlowerW(), robot).raceWith(waitMs(5000)),
                AutoCommands.followWithIntake(ensureFlowerW(), robot, false),
                /* == SHOOT LEFT == */
                AutoCommands.followThenShoot(shootLeftFromFlowerW(), robot),
                /* == GRAB FLOWER N (NORTH) == */
                AutoCommands.followWithIntake(grabFlowerN(), robot),
                AutoCommands.followWithIntake(ensureFlowerN(), robot, false),
                /* == SHOOT FLOWER N (NORTH) FROM LEFT == */
                AutoCommands.followThenShoot(shootLeftFromFlowerN(), robot),
                RobotCommands.raiseFlower(robot.intake),
                /* == GO TO PARK == */
                follow(Robot.follower, park()),
                /* == STOP OPMODE */
                AutoCommands.stopOpMode(this));
    }

    @Override
    public void onInit() {
        Robot.follower.setPose(start);
        Robot.follower.update();

        robot.intake.raiseFlower();
        robot.outtake.aimAt(0);
        robot.outtake.stopIdling();
        Tracker.setEnabled(true);
        Tracker.setTrackingFrequency(50);

        schedule(autoRoutine());
    }

    @Override
    public void onTelemetry(Telemetry t) {
        t.addData("Elapsed Time", autoTimer.seconds());
    }

    @Override
    public void onStart() {
        autoTimer.reset();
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

    public Path shootRightFromGarden() {
        return Paths.line(grabGarden, shootRight).linear(grabGarden, shootRight);
    }

    public Path goGrabFlowerW() {
        return Paths.line(shootRight, goGrabFlowerW).constant(goGrabFlowerW);
    }

    public Path grabFlowerW() {
        return Paths.line(goGrabFlowerW, grabFlowerW).constant(grabFlowerW);
    }

    public Path ensureFlowerW() {
        return Paths.path(
                Paths.line(grabFlowerW, backFlowerW).constant(backFlowerW),
                Paths.line(backFlowerW, revertFlowerW).constant(backFlowerW));
    }

    public Path shootLeftFromFlowerW() {
        return Paths.curve(revertFlowerW, shootLeftFromFlowerWControl1, shootLeftFromFlowerWControl2, shootLeft)
                .linear(revertFlowerW, shootLeft);
    }

    public Path grabFlowerN() {
        return Paths.line(shootLeft, grabFlowerN).constant(grabFlowerN);
    }

    public Path ensureFlowerN() {
        return Paths.path(
                Paths.line(grabFlowerN, backFlowerN).constant(backFlowerN),
                Paths.line(backFlowerN, revertFlowerN).constant(backFlowerN));
    }

    public Path shootLeftFromFlowerN() {
        return Paths.line(grabFlowerN, shootLeft).constant(grabFlowerN);
    }

    public Path park() {
        return Paths.line(shootLeft, park).linear(shootLeft, park);
    }
}
