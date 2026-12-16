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

@Autonomous(name = "Auto 2 Tip Safe Solo", group = "Autonomous")
public class Auto2TipSafeSolo extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(38.6335, 7.7554, 180);
    private final Pose goGrabGarden = poseFactory.of(22.857, 14.5977, 225);
    private final Pose grabGarden = poseFactory.of(8.1873, 8.292, 270);
    private final Pose grabGardenSegment1Heading = poseFactory.of(8.1873, 8.292, 235);
    private final Pose grabGardenSegment2Start = poseFactory.of(8.1873, 8.292, 235);
    private final Pose grabGardenSegment2End = poseFactory.of(8.1873, 8.292, 270);

    private final Pose shootRight = poseFactory.of(38.52, 13.05, 180);

    // Flower W (west) = "flower two" from Auto2TipSolo
    private final Pose goGrabFlowerW = poseFactory.of(18.6765, 48.325, 180);
    private final Pose grabFlowerW = poseFactory.of(12.2178, 48.3191, 180);

    private final Pose shootLeft = poseFactory.of(48.7459, 124.1059, 90);
    // Control points for the long cross-field travel flower W -> shoot left (field-tunable).
    private final Pose shootLeftFromFlowerWControl1 = poseFactory.of(18.0, 75.0, 0);
    private final Pose shootLeftFromFlowerWControl2 = poseFactory.of(32.0, 110.0, 0);

    // Flower N (north) = "flower one" from Auto2TipSolo
    private final Pose grabFlowerN = poseFactory.of(48.6887, 128.0028, 90);

    // Control points for the long cross-field travel flower N -> shoot right (field-tunable).
    private final Pose shootRightFromFlowerNControl1 = poseFactory.of(52.0, 95.0, 0);
    private final Pose shootRightFromFlowerNControl2 = poseFactory.of(50.0, 40.0, 0);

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
                /* == SHOOT RIGHT == */
                RobotCommands.lowerFlower(robot.intake),
                AutoCommands.followThenShoot(shootRightFromGarden(), robot),
                /* == GRAB FLOWER W (WEST) == */
                follow(Robot.follower, goGrabFlowerW()),
                AutoCommands.followWithIntake(grabFlowerW(), robot),
                /* == SHOOT LEFT == */
                AutoCommands.followThenShoot(shootLeftFromFlowerW(), robot),
                /* == GRAB FLOWER N (NORTH) == */
                AutoCommands.followWithIntake(grabFlowerN(), robot),
                /* == SHOOT RIGHT == */
                AutoCommands.followThenShoot(shootRightFromFlowerN(), robot),
                RobotCommands.raiseFlower(robot.intake),
                /* == GO TO PARK == */
                follow(Robot.follower, park()));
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

    public Path shootRightFromGarden() {
        return Paths.line(grabGarden, shootRight).linear(grabGarden, shootRight);
    }

    public Path goGrabFlowerW() {
        return Paths.line(shootRight, goGrabFlowerW).constant(goGrabFlowerW);
    }

    public Path grabFlowerW() {
        return Paths.line(goGrabFlowerW, grabFlowerW).constant(grabFlowerW);
    }

    public Path shootLeftFromFlowerW() {
        return Paths.curve(grabFlowerW, shootLeftFromFlowerWControl1, shootLeftFromFlowerWControl2, shootLeft)
                .linear(grabFlowerW, shootLeft);
    }

    public Path grabFlowerN() {
        return Paths.line(shootLeft, grabFlowerN).constant(grabFlowerN);
    }

    public Path shootRightFromFlowerN() {
        return Paths.curve(grabFlowerN, shootRightFromFlowerNControl1, shootRightFromFlowerNControl2, shootRight)
                .linear(grabFlowerN, shootRight);
    }

    public Path park() {
        return Paths.curve(shootRight, parkControl1, parkControl2, park).constant(park);
    }
}
