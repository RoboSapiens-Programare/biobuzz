package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;

@Autonomous(name = "Wiggle Forever", group = "Autonomous")
public class WiggleForeverAuto extends RobotOpMode {
    @Override
    public void onInit() {
        Robot.follower.setPose(new Pose(0, 0, 0));
        Robot.follower.update();
        robot.intake.lowerFlower();
        robot.intake.pullBalls(true);
        schedule(com.pedropathing.ivy.groups.Groups.loop(AutoCommands.wiggle(2.0, 6.0, 6)));
    }

    @Override
    public void onUpdate() {}
}
