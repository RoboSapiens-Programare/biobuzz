package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;

@TeleOp
@Disabled
public class CornerReset extends RobotOpMode {
    @Override
    public void onUpdate() {
        requestOpModeStop();
    }

    @Override
    public void onStart() {
        Robot.follower.setPose(new Pose(7.2, 6.5, Math.PI / 2));
    }
}
