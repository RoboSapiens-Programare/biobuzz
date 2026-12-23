package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.opmode.RobotOpMode;
import org.firstinspires.ftc.teamcode.robot.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Tracker;

/**
 * Runs the flywheel continuously at the velocity computed by {@link Tracker} (no firing/feeding),
 * so the tuned controller and distance model can be verified directly on the robot.
 */
@TeleOp(name = "Flywheel Verify", group = "Tuners")
public class FlywheelVerifyOpMode extends RobotOpMode {

    private static final double TRACKING_HZ = 70;

    @Override
    protected void onInit() {
        robot.outtake.setFiring(false);
        robot.outtake.stopIdling();
        Tracker.setEnabled(true);
        Tracker.setTrackingFrequency(TRACKING_HZ);
    }

    @Override
    protected void onUpdate() {}

    @Override
    protected void onTelemetry(Telemetry t) {
        double target = robot.outtake.getTarget();
        double current = robot.outtake.getCurrentSpeed();

        t.addData("Target velocity", String.format("%.0f", target));
        t.addData("Current velocity", String.format("%.1f", current));
        t.addData("Raw velocity", String.format("%.1f", robot.outtake.getRawSpeed()));
        t.addData("Error", String.format("%.1f", target - current));
        t.addData("At speed", robot.outtake.shootReady());
        t.addLine();
        t.addData("Distance", String.format("%.1f", Robot.follower.pose().distance(Tracker.getTrackPose())));
        t.addData("Track angle", String.format("%.1f deg", Math.toDegrees(robot.tracker.getTrackAngle())));
        t.addData("Hood pos", String.format("%.3f", robot.outtake.hoodPos));
        t.addLine();
        t.addData("Nominal voltage", String.format("%.2f V", Outtake.NOMINAL_VOLTAGE));
        t.addData("Battery voltage", String.format("%.2f V", robot.outtake.getBatteryVoltage()));
    }
}
