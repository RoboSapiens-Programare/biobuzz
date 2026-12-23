package org.firstinspires.ftc.teamcode.robot.opmode;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.subsystems.Tracker;

/**
 * Base class for autonomous OpModes. Concrete autos provide the start pose and the routine; shared
 * robot/timer/telemetry setup is handled here.
 */
public abstract class AutoOpMode extends RobotOpMode {

    protected final PoseFactory poseFactory = PoseFactory.degrees();
    protected final ElapsedTime autoTimer = new ElapsedTime();

    /** Pose the follower is initialized to at the start of the opmode. */
    protected abstract Pose startPose();

    /** The autonomous routine to schedule on init. */
    protected abstract Command autoRoutine();

    /** Initial turret aim angle, in radians. */
    protected double aimAngleRad() {
        return 0.0;
    }

    /** Whether to take the flywheel out of idling (into PRIMED) during init. */
    protected boolean stopIdlingOnInit() {
        return true;
    }

    @Override
    protected void onInit() {
        Robot.follower.setPose(startPose());
        Robot.follower.update();

        robot.intake.raiseFlower();
        robot.outtake.aimAt(aimAngleRad());
        if (stopIdlingOnInit()) {
            robot.outtake.stopIdling();
        }
        Tracker.setEnabled(true);
        Tracker.setTrackingFrequency(50);

        schedule(autoRoutine());
    }

    @Override
    protected void onStart() {
        autoTimer.reset();
    }

    @Override
    protected void onTelemetry(Telemetry t) {
        t.addData("Elapsed Time", autoTimer.seconds());
    }

    @Override
    protected void onUpdate() {}
}
