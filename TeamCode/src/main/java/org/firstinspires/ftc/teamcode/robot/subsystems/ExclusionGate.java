package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.robot.ActionLogger;
import org.firstinspires.ftc.teamcode.robot.ExclusionZones.ExclusionZones;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * Robot subsystem that decides whether firing is suppressed by field exclusion zones.
 *
 * <p>Entering a zone suppresses immediately; leaving requires moving {@link #HYSTERESIS_IN} past the
 * boundary. Invalid poses fail closed.
 */
@Configurable
public final class ExclusionGate implements Subsystem {
    public static double HYSTERESIS_IN = 2.0;

    private final ExclusionZones zones;
    private Supplier<Pose> poseSupplier;
    private boolean suppressed;

    public ExclusionGate(ExclusionZones zones) {
        this(zones, () -> Robot.follower != null ? Robot.follower.pose() : null);
    }

    public ExclusionGate(ExclusionZones zones, Supplier<Pose> poseSupplier) {
        this.zones = zones;
        this.poseSupplier = poseSupplier != null ? poseSupplier : () -> null;
    }

    /** Overrides the pose source, mainly for testing. */
    public void setPoseSupplier(Supplier<Pose> supplier) {
        poseSupplier = supplier != null ? supplier : () -> null;
    }

    @Override
    public void init() {
        suppressed = false;
    }

    @Override
    public void update() {
        update(poseSupplier.get());
    }

    /** Updates the gate for an explicit pose and returns whether firing is suppressed. */
    public boolean update(Pose pose) {
        boolean wasSuppressed = suppressed;
        suppressed = compute(pose);
        if (suppressed != wasSuppressed) {
            ActionLogger.log(suppressed ? "no-fire" : "fire-clear");
        }
        return suppressed;
    }

    private boolean compute(Pose pose) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())) {
            return true; // fail closed on a bad pose
        }
        return zones.isInside(pose, suppressed ? Math.max(0, HYSTERESIS_IN) : 0.0);
    }

    /** Last computed state, without advancing it. */
    public boolean isSuppressed() {
        return suppressed;
    }

    @Override
    public void reset() {
        suppressed = false;
    }

    @Override
    public void stop() {
        suppressed = false;
    }
}
