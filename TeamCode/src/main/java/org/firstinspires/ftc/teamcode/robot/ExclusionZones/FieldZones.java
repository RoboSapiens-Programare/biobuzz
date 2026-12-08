package org.firstinspires.ftc.teamcode.robot.ExclusionZones;

import com.pedropathing.math.Pose;

/** Field-specific exclusion-zone definitions. */
public final class FieldZones {
    private FieldZones() {}

    /** Field area where the robot must not fire. */
    public static ExclusionZones noFire() {
        return new ExclusionZones()
                .addZone(new Polygon()
                        .addPoint(new Pose(34, 106))
                        .addPoint(new Pose(110, 106))
                        .addPoint(new Pose(110, 38))
                        .addPoint(new Pose(34, 38)));
    }
}
