package org.firstinspires.ftc.teamcode.robot.ExclusionZones;

import com.pedropathing.math.Pose;
import java.util.ArrayList;
import java.util.List;

public class ExclusionZones {
    private final List<Polygon> zones = new ArrayList<>();

    public ExclusionZones addZone(Polygon p) {
        zones.add(p);
        return this;
    }

    public boolean isInside(Pose p) {
        for (Polygon polygon : zones) {
            if (polygon.isInside(p)) {
                return true;
            }
        }

        return false;
    }

    /** Contained in any zone, or within {@code buffer} inches of any zone's boundary. */
    public boolean isInside(Pose p, double buffer) {
        for (Polygon polygon : zones) {
            if (polygon.isInside(p, buffer)) {
                return true;
            }
        }

        return false;
    }
}
