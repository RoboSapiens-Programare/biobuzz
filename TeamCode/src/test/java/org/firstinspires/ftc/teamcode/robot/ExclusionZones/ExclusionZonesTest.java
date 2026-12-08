package org.firstinspires.ftc.teamcode.robot.ExclusionZones;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;
import org.junit.jupiter.api.Test;

class ExclusionZonesTest {
    private static ExclusionZones twoZones() {
        return new ExclusionZones()
                .addZone(new Polygon()
                        .addPoint(new Pose(0, 0))
                        .addPoint(new Pose(10, 0))
                        .addPoint(new Pose(10, 10))
                        .addPoint(new Pose(0, 10)))
                .addZone(new Polygon()
                        .addPoint(new Pose(20, 20))
                        .addPoint(new Pose(30, 20))
                        .addPoint(new Pose(30, 30))
                        .addPoint(new Pose(20, 30)));
    }

    @Test
    void emptyZoneListContainsNothing() {
        assertFalse(new ExclusionZones().isInside(new Pose(0, 0)));
    }

    @Test
    void pointInAnyZoneIsInside() {
        assertTrue(twoZones().isInside(new Pose(5, 5)));
        assertTrue(twoZones().isInside(new Pose(25, 25)));
    }

    @Test
    void pointOutsideAllZonesIsOutside() {
        assertFalse(twoZones().isInside(new Pose(15, 15)));
        assertFalse(twoZones().isInside(new Pose(-5, -5)));
    }

    @Test
    void bufferAppliesAcrossZones() {
        assertFalse(twoZones().isInside(new Pose(11, 5)));
        assertTrue(twoZones().isInside(new Pose(11, 5), 2.0));
        assertFalse(twoZones().isInside(new Pose(13, 5), 2.0));
    }
}
