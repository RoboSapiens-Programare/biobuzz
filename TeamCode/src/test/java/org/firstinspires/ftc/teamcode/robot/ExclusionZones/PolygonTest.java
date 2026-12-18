package org.firstinspires.ftc.teamcode.robot.ExclusionZones;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;
import org.junit.jupiter.api.Test;

class PolygonTest {
    private static Polygon rectangle() {
        return new Polygon()
                .addPoint(new Pose(34, 106))
                .addPoint(new Pose(110, 106))
                .addPoint(new Pose(110, 38))
                .addPoint(new Pose(34, 38));
    }

    @Test
    void pointInsideIsInside() {
        assertTrue(rectangle().isInside(new Pose(72, 72)));
    }

    @Test
    void pointOutsideIsOutside() {
        assertFalse(rectangle().isInside(new Pose(10, 72)));
        assertFalse(rectangle().isInside(new Pose(72, 10)));
        assertFalse(rectangle().isInside(new Pose(140, 72)));
        assertFalse(rectangle().isInside(new Pose(72, 140)));
    }

    @Test
    void degenerateAndNullPolygonsReportOutside() {
        assertFalse(new Polygon().isInside(new Pose(0, 0)));
        assertFalse(new Polygon().addPoint(new Pose(0, 0)).isInside(new Pose(0, 0)));
        assertFalse(
                new Polygon().addPoint(new Pose(0, 0)).addPoint(new Pose(1, 1)).isInside(new Pose(0, 0)));
        assertFalse(rectangle().isInside(null));
    }

    @Test
    void boundaryCountsAsInside() {
        Polygon polygon = rectangle();

        assertTrue(polygon.isInside(new Pose(34, 72)));
        assertTrue(polygon.isInside(new Pose(72, 106)));
        assertTrue(polygon.isInside(new Pose(34, 38)));
        assertFalse(polygon.isInside(new Pose(33.999, 72)));
    }

    @Test
    void bufferExpandsThePolygon() {
        Polygon polygon = rectangle();

        assertFalse(polygon.isInside(new Pose(33, 72)));
        assertTrue(polygon.isInside(new Pose(33, 72), 2.0));

        assertFalse(polygon.isInside(new Pose(31.9, 72), 2.0));
        assertTrue(polygon.isInside(new Pose(31.9, 72), 3.0));
    }

    @Test
    void bufferUsesDistanceToSegmentNotVertex() {
        Polygon polygon = rectangle();

        // Near the (34, 38) corner, 1.41" away diagonally.
        assertTrue(polygon.isInside(new Pose(33, 37), 1.5));
        // 2.12" away diagonally.
        assertFalse(polygon.isInside(new Pose(32.5, 36.5), 2.0));
    }

    @Test
    void nonPositiveBufferDoesNotExpand() {
        Polygon polygon = rectangle();

        assertFalse(polygon.isInside(new Pose(33, 72), 0.0));
        assertFalse(polygon.isInside(new Pose(33, 72), -2.0));
    }

    @Test
    void bufferDoesNotChangeInsidePoints() {
        assertTrue(rectangle().isInside(new Pose(72, 72), 2.0));
        assertFalse(rectangle().isInside(null, 2.0));
    }
}
