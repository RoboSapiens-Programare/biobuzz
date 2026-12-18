package org.firstinspires.ftc.teamcode.robot.ExclusionZones;

import com.pedropathing.math.Pose;
import java.util.ArrayList;
import java.util.List;

public class Polygon {
    private static final double BOUNDARY_EPS = 1e-6;

    private final List<Pose> points = new ArrayList<>();

    public Polygon addPoint(Pose p) {
        points.add(p);
        return this;
    }

    public boolean isInside(Pose p) {
        int n = points.size();
        if (n < 3 || p == null) {
            return false;
        }

        double px = p.x();
        double py = p.y();
        boolean inside = false;

        for (int i = 0, j = n - 1; i < n; j = i++) {
            Pose pi = points.get(i);
            Pose pj = points.get(j);

            double xi = pi.x();
            double yi = pi.y();
            double xj = pj.x();
            double yj = pj.y();

            boolean straddlesY = (yi > py) != (yj > py);
            if (straddlesY) {
                double xIntersect = xi + (py - yi) * (xj - xi) / (yj - yi);
                if (px < xIntersect) {
                    inside = !inside;
                }
            }
        }

        return inside || distanceToBoundary(p) <= BOUNDARY_EPS;
    }

    /** Contained inside the polygon, or within {@code buffer} inches of its boundary. */
    public boolean isInside(Pose p, double buffer) {
        if (isInside(p)) {
            return true;
        }
        return buffer > 0 && p != null && distanceToBoundary(p) <= buffer;
    }

    private double distanceToBoundary(Pose p) {
        int n = points.size();
        if (n < 3 || p == null) {
            return Double.POSITIVE_INFINITY;
        }

        double best = Double.POSITIVE_INFINITY;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            best = Math.min(best, distanceToSegment(p, points.get(j), points.get(i)));
        }
        return best;
    }

    private static double distanceToSegment(Pose p, Pose a, Pose b) {
        double ax = a.x();
        double ay = a.y();
        double dx = b.x() - ax;
        double dy = b.y() - ay;
        double lenSq = dx * dx + dy * dy;
        if (lenSq == 0) {
            return Math.hypot(p.x() - ax, p.y() - ay);
        }

        double t = ((p.x() - ax) * dx + (p.y() - ay) * dy) / lenSq;
        t = Math.max(0, Math.min(1, t));
        return Math.hypot(p.x() - (ax + t * dx), p.y() - (ay + t * dy));
    }
}
