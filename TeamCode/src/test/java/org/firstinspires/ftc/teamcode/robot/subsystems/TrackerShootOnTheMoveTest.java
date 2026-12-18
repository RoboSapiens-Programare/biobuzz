package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.robot.HivePoses;
import org.firstinspires.ftc.teamcode.robot.Models;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class TrackerShootOnTheMoveTest {
    private static final double MIN_TRACK_DISTANCE = 5.0;
    private static final double MAX_RANGE = Math.toRadians(360.0);
    private static final double SHOOTER_CENTER_OFFSET = 0.0; // turret zero points forward

    private Tracker tracker;

    private static final class TestFollower extends com.pedropathing.follower.Follower {
        private final Pose pose;
        private final Velocity velocity;

        TestFollower(Pose pose, Velocity velocity) {
            super(null, null, null);
            this.pose = pose;
            this.velocity = velocity;
        }

        @Override
        public Pose pose() {
            return pose;
        }

        @Override
        public Velocity velocity() {
            return velocity;
        }
    }

    private final double originalTofC0 = Models.tofC0;
    private final double originalTofC1 = Models.tofC1;
    private final double originalTofC2 = Models.tofC2;

    @BeforeEach
    void setUp() {
        Models.tofC0 = 0.5;
        Models.tofC1 = 0.0;
        Models.tofC2 = 0.0;
        tracker = new Tracker();
        tracker.init();
        Tracker.setEnabled(true);
        Tracker.setTrackingFrequency(0);
    }

    @AfterEach
    void tearDown() {
        if (tracker != null) {
            tracker.init();
        }
        Robot.follower = null;
        Models.tofC0 = originalTofC0;
        Models.tofC1 = originalTofC1;
        Models.tofC2 = originalTofC2;
    }

    private static double correctedDistance(Pose robot, Pose hive, Velocity velocity, boolean sotm) {
        double dx = hive.x() - robot.x();
        double dy = hive.y() - robot.y();
        double dist = Math.hypot(dx, dy);

        if (sotm) {
            double tof = Models.tof(dist);
            dx -= velocity.vx * tof;
            dy -= velocity.vy * tof;
            dist = Math.hypot(dx, dy);
        }

        return dist;
    }

    private static double expectedTrackAngle(Pose robot, Pose hive, Velocity velocity, boolean sotm) {
        double dx = hive.x() - robot.x();
        double dy = hive.y() - robot.y();
        double dist = Math.hypot(dx, dy);

        if (sotm) {
            double tof = Models.tof(dist);
            dx -= velocity.vx * tof;
            dy -= velocity.vy * tof;
        }

        double bearing = wrapAngle(Math.atan2(dy, dx) - robot.heading());
        double angle = SHOOTER_CENTER_OFFSET - bearing;
        if (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }
        return Math.max(-MAX_RANGE / 2, Math.min(MAX_RANGE / 2, angle));
    }

    private static double wrapAngle(double angle) {
        angle %= 2 * Math.PI;
        if (angle > Math.PI) {
            angle -= 2 * Math.PI;
        } else if (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }
        return angle;
    }

    @Test
    void disabledSotmDoesNotApplyVelocityLead() {
        Pose robot = new Pose(57.0, 40.0, 0.0);
        Velocity velocity = new Velocity(1.0, 2.0, 0.0);
        Robot.follower = new TestFollower(robot, velocity);
        Tracker.setSOTMEnabled(false);

        tracker.update();

        double dist = correctedDistance(robot, HivePoses.RIGHT, velocity, false);
        assertEquals(expectedTrackAngle(robot, HivePoses.RIGHT, velocity, false), tracker.getTrackAngle(), 1e-9);
        assertEquals(Models.velocity(dist), tracker.getVelocity(), 1e-9);
        assertEquals(Models.hood(dist), tracker.getHood(), 1e-9);
        assertEquals(0.5, tracker.getTof(), 1e-9);
    }

    @Test
    void enabledSotmAppliesVelocityLead() {
        Pose robot = new Pose(57.0, 40.0, 0.0);
        Velocity velocity = new Velocity(1.0, 2.0, 0.0);
        Robot.follower = new TestFollower(robot, velocity);
        Tracker.setSOTMEnabled(true);

        tracker.update();

        double dist = correctedDistance(robot, HivePoses.RIGHT, velocity, true);
        assertEquals(expectedTrackAngle(robot, HivePoses.RIGHT, velocity, true), tracker.getTrackAngle(), 1e-9);
        assertEquals(Models.velocity(dist), tracker.getVelocity(), 1e-9);
        assertEquals(Models.hood(dist), tracker.getHood(), 1e-9);
        assertEquals(0.5, tracker.getTof(), 1e-9);
    }

    @Test
    void zeroVelocityEnabledMatchesDisabledLead() {
        Pose robot = new Pose(57.0, 40.0, 0.0);
        Robot.follower = new TestFollower(robot, Velocity.zero());
        Tracker.setSOTMEnabled(true);

        tracker.update();

        double dist = correctedDistance(robot, HivePoses.RIGHT, Velocity.zero(), false);
        assertEquals(expectedTrackAngle(robot, HivePoses.RIGHT, Velocity.zero(), false), tracker.getTrackAngle(), 1e-9);
        assertEquals(Models.velocity(dist), tracker.getVelocity(), 1e-9);
        assertEquals(0.5, tracker.getTof(), 1e-9);
    }

    @Test
    void negativeVelocityShiftsOppositeDirection() {
        Pose robot = new Pose(57.0, 40.0, 0.0);
        Velocity velocity = new Velocity(-1.0, -2.0, 0.0);
        Robot.follower = new TestFollower(robot, velocity);
        Tracker.setSOTMEnabled(true);

        tracker.update();

        double dist = correctedDistance(robot, HivePoses.RIGHT, velocity, true);
        assertEquals(expectedTrackAngle(robot, HivePoses.RIGHT, velocity, true), tracker.getTrackAngle(), 1e-9);
        assertEquals(Models.velocity(dist), tracker.getVelocity(), 1e-9);
        assertEquals(Models.hood(dist), tracker.getHood(), 1e-9);
    }

    @Test
    void closeTargetSkipsSotmAndKeepsPreviousValues() {
        Pose robot = new Pose(HivePoses.RIGHT.x() - 2.0, HivePoses.RIGHT.y() - 2.0, 0.0);
        Robot.follower = new TestFollower(robot, new Velocity(1.0, 2.0, 0.0));
        Tracker.setSOTMEnabled(true);

        double distToHive = Math.hypot(robot.x() - HivePoses.RIGHT.x(), robot.y() - HivePoses.RIGHT.y());
        assertTrue(distToHive <= MIN_TRACK_DISTANCE);

        tracker.update();

        assertEquals(0.0, tracker.getVelocity(), 1e-9);
        assertEquals(Models.hood(0.0), tracker.getHood(), 1e-9);
        assertEquals(Models.tof(0.0), tracker.getTof(), 1e-9);
    }

    @Test
    void trackingPeriodPreventsRecomputation() {
        Robot.follower = new TestFollower(new Pose(57.0, 40.0, 0.0), new Velocity(1.0, 2.0, 0.0));
        Tracker.setSOTMEnabled(true);
        Tracker.setTrackingFrequency(1);

        tracker.update();
        int versionAfterFirst = Tracker.getAngleVersion();

        tracker.update();

        assertEquals(versionAfterFirst, Tracker.getAngleVersion());
    }

    @Test
    void sotmStateDefaultsDisabledAndResets() {
        assertFalse(Tracker.isSOTMEnabled());

        Tracker.enableSOTM();
        assertTrue(Tracker.isSOTMEnabled());

        tracker.reset();
        assertFalse(Tracker.isSOTMEnabled());

        Tracker.enableSOTM();
        tracker.stop();
        assertFalse(Tracker.isSOTMEnabled());
    }

    @Test
    void hiveHysteresisSelectsLeftAndRight() {
        Robot.follower = new TestFollower(new Pose(0.0, 74.0, 0.0), Velocity.zero());
        Tracker.setEnabled(true);
        tracker.update();
        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());

        Robot.follower = new TestFollower(new Pose(0.0, 70.0, 0.0), Velocity.zero());
        tracker.update();
        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());
    }

    @Test
    void angleIsWrappedToValidRange() {
        Pose robot = new Pose(HivePoses.RIGHT.x() - 1.0, HivePoses.RIGHT.y() + 14.0, 0.0);
        Robot.follower = new TestFollower(robot, Velocity.zero());
        Tracker.setSOTMEnabled(false);

        tracker.update();

        double angle = tracker.getTrackAngle();
        assertEquals(expectedTrackAngle(robot, HivePoses.RIGHT, Velocity.zero(), false), angle, 1e-9);
        assertTrue(angle >= -Math.PI && angle <= Math.PI);
    }
}
