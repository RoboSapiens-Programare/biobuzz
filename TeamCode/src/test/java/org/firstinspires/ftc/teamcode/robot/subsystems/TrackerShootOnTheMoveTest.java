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

    @Test
    void disabledSotmDoesNotApplyVelocityLead() {
        Robot.follower = new TestFollower(new Pose(57.0, 40.0, 0.0), new Velocity(1.0, 2.0, 0.0));
        Tracker.setSOTMEnabled(false);

        tracker.update();

        assertEquals(Math.PI - Math.atan2(13.0, 5.0), tracker.getTrackAngle(), 1e-9);
        assertEquals(Models.velocity(Math.hypot(5.0, 13.0)), tracker.getVelocity(), 1e-9);
        assertEquals(Models.hood(Math.hypot(1.0, 3.0)), tracker.getHood(), 1e-9);
        assertEquals(0.5, tracker.getTof(), 1e-9);
    }

    @Test
    void enabledSotmAppliesVelocityLead() {
        Robot.follower = new TestFollower(new Pose(57.0, 40.0, 0.0), new Velocity(1.0, 2.0, 0.0));
        Tracker.setSOTMEnabled(true);

        tracker.update();

        double correctedDistance = Math.hypot(4.5, 12.0);
        assertEquals(Math.PI - Math.atan2(12.0, 4.5), tracker.getTrackAngle(), 1e-9);
        assertEquals(Models.velocity(correctedDistance), tracker.getVelocity(), 1e-9);
        assertEquals(Models.hood(correctedDistance), tracker.getHood(), 1e-9);
        assertEquals(0.5, tracker.getTof(), 1e-9);
    }

    @Test
    void zeroVelocityEnabledMatchesDisabledLead() {
        Robot.follower = new TestFollower(new Pose(57.0, 40.0, 0.0), Velocity.zero());
        Tracker.setSOTMEnabled(true);

        tracker.update();

        assertEquals(Math.PI - Math.atan2(13.0, 5.0), tracker.getTrackAngle(), 1e-9);
        assertEquals(Models.velocity(Math.hypot(5.0, 13.0)), tracker.getVelocity(), 1e-9);
        assertEquals(0.5, tracker.getTof(), 1e-9);
    }

    @Test
    void negativeVelocityShiftsOppositeDirection() {
        Robot.follower = new TestFollower(new Pose(57.0, 40.0, 0.0), new Velocity(-1.0, -2.0, 0.0));
        Tracker.setSOTMEnabled(true);

        tracker.update();

        double correctedDistance = Math.hypot(5.5, 14.0);
        assertEquals(Models.velocity(correctedDistance), tracker.getVelocity(), 1e-9);
        assertEquals(Models.hood(correctedDistance), tracker.getHood(), 1e-9);
    }

    @Test
    void closeTargetSkipsSotmAndKeepsPreviousValues() {
        Robot.follower = new TestFollower(new Pose(61.0, 52.0, 0.0), new Velocity(1.0, 2.0, 0.0));
        Tracker.setSOTMEnabled(true);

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
    void angleIsClampedToMaxRange() {
        Robot.follower = new TestFollower(new Pose(50.0, 50.0, 0.0), Velocity.zero());
        Tracker.setSOTMEnabled(false);

        tracker.update();

        double maxRange = Math.toRadians((double) (360 * 3) / 4 - 30) / 2.0;
        assertEquals(maxRange, tracker.getTrackAngle(), 1e-9);
    }
}
