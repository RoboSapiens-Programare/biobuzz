package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.robot.HivePoses;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class TrackerHiveSelectionTest {
    private Tracker tracker;

    private final boolean originalAdaptiveSwitching = Robot.ADAPTIVE_SWITCHING;
    private final double originalAdaptiveVelocityThreshold = Tracker.ADAPTIVE_VELOCITY_THRESHOLD;
    private final double originalAdaptiveBandInches = Tracker.ADAPTIVE_BAND_INCHES;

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

    @BeforeEach
    void setUp() {
        Robot.ADAPTIVE_SWITCHING = true;
        Tracker.ADAPTIVE_VELOCITY_THRESHOLD = 5.0;
        Tracker.ADAPTIVE_BAND_INCHES = 10.0;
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
        Robot.ADAPTIVE_SWITCHING = originalAdaptiveSwitching;
        Tracker.ADAPTIVE_VELOCITY_THRESHOLD = originalAdaptiveVelocityThreshold;
        Tracker.ADAPTIVE_BAND_INCHES = originalAdaptiveBandInches;
    }

    private void updateAt(double y, double vy) {
        Robot.follower = new TestFollower(new Pose(0.0, y, 0.0), new Velocity(0.0, vy, 0.0));
        tracker.update();
    }

    @Test
    void selectsRightHiveWhenBelowBand() {
        updateAt(60.0, 0.0);

        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());
    }

    @Test
    void selectsLeftHiveWhenAboveBand() {
        updateAt(90.0, 0.0);

        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());
    }

    @Test
    void holdsRightHiveInsideHysteresisBandWhenStationary() {
        updateAt(72.0, 0.0);

        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());
    }

    @Test
    void holdsLeftHiveInsideHysteresisBandWhenStationary() {
        updateAt(90.0, 0.0);
        updateAt(72.0, 0.0);

        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());
    }

    @Test
    void crossesToLeftAtNormalThresholdWithoutVelocity() {
        updateAt(73.1, 0.0);

        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());
    }

    @Test
    void crossesToRightAtNormalThresholdWithoutVelocity() {
        updateAt(90.0, 0.0);
        updateAt(70.9, 0.0);

        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());
    }

    @Test
    void adaptiveSwitchingSwitchesToLeftEarlyWhenMovingUp() {
        updateAt(68.0, 6.0);

        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());
    }

    @Test
    void adaptiveSwitchingSwitchesToRightEarlyWhenMovingDown() {
        updateAt(90.0, 0.0);
        updateAt(76.0, -6.0);

        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());
    }

    @Test
    void adaptiveSwitchingDoesNotSwitchWhenVelocityIsWrongDirection() {
        updateAt(68.0, -6.0);
        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());

        updateAt(90.0, 0.0);
        updateAt(76.0, 6.0);
        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());
    }

    @Test
    void adaptiveSwitchingDoesNotSwitchBelowVelocityThreshold() {
        updateAt(68.0, 2.0);
        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());

        updateAt(90.0, 0.0);
        updateAt(76.0, -2.0);
        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());
    }

    @Test
    void adaptiveSwitchingDisabledUsesOnlyHysteresis() {
        Robot.ADAPTIVE_SWITCHING = false;

        updateAt(68.0, 10.0);
        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());

        updateAt(90.0, 0.0);
        updateAt(76.0, -10.0);
        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());
    }

    @Test
    void tunablesControlAdaptiveWindow() {
        Tracker.ADAPTIVE_BAND_INCHES = 2.0;
        Tracker.ADAPTIVE_VELOCITY_THRESHOLD = 8.0;

        updateAt(72.0, 9.0);
        assertEquals(HivePoses.LEFT, Tracker.getTrackPose());

        tracker.init();
        Tracker.setEnabled(true);
        Tracker.setTrackingFrequency(0);

        updateAt(70.0, 9.0);
        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());

        updateAt(72.0, 7.0);
        assertEquals(HivePoses.RIGHT, Tracker.getTrackPose());
    }
}
