package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.robot.ExclusionZones.ExclusionZones;
import org.firstinspires.ftc.teamcode.robot.ExclusionZones.Polygon;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ExclusionGateTest {
    private static ExclusionZones zones() {
        return new ExclusionZones()
                .addZone(new Polygon()
                        .addPoint(new Pose(0, 0))
                        .addPoint(new Pose(10, 0))
                        .addPoint(new Pose(10, 10))
                        .addPoint(new Pose(0, 10)));
    }

    private static ExclusionGate gate() {
        return new ExclusionGate(zones());
    }

    @BeforeEach
    void resetHysteresis() {
        ExclusionGate.HYSTERESIS_IN = 2.0;
    }

    @Test
    void enteringSuppressesImmediately() {
        assertTrue(gate().update(new Pose(5, 5)));
    }

    @Test
    void updateUsesThePoseSupplier() {
        ExclusionGate gate = new ExclusionGate(zones(), () -> new Pose(5, 5));

        gate.update();

        assertTrue(gate.isSuppressed());
    }

    @Test
    void stayingInsideStaysSuppressed() {
        ExclusionGate gate = gate();

        assertTrue(gate.update(new Pose(5, 5)));
        assertTrue(gate.update(new Pose(9, 9)));
    }

    @Test
    void leavingRequiresClearingTheBuffer() {
        ExclusionGate gate = gate();

        assertTrue(gate.update(new Pose(5, 5)));
        assertTrue(gate.update(new Pose(11, 5)));
        assertTrue(gate.update(new Pose(11.9, 5)));
        assertFalse(gate.update(new Pose(12.1, 5)));
    }

    @Test
    void reenteringSuppressesAgain() {
        ExclusionGate gate = gate();

        assertTrue(gate.update(new Pose(5, 5)));
        assertFalse(gate.update(new Pose(20, 5)));
        assertTrue(gate.update(new Pose(5, 5)));
    }

    @Test
    void stayingOutsideTheBoundaryDoesNotSuppress() {
        // Inside the exit buffer, but the gate was never inside the zone.
        assertFalse(gate().update(new Pose(11, 5)));
    }

    @Test
    void invalidPoseFailsClosed() {
        ExclusionGate gate = gate();

        assertTrue(gate.update(null));
        assertTrue(gate.isSuppressed());
        assertTrue(gate.update(new Pose(Double.NaN, 0)));
        assertTrue(gate.update(new Pose(0, Double.POSITIVE_INFINITY)));
    }

    @Test
    void resetClearsSuppression() {
        ExclusionGate gate = gate();

        assertTrue(gate.update(new Pose(5, 5)));
        gate.reset();

        assertFalse(gate.isSuppressed());
    }
}
