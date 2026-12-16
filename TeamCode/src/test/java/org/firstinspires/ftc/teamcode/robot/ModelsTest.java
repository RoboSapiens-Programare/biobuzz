package org.firstinspires.ftc.teamcode.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class ModelsTest {
    private static final double MAX_FIELD_DISTANCE = 200.0;
    private static final double STEP = 0.5;

    @Test
    void hoodStaysInUnitInterval() {
        for (double d = 0; d <= MAX_FIELD_DISTANCE; d += STEP) {
            double hood = Models.hood(d);
            assertTrue(Double.isFinite(hood) && hood >= 0.0 && hood <= 1.0, "hood(" + d + ") = " + hood);
        }
    }

    @Test
    void velocityStaysPositiveAndFinite() {
        for (double d = 0; d <= MAX_FIELD_DISTANCE; d += STEP) {
            double velocity = Models.velocity(d);
            assertTrue(Double.isFinite(velocity) && velocity > 0, "velocity(" + d + ") = " + velocity);
        }
    }

    @Test
    void tofStaysNonNegativeAndFinite() {
        for (double d = 0; d <= MAX_FIELD_DISTANCE; d += STEP) {
            double tof = Models.tof(d);
            assertTrue(Double.isFinite(tof) && tof >= 0, "tof(" + d + ") = " + tof);
        }
    }
}
