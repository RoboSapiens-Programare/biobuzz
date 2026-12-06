package org.firstinspires.ftc.teamcode.utils.ControlSystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class PFFControllerTest {
    @Test
    void proportionalAndFeedforwardTermsMatchModel() {
        PFFController controller = new PFFController(2.0, 0.5, 1.5, 2.0, -100.0, 100.0);
        controller.setTargetVelocity(2.0);
        controller.setTargetAcceleration(3.0);

        // error = 2 - 10 = -8 -> -16; kS = +0.5; kV * target = +3; kA * accel = +6
        assertEquals(-6.5, controller.update(10.0), 1e-12);
    }

    @Test
    void staticFrictionFollowsTargetVelocitySignInsideTolerance() {
        PFFController controller = new PFFController(0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(10.0);

        assertEquals(0.5, controller.update(9.5), 1e-12);
        assertTrue(controller.velocityReached());
    }

    @Test
    void staticFrictionUsesNegativeTargetVelocitySign() {
        PFFController controller = new PFFController(0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(0.1);
        controller.setTargetVelocity(-10.0);

        assertEquals(-0.5, controller.update(0.0), 1e-12);
        assertFalse(controller.velocityReached());
    }

    @Test
    void staticFrictionIsZeroWhenTargetVelocityIsZero() {
        PFFController controller = new PFFController(0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(0.0);

        assertEquals(0.0, controller.update(5.0), 1e-12);
    }

    @Test
    void outputIsClippedForLargeProportionalTerm() {
        PFFController controller = new PFFController(100.0, 0.0, 0.0, 0.0, -10.0, 10.0);
        controller.setTargetVelocity(1.0);
        assertEquals(10.0, controller.update(0.0), 1e-12);

        controller = new PFFController(100.0, 0.0, 0.0, 0.0, -10.0, 10.0);
        controller.setTargetVelocity(-1.0);
        assertEquals(-10.0, controller.update(0.0), 1e-12);
    }

    @Test
    void resetClearsError() {
        PFFController controller = new PFFController(1.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(10.0);

        controller.update(0.0);
        assertFalse(controller.velocityReached());

        controller.reset();
        assertTrue(controller.velocityReached());
    }

    @Test
    void accelerationTermDefaultsToZeroAndCanBeEnabled() {
        PFFController defaultKa = new PFFController(0.0, 0.0, 0.0);
        defaultKa.setTargetVelocity(0.0);
        defaultKa.setTargetAcceleration(5.0);
        assertEquals(0.0, defaultKa.update(0.0), 1e-12);

        PFFController withKa = new PFFController(0.0, 0.0, 0.0, 2.0, -100.0, 100.0);
        withKa.setTargetVelocity(0.0);
        withKa.setTargetAcceleration(5.0);
        assertEquals(10.0, withKa.update(0.0), 1e-12);
    }

    @Test
    void updatesAreMemoryless() {
        PFFController controller = new PFFController(1.0, 0.5, 0.0, 0.0, -100.0, 100.0);
        controller.setTargetVelocity(10.0);

        double first = controller.update(5.0);
        double second = controller.update(5.0);

        assertEquals(5.5, first, 1e-12);
        assertEquals(first, second, 1e-12);
    }

    @Test
    void staticFrictionFollowsTargetSignChange() {
        PFFController controller = new PFFController(0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTargetVelocity(10.0);
        assertEquals(0.5, controller.update(100.0), 1e-12);

        controller.setTargetVelocity(-10.0);
        assertEquals(-0.5, controller.update(100.0), 1e-12);
    }

    @Test
    void toleranceBoundaryDecidesReached() {
        PFFController controller = new PFFController(0.0, 0.0, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(10.0);

        controller.update(9.0);
        assertTrue(controller.velocityReached());

        controller.update(8.0);
        assertFalse(controller.velocityReached());
    }
}
