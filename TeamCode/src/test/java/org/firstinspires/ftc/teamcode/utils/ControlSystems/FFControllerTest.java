package org.firstinspires.ftc.teamcode.utils.ControlSystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class FFControllerTest {
    @Test
    void feedforwardOnlyOutputMatchesVelocityAndAcceleration() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.0, 1.5, 2.0, -10.0, 10.0);
        controller.setTargetVelocity(2.0);
        controller.setTargetAcceleration(3.0);

        assertEquals(9.0, controller.update(10.0), 1e-12);
    }

    @Test
    void staticFrictionTermUsesTargetVelocitySign() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(0.1);
        controller.setTargetVelocity(10.0);

        assertEquals(0.5, controller.update(0.0), 1e-12);
        assertFalse(controller.velocityReached());
    }

    @Test
    void velocityReachedUsesTolerance() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(10.0);

        controller.update(9.5);

        assertTrue(controller.velocityReached());
    }

    @Test
    void outputIsClippedForLargeFeedforward() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.0, 100.0, 50.0, -10.0, 10.0);
        controller.setTargetVelocity(2.0);
        controller.setTargetAcceleration(3.0);

        assertEquals(10.0, controller.update(0.0), 1e-12);

        FFController negativeController = new FFController(0.0, 0.0, 0.0, 0.0, 100.0, 50.0, -10.0, 10.0);
        negativeController.setTargetVelocity(-2.0);
        negativeController.setTargetAcceleration(-3.0);

        assertEquals(-10.0, negativeController.update(0.0), 1e-12);
    }

    @Test
    void staticFrictionAppliesInsideAndOutsideTolerance() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(10.0);

        assertEquals(0.5, controller.update(9.0), 1e-12);
        assertTrue(controller.velocityReached());

        controller = new FFController(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(10.0);

        assertEquals(0.5, controller.update(8.0), 1e-12);
        assertFalse(controller.velocityReached());
    }

    @Test
    void staticFrictionIsZeroWhenTargetVelocityIsZero() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(0.0);

        assertEquals(0.0, controller.update(5.0), 1e-12);
    }

    @Test
    void staticFrictionUsesNegativeTargetVelocitySign() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTolerance(0.1);
        controller.setTargetVelocity(-10.0);

        assertEquals(-0.5, controller.update(0.0), 1e-12);
    }

    @Test
    void filteredVelocityUsesExponentialMovingAverage() {
        FFController controller = new FFController(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        controller.setTargetVelocity(100.0);

        assertEquals(50.0, controller.update(100.0), 1e-12);
        assertEquals(25.0, controller.update(100.0), 1e-12);
    }

    @Test
    void resetDoesNotClearFilteredVelocity() {
        FFController fresh = new FFController(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        FFController resetController = new FFController(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        resetController.setTargetVelocity(100.0);
        resetController.update(100.0);
        resetController.update(100.0);
        resetController.reset();
        resetController.setTargetVelocity(100.0);

        assertEquals(12.5, resetController.update(100.0), 1e-12);
    }

    @Test
    void combinedPidAndFeedforwardTermsMatchModel() {
        FFController controller = new FFController(1.0, 0.0, 0.0, 0.5, 1.5, 2.0, -10.0, 10.0);
        controller.setTargetVelocity(2.0);
        controller.setTargetAcceleration(3.0);

        // Filtered velocity = 5 -> PID error = 2 - 5 = -3 -> -3.
        // kS * signum(2) = 0.5, kV * 2 = 3, kA * 3 = 6.
        assertEquals(6.5, controller.update(10.0), 1e-12);
    }

    @Test
    void setPidConstantsUpdatesFeedbackPath() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        controller.setPIDConstants(2.0, 0.0, 0.0);
        controller.setTargetVelocity(10.0);

        // Filtered velocity = 2.5 -> error = 7.5 -> kP * error = 15.
        assertEquals(2.0, controller.kP, 1e-12);
        assertEquals(15.0, controller.update(5.0), 1e-12);
    }

    @Test
    void staticFrictionFollowsTargetSignChange() {
        FFController controller = new FFController(0.0, 0.0, 0.0, 0.5, 0.0, 0.0, -10.0, 10.0);
        controller.setTargetVelocity(10.0);
        assertEquals(0.5, controller.update(0.0), 1e-12);

        controller.setTargetVelocity(-10.0);
        assertEquals(-0.5, controller.update(0.0), 1e-12);
    }
}
