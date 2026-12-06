package org.firstinspires.ftc.teamcode.utils.ControlSystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import org.junit.jupiter.api.Test;

class PIDFControllerTest {
    @Test
    void pOnlyOutputIsClipped() {
        PIDFController controller = new PIDFController(2.0, 0.0, 0.0, 0.0, -1.0, 1.0);
        controller.setSetpoint(100.0);

        assertEquals(1.0, controller.update(0.0), 1e-12);
    }

    @Test
    void targetReachedRespectsTolerance() {
        PIDFController controller = new PIDFController(2.0, 0.0, 0.0, 0.0, -1.0, 1.0);
        controller.setTolerance(10.0);
        controller.setSetpoint(100.0);

        controller.update(95.0);

        assertTrue(controller.targetReached());
    }

    @Test
    void resetClearsIntegralAndError() {
        PIDFController controller = new PIDFController(2.0, 1.0, 0.0, 0.0, -1.0, 1.0);
        controller.setSetpoint(100.0);
        controller.update(0.0);

        controller.reset();

        assertEquals(1.0, controller.update(0.0), 1e-12);
    }

    @Test
    void derivativeTermIsClamped() {
        PIDFController controller = new PIDFController(0.0, 0.0, 1e-3, 0.0, -10.0, 10.0);
        controller.setSetpoint(1_000_000.0);

        assertEquals(0.1, controller.update(0.0), 1e-12);
    }

    @Test
    void feedforwardTermUsesToleranceBoundary() {
        PIDFController controller = new PIDFController(0.0, 0.0, 0.0, 2.5, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setSetpoint(10.0);

        controller.update(9.0);
        assertTrue(controller.targetReached());

        controller = new PIDFController(0.0, 0.0, 0.0, 2.5, -10.0, 10.0);
        controller.setTolerance(1.0);
        controller.setSetpoint(10.0);

        assertEquals(2.5, controller.update(0.0), 1e-12);
    }

    @Test
    void integralStateIsBoundedAndResetByBand() throws Exception {
        PIDFController controller = new PIDFController(0.0, 0.5, 0.0, 0.0, -100.0, 100.0);
        Field integralField = PIDFController.class.getDeclaredField("integral");
        integralField.setAccessible(true);
        integralField.set(controller, 1_000_000.0);

        controller.setSetpoint(1000.0);
        assertEquals(1.0, controller.update(0.0), 1e-12);

        controller.setSetpoint(0.0);
        controller.update(0.0);
        assertEquals(0.0, controller.update(0.0), 1e-12);
    }

    @Test
    void setTargetVelocityIsAnAliasForSetSetpoint() {
        PIDFController viaVelocity = new PIDFController(2.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        PIDFController viaSetpoint = new PIDFController(2.0, 0.0, 0.0, 0.0, -100.0, 100.0);

        viaVelocity.setTargetVelocity(10.0);
        viaSetpoint.setSetpoint(10.0);

        assertEquals(viaSetpoint.update(5.0), viaVelocity.update(5.0), 1e-12);
    }

    @Test
    void velocityReachedMatchesTargetReached() {
        PIDFController controller = new PIDFController(1.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        controller.setTolerance(1.0);
        controller.setTargetVelocity(10.0);

        controller.update(9.5);
        assertTrue(controller.velocityReached());
        assertTrue(controller.targetReached());

        controller.update(8.0);
        assertFalse(controller.velocityReached());
        assertFalse(controller.targetReached());
    }

    @Test
    void negativeOutputIsClipped() {
        PIDFController controller = new PIDFController(2.0, 0.0, 0.0, 0.0, -1.0, 1.0);
        controller.setSetpoint(-100.0);

        assertEquals(-1.0, controller.update(0.0), 1e-12);
    }

    @Test
    void setIntegralToleranceResetsAccumulatedIntegral() {
        PIDFController controller = new PIDFController(0.0, 0.5, 0.0, 0.0, -100.0, 100.0);
        controller.setTargetVelocity(1000.0);

        assertTrue(controller.update(0.0) > 0.0);

        controller.setIntegralTolerance(2000.0);
        assertEquals(0.0, controller.update(0.0), 1e-12);
    }
}
