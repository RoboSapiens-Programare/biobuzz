package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.utils.ControlSystems.Controller;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.FFController;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.PFFController;
import org.junit.jupiter.api.Test;

@SuppressWarnings("deprecation")
class FlywheelTest {
    private static final class RecordingController extends Controller {
        private double targetVelocity = Double.NaN;
        private double tolerance = Double.NaN;
        private int resets = 0;
        private boolean reached = false;

        @Override
        public double update(double currentVelocity) {
            return 0.0;
        }

        @Override
        public void setTargetVelocity(double velocity) {
            targetVelocity = velocity;
        }

        @Override
        public void setTolerance(double tolerance) {
            this.tolerance = tolerance;
        }

        @Override
        public boolean velocityReached() {
            return reached;
        }

        @Override
        public void reset() {
            resets++;
        }
    }

    @Test
    void defaultControllerIsFeedforwardController() {
        assertInstanceOf(FFController.class, new Flywheel().getController());
    }

    @Test
    void setControllerRejectsNull() {
        Flywheel flywheel = new Flywheel();

        assertThrows(IllegalArgumentException.class, () -> flywheel.setController(null));
    }

    @Test
    void setControllerSyncsTargetAndToleranceThenResets() {
        Flywheel flywheel = new Flywheel();
        flywheel.setTargetVelocity(123.0);
        flywheel.setTolerance(4.5);
        RecordingController controller = new RecordingController();

        flywheel.setController(controller);

        assertEquals(123.0, controller.targetVelocity, 1e-12);
        assertEquals(4.5, controller.tolerance, 1e-12);
        assertEquals(1, controller.resets);
    }

    @Test
    void setControllerPreservesControllerToleranceWhenFlywheelToleranceUnset() {
        Flywheel flywheel = new Flywheel();
        RecordingController controller = new RecordingController();
        controller.setTolerance(7.0);

        flywheel.setController(controller);

        assertEquals(7.0, controller.tolerance, 1e-12);
    }

    @Test
    void targetToleranceAndReachedAreForwardedToController() {
        Flywheel flywheel = new Flywheel();
        RecordingController controller = new RecordingController();
        flywheel.setController(controller);

        flywheel.setTargetVelocity(55.0);
        flywheel.setTolerance(2.5);
        controller.reached = true;

        assertEquals(55.0, controller.targetVelocity, 1e-12);
        assertEquals(2.5, controller.tolerance, 1e-12);
        assertTrue(flywheel.velocityReached());
    }

    @Test
    void stopClearsTargetAndAppliedPower() {
        Flywheel flywheel = new Flywheel();
        RecordingController controller = new RecordingController();
        flywheel.setController(controller);
        flywheel.setTargetVelocity(100.0);
        flywheel.setOpenLoopPower(0.7);

        flywheel.stop();

        assertEquals(0.0, controller.targetVelocity, 1e-12);
        assertEquals(0.0, flywheel.getPower(), 1e-12);
    }

    @Test
    void openLoopPowerIsReportedBack() {
        Flywheel flywheel = new Flywheel();

        assertEquals(0.0, flywheel.getPower(), 1e-12);

        flywheel.setOpenLoopPower(0.42);

        assertEquals(0.42, flywheel.getPower(), 1e-12);
    }

    @Test
    void setPidConstantsShimUpdatesFeedforwardController() {
        Flywheel flywheel = new Flywheel();

        flywheel.setPIDConstants(1.0, 2.0, 3.0);

        FFController controller = (FFController) flywheel.getController();
        assertEquals(1.0, controller.kP, 1e-12);
        assertEquals(2.0, controller.kI, 1e-12);
        assertEquals(3.0, controller.kD, 1e-12);
    }

    @Test
    void setFfConstantsShimUpdatesFeedforwardController() {
        Flywheel flywheel = new Flywheel();

        flywheel.setFFConstants(0.1, 0.2, 0.3);

        FFController controller = (FFController) flywheel.getController();
        assertEquals(0.1, controller.kS, 1e-12);
        assertEquals(0.2, controller.kV, 1e-12);
        assertEquals(0.3, controller.kA, 1e-12);
    }

    @Test
    void setFfConstantsShimUpdatesPffController() {
        Flywheel flywheel = new Flywheel();
        PFFController controller = new PFFController(0.0, 0.0, 0.0);
        flywheel.setController(controller);

        flywheel.setFFConstants(0.1, 0.2, 0.3);

        assertEquals(0.1, controller.kS, 1e-12);
        assertEquals(0.2, controller.kV, 1e-12);
        assertEquals(0.3, controller.kA, 1e-12);
    }

    @Test
    void unusedControllerIsNotMutatedByShims() {
        Flywheel flywheel = new Flywheel();
        PFFController controller = new PFFController(0.0, 0.0, 0.0);
        flywheel.setController(controller);

        flywheel.setPIDConstants(1.0, 2.0, 3.0);

        assertEquals(0.0, controller.kP, 1e-12);
        assertFalse(Double.isNaN(controller.kS));
    }
}
