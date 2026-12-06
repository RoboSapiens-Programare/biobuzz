package org.firstinspires.ftc.teamcode.utils.ControlSystems;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.Test;

class ControllerTest {
    private static final class MinimalController extends Controller {
        @Override
        public double update(double currentVelocity) {
            return 0.0;
        }
    }

    @Test
    void optionalHooksHaveSafeDefaults() {
        Controller controller = new MinimalController();

        assertDoesNotThrow(() -> controller.setTargetVelocity(100.0));
        assertDoesNotThrow(() -> controller.setTolerance(5.0));
        assertDoesNotThrow(controller::reset);
        assertFalse(controller.velocityReached());
    }
}
