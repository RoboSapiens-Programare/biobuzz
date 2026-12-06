package org.firstinspires.ftc.teamcode.utils.ControlSystems;

/**
 * Base class for velocity controllers used by mechanisms such as the flywheel.
 *
 * <p>Implementations take the current velocity in encoder ticks per second and return a motor
 * power clamped to their configured output range.
 */
public abstract class Controller {
    public abstract double update(double currentVelocity);

    public void setTargetVelocity(double velocity) {}

    public void setTolerance(double tolerance) {}

    public boolean velocityReached() {
        return false;
    }

    public void reset() {}
}
