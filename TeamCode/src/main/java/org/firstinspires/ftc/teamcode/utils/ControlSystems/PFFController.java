package org.firstinspires.ftc.teamcode.utils.ControlSystems;

import com.qualcomm.robotcore.util.Range;

/**
 * Proportional + feedforward velocity controller.
 *
 * <p>Output = kP * error + kS * signum(targetVelocity) + kV * targetVelocity + kA *
 * targetAcceleration. There is deliberately no integral or derivative term, so this controller is
 * simple to tune and does not wind up when the mechanism is held against a hard stop.
 */
public class PFFController extends Controller {
    // 1. TUNING VARIABLES
    public double kP;
    public double kS;
    public double kV;
    public double kA;

    public double maxOutput;
    public double minOutput;

    // 2. STATE VARIABLES
    private double targetVelocity = 0;
    private double targetAcceleration = 0;
    private double error = 0;
    private double tolerance = 0;

    public PFFController(double kP, double kS, double kV) {
        this(kP, kS, kV, 0.0, -1.0, 1.0);
    }

    public PFFController(double kP, double kS, double kV, double kA) {
        this(kP, kS, kV, kA, -1.0, 1.0);
    }

    public PFFController(double kP, double kS, double kV, double kA, double minOutput, double maxOutput) {
        this.kP = kP;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;

        this.minOutput = minOutput;
        this.maxOutput = maxOutput;
    }

    @Override
    public void setTargetVelocity(double velocity) {
        this.targetVelocity = velocity;
    }

    public void setTargetAcceleration(double acceleration) {
        this.targetAcceleration = acceleration;
    }

    @Override
    public double update(double currentVelocity) {
        this.error = targetVelocity - currentVelocity;

        double output = kP * error + kS * Math.signum(targetVelocity) + kV * targetVelocity + kA * targetAcceleration;

        return Range.clip(output, minOutput, maxOutput);
    }

    @Override
    public void reset() {
        error = 0;
    }

    @Override
    public void setTolerance(double tolerance) {
        this.tolerance = tolerance;
    }

    @Override
    public boolean velocityReached() {
        return Math.abs(error) <= tolerance;
    }
}
