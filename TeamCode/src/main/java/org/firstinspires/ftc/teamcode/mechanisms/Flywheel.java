package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.Controller;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.FFController;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.PFFController;

public class Flywheel implements Mechanism {
    private Controller controller = new FFController(0, 0, 0, 0, 0, 0);

    private final List<CachingDcMotorEx> motors = new ArrayList<>();
    private CachingDcMotorEx encoder;
    public double idlingPower = 0;
    private double targetVelocity;
    private double tolerance = Double.NaN;
    private double integralTolerance = Double.NaN;
    private double lastPower = Double.NaN;

    public enum FlywheelMode {
        IDLING,
        PRIMED
    }

    public FlywheelMode mode = FlywheelMode.IDLING;

    public Flywheel setEncoder(DcMotorEx encoder) {
        this.encoder = new CachingDcMotorEx(encoder);
        return this;
    }

    public Flywheel addMotor(DcMotorEx motor, boolean reverse) {
        CachingDcMotorEx motorC = new CachingDcMotorEx(motor);

        motorC.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motorC.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorC.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorC.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        motors.add(motorC);

        return this;
    }

    public Flywheel addMotor(DcMotorEx motor) {
        return addMotor(motor, false);
    }

    /**
     * Replaces the active velocity controller. The flywheel's current target velocity and tolerance
     * are copied to the new controller before it is reset.
     */
    public void setController(Controller controller) {
        if (controller == null) {
            throw new IllegalArgumentException("controller must not be null");
        }

        this.controller = controller;
        controller.setTargetVelocity(targetVelocity);

        if (!Double.isNaN(tolerance)) {
            controller.setTolerance(tolerance);
        }

        if (controller instanceof FFController && !Double.isNaN(integralTolerance)) {
            ((FFController) controller).setIntegralTolerance(integralTolerance);
        }

        controller.reset();
    }

    public Controller getController() {
        return controller;
    }

    /**
     * @deprecated Configure and attach a controller with {@link #setController(Controller)} instead.
     */
    @Deprecated
    public Flywheel setPIDConstants(double kP, double kI, double kD) {
        if (controller instanceof FFController) {
            ((FFController) controller).setPIDConstants(kP, kI, kD);
        }

        return this;
    }

    /**
     * @deprecated Configure and attach a controller with {@link #setController(Controller)} instead.
     */
    @Deprecated
    public Flywheel setFFConstants(double kS, double kV, double kA) {
        if (controller instanceof FFController) {
            FFController ffController = (FFController) controller;
            ffController.kS = kS;
            ffController.kV = kV;
            ffController.kA = kA;
        } else if (controller instanceof PFFController) {
            PFFController pffController = (PFFController) controller;
            pffController.kS = kS;
            pffController.kV = kV;
            pffController.kA = kA;
        }

        return this;
    }

    public void setTargetVelocity(double velocity) {
        targetVelocity = velocity;
        controller.setTargetVelocity(velocity);
    }

    public boolean velocityReached() {
        return controller.velocityReached();
    }

    public double getCurrentVelocity() {
        return encoder.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public Flywheel setTolerance(double tolerance) {
        this.tolerance = tolerance;
        controller.setTolerance(tolerance);
        return this;
    }

    /**
     * @deprecated Only supported by {@link FFController}. Configure the controller directly instead.
     */
    @Deprecated
    public Flywheel setIntegralTolerance(double integralTolerance) {
        this.integralTolerance = integralTolerance;
        if (controller instanceof FFController) {
            ((FFController) controller).setIntegralTolerance(integralTolerance);
        }

        return this;
    }

    public Flywheel setIdlingPower(double p) {
        idlingPower = p;
        return this;
    }

    @Override
    public void init() {}

    private void applyPower(double power) {
        if (power == lastPower) {
            return;
        }
        lastPower = power;
        for (int i = 0, n = motors.size(); i < n; i++) {
            motors.get(i).setPower(power);
        }
    }

    /**
     * Applies raw motor power, bypassing the active controller. Intended for tuner ramp/relay
     * stages.
     */
    public void setOpenLoopPower(double power) {
        applyPower(power);
    }

    /** Returns the last power written to the flywheel motors. */
    public double getPower() {
        return Double.isNaN(lastPower) ? 0.0 : lastPower;
    }

    @Override
    public void update() {
        switch (mode) {
            case IDLING:
                applyPower(idlingPower);
                break;
            case PRIMED:
                applyPower(controller.update(encoder.getVelocity()));
                break;
        }
    }

    @Override
    public void reset() {
        controller.reset();

        for (int i = 0, n = motors.size(); i < n; i++) {
            motors.get(i).setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motors.get(i).setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void stop() {
        targetVelocity = 0;
        controller.setTargetVelocity(0);
        applyPower(0);
    }
}
