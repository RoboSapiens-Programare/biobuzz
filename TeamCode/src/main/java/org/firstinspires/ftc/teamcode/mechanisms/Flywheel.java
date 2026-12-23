package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;
import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;
import java.util.ArrayList;
import java.util.Arrays;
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

    private double nominalVoltage = 12.0;
    private double batteryVoltage = 12.0;

    private static final int VELOCITY_SAMPLE_COUNT = 5;
    private final double[] velocitySamples = new double[VELOCITY_SAMPLE_COUNT];
    private final double[] sortedScratch = new double[VELOCITY_SAMPLE_COUNT];
    private int velocitySampleCount = 0;
    private int velocitySampleIndex = 0;
    private double currentVelocity = 0.0;
    private double rawVelocity = 0.0;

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

    /** Trimmed-mean velocity from the last {@value #VELOCITY_SAMPLE_COUNT} encoder readings. */
    public double getCurrentVelocity() {
        return currentVelocity;
    }

    /** Most recent raw encoder velocity reading, before trimmed-mean filtering. */
    public double getRawVelocity() {
        return rawVelocity;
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

    /**
     * Sets the battery voltage the feedforward gains were tuned at. The controller output is scaled
     * by {@code nominalVoltage / batteryVoltage} so the same gains behave consistently as the
     * battery sags.
     */
    public Flywheel setNominalVoltage(double nominalVoltage) {
        if (nominalVoltage > 0) {
            this.nominalVoltage = nominalVoltage;
        }
        return this;
    }

    /** Sets the current battery voltage used for feedforward/command compensation. */
    public void setBatteryVoltage(double batteryVoltage) {
        if (batteryVoltage > 0) {
            this.batteryVoltage = batteryVoltage;
        }
    }

    public double getNominalVoltage() {
        return nominalVoltage;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    private double compensate(double power) {
        return Range.clip(power * (nominalVoltage / batteryVoltage), -1.0, 1.0);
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

    /**
     * Reads the encoder once and updates the trimmed-mean velocity estimate: sorts the last
     * {@value #VELOCITY_SAMPLE_COUNT} readings, drops the min and max (once at least 3 samples are
     * available), and averages the rest. This rejects single-sample spikes while averaging out
     * ordinary jitter. Call once per loop after bulk-cache clearing; {@link #update()} uses this
     * estimate rather than reading the encoder again.
     */
    public void sampleVelocity() {
        rawVelocity = encoder.getVelocity();
        velocitySamples[velocitySampleIndex] = rawVelocity;
        velocitySampleIndex = (velocitySampleIndex + 1) % VELOCITY_SAMPLE_COUNT;
        if (velocitySampleCount < VELOCITY_SAMPLE_COUNT) {
            velocitySampleCount++;
        }

        System.arraycopy(velocitySamples, 0, sortedScratch, 0, velocitySampleCount);
        Arrays.sort(sortedScratch, 0, velocitySampleCount);

        int trim = velocitySampleCount >= 3 ? 1 : 0;
        double sum = 0;
        for (int i = trim; i < velocitySampleCount - trim; i++) {
            sum += sortedScratch[i];
        }
        currentVelocity = sum / (velocitySampleCount - 2 * trim);
    }

    @Override
    public void update() {
        switch (mode) {
            case IDLING:
                applyPower(compensate(idlingPower));
                break;
            case PRIMED:
                applyPower(compensate(controller.update(currentVelocity)));
                break;
        }
    }

    @Override
    public void reset() {
        controller.reset();

        Arrays.fill(velocitySamples, 0);
        velocitySampleCount = 0;
        velocitySampleIndex = 0;
        currentVelocity = 0;
        rawVelocity = 0;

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
