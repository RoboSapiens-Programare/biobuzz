package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import dev.frozenmilk.dairy.cachinghardware.CachingServo;
import org.firstinspires.ftc.teamcode.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.mechanisms.Roller;
import org.firstinspires.ftc.teamcode.robot.ActionLogger;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.PFFController;

@Configurable
public class Outtake implements Subsystem {

    private final Flywheel flywheel = new Flywheel();
    private final PFFController flywheelController;
    private final Roller rollers = new Roller();

    private final CachingServo gate;
    private final CachingServo pivot_left, pivot_right;
    public static final double PIVOT_RANGE = Math.toRadians(360.0 * (90.0 / 20.0) * (32.0 / 128.0));
    private static final double PIVOT_TOLERANCE = 0.002;
    public static double aimOffset = Math.toRadians(0);

    private Tracker tracker;
    private boolean firing = false;

    private double lastGatePosition = Double.NaN;
    private int lastAimVersion = Integer.MIN_VALUE;

    private double lastKP = Double.NaN;
    private double lastKS = Double.NaN;
    private double lastKV = Double.NaN;

    public static double GATE_OPEN = 0.1;

    public static double GATE_CLOSED = 0.36;

    public static double kP = 0.00793;
    public static double kS = 0.056496;
    public static double kV = 0.0003672;
    /**
     * Battery voltage the flywheel feedforward gains (kS/kV) were tuned at. Runtime power is
     * scaled by {@code NOMINAL_VOLTAGE / currentBatteryVoltage} to keep behavior consistent as the
     * battery sags. The flywheel tuner measures and writes this value.
     */
    public static double NOMINAL_VOLTAGE = 12.82;
    /** EMA alpha for the battery voltage reading (battery voltage changes slowly). */
    public static double VOLTAGE_FILTER_ALPHA = 0.15;
    /** Maximum speed error to *enter* the ready state (t/s). */
    public static double READY_ENTER_TOLERANCE = 20.0;
    /** Speed error that immediately *exits* the ready state (t/s). */
    public static double READY_EXIT_TOLERANCE = 40.0;
    private static final int READY_CONSECUTIVE_LOOPS = 3;

    public double pivotPos = 0;
    public static double hoodAngle = 0.45;
    public double hoodPos = 0.05;

    private final ExclusionGate exclusionGate;
    private final VoltageSensor voltageSensor;
    private double batteryVoltage = NOMINAL_VOLTAGE;
    private boolean voltageInitialized = false;
    private boolean shotReady = false;
    private int readyStreak = 0;

    private final CachingServo hood;

    public Outtake(HardwareMap hwMap, ExclusionGate exclusionGate) {
        this.exclusionGate = exclusionGate;

        flywheel.addMotor(hwMap.get(DcMotorEx.class, "flywheel_one"), true)
                .addMotor(hwMap.get(DcMotorEx.class, "flywheel_two"))
                .setEncoder(hwMap.get(DcMotorEx.class, "flywheel_one"))
                .setTolerance(20)
                .setIdlingPower(0.2)
                .setNominalVoltage(NOMINAL_VOLTAGE);

        flywheelController = new PFFController(kP, kS, kV, 0.0, -1.0, 1.0);
        flywheel.setController(flywheelController);

        gate = new CachingServo(hwMap.get(Servo.class, "gate"));

        hood = new CachingServo(hwMap.get(Servo.class, "hood"));

        pivot_left = new CachingServo(hwMap.get(Servo.class, "turret_left"));

        pivot_right = new CachingServo(hwMap.get(Servo.class, "turret_right"));

        pivot_left.setCachingTolerance(PIVOT_TOLERANCE);
        pivot_right.setCachingTolerance(PIVOT_TOLERANCE);

        voltageSensor = resolveVoltageSensor(hwMap);
    }

    @Override
    public void init() {}

    @Override
    public void update() {
        if (kP != lastKP || kS != lastKS || kV != lastKV) {
            lastKP = kP;
            lastKS = kS;
            lastKV = kV;
            flywheelController.kP = kP;
            flywheelController.kS = kS;
            flywheelController.kV = kV;
        }

        flywheel.setNominalVoltage(NOMINAL_VOLTAGE);
        double voltage = readBatteryVoltage();
        if (voltage > 0) {
            if (!voltageInitialized) {
                batteryVoltage = voltage;
                voltageInitialized = true;
            } else {
                double alpha = Range.clip(VOLTAGE_FILTER_ALPHA, 0.0, 1.0);
                batteryVoltage += alpha * (voltage - batteryVoltage);
            }
            flywheel.setBatteryVoltage(batteryVoltage);
        }

        if (tracker != null && Tracker.isEnabled()) {
            if (!Robot.TUNING) {
                double trackerVelocity = tracker.getVelocity();
                if (firing || trackerVelocity > 0) {
                    flywheel.setTargetVelocity(trackerVelocity);
                }
            }

            int angleVersion = Tracker.getAngleVersion();
            if (angleVersion != lastAimVersion) {
                lastAimVersion = angleVersion;
                aimAt(tracker.getTrackAngle());
            }
        }

        flywheel.sampleVelocity();
        flywheel.update();
        updateShotReady();

        if (firing && !isShotSuppressed()) {
            setGate(GATE_OPEN);
        } else {
            setGate(GATE_CLOSED);
        }

        if (tracker != null && Tracker.isEnabled() && !Robot.TUNING) {
            setHood(tracker.getHood());
        } else {
            setHood(hoodAngle);
        }
    }

    public void setHood(double position) {
        hoodPos = Math.max(0, Math.min(1, position));
        hood.setPosition(hoodPos);
    }

    private void setGate(double position) {
        if (position == lastGatePosition) {
            return;
        }
        lastGatePosition = position;
        if (position == GATE_OPEN) {
            ActionLogger.log("shoot");
        }
        gate.setPosition(position);
    }

    /** True when the robot is currently inside a no-fire zone. */
    public boolean isShotSuppressed() {
        return exclusionGate.isSuppressed();
    }

    public void setTracker(Tracker tracker) {
        this.tracker = tracker;
    }

    public void setFiring(boolean firing) {
        this.firing = firing;
    }

    public boolean isFiring() {
        return firing;
    }

    public double getTarget() {
        return flywheel.getTargetVelocity();
    }

    public double getCurrentSpeed() {
        return flywheel.getCurrentVelocity();
    }

    public double getRawSpeed() {
        return flywheel.getRawVelocity();
    }

    public void setVelocity(double velocity) {
        flywheel.setTargetVelocity(velocity);
    }

    /**
     * Readiness with hysteresis: requires {@value #READY_CONSECUTIVE_LOOPS} consecutive in-band
     * loops to enter the ready state, and drops immediately on a large error. Unlike
     * {@link Flywheel#velocityReached()}, this is meant for gating shots, not tuning.
     */
    public boolean shootReady() {
        return shotReady;
    }

    private void updateShotReady() {
        double error = Math.abs(getTarget() - getCurrentSpeed());
        if (shotReady) {
            if (error > READY_EXIT_TOLERANCE) {
                shotReady = false;
                readyStreak = 0;
            }
            return;
        }

        if (error <= READY_ENTER_TOLERANCE) {
            readyStreak++;
            if (readyStreak >= READY_CONSECUTIVE_LOOPS) {
                shotReady = true;
            }
        } else {
            readyStreak = 0;
        }
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    private static VoltageSensor resolveVoltageSensor(HardwareMap hwMap) {
        VoltageSensor sensor = null;
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor candidate : hwMap.voltageSensor) {
            double v = candidate.getVoltage();
            if (v > 0 && v < min) {
                min = v;
                sensor = candidate;
            }
        }
        return sensor;
    }

    private double readBatteryVoltage() {
        if (voltageSensor == null) {
            return Double.NaN;
        }
        double v = voltageSensor.getVoltage();
        return v > 0 ? v : Double.NaN;
    }

    public void startIdling() {
        flywheel.mode = Flywheel.FlywheelMode.IDLING;
    }

    public void stopIdling() {
        flywheel.mode = Flywheel.FlywheelMode.PRIMED;
    }

    private double angleToPosition(double rad) {
        rad += aimOffset;
        rad = Math.max(Math.min(rad, PIVOT_RANGE / 2), -PIVOT_RANGE / 2); // clip
        rad += PIVOT_RANGE / 2;
        return Math.max(0, Math.min(1, rad / PIVOT_RANGE));
    }

    /**
     * Picks the representation of {@code angleRad} (mod 2&pi;) that is reachable within the pivot's
     * travel range and closest to {@code lastAngleRad}. The pivot can rotate more than one full
     * turn, so directions near the rear have two reachable representations; choosing the nearest
     * one keeps the turret from swinging the long way around.
     */
    static double selectAimAngle(double angleRad, double lastAngleRad, double aimOffset) {
        double min = -PIVOT_RANGE / 2 - aimOffset;
        double max = PIVOT_RANGE / 2 - aimOffset;

        double best = angleRad;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int k = -2; k <= 2; k++) {
            double candidate = angleRad + k * 2 * Math.PI;
            if (candidate < min || candidate > max) {
                continue;
            }
            double distance = Math.abs(candidate - lastAngleRad);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = candidate;
            }
        }

        if (bestDistance == Double.POSITIVE_INFINITY) {
            best = Math.max(min, Math.min(max, angleRad));
        }
        return best;
    }

    public void aimAt(double angleRad) {
        double lastAngle = pivotPos * PIVOT_RANGE - PIVOT_RANGE / 2 - aimOffset;
        double angle = selectAimAngle(angleRad, lastAngle, aimOffset);

        pivotPos = angleToPosition(angle);
        pivot_left.setPosition(pivotPos);
        pivot_right.setPosition(pivotPos);
    }

    @Override
    public void reset() {
        voltageInitialized = false;
        batteryVoltage = NOMINAL_VOLTAGE;
        shotReady = false;
        readyStreak = 0;
    }

    @Override
    public void stop() {
        firing = false;
        setGate(GATE_CLOSED);
        setHood(hoodAngle);
        rollers.idle();
        flywheel.stop();
    }
}
