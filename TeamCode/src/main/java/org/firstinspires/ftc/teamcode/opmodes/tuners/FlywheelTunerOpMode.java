package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import java.util.List;
import org.firstinspires.ftc.teamcode.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.robot.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.PFFController;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.Tuners.PFFAutoTuner;

/**
 * Tool OpMode that auto-tunes the flywheel's P + feedforward controller.
 *
 * <p>Edit the MOTORS table below to match your robot: list every motor that drives the flywheel and
 * whether it must be reversed (so all wheels spin the same physical direction under the same power).
 * The first motor is used as the velocity encoder source and must not be reversed.
 *
 * <p>Stage 1 (FF_RAMP): ramps power from 0 to MAX_POWER, fits kS / kV via least squares.
 *
 * <p>Stage 2 (P_RELAY): runs a relay test on top of the identified feedforward at P_SETPOINT and
 * uses the measured ultimate gain to compute a proportional-only gain, {@code kP = 0.5 * kU}. No
 * integral or derivative gains are produced.
 *
 * <p>Stage 3 (VERIFY): attaches a fresh PFFController to the Flywheel, spools at the setpoint and
 * reports the tracking error, overshoot and whether the flywheel holds.
 *
 * <p>Press START to run, then copy the reported kS / kV / kP into the robot configuration.
 */
@TeleOp(name = "Flywheel Tuner", group = "Tuners")
public class FlywheelTunerOpMode extends OpMode {
    /** One entry per flywheel motor. The first entry is the velocity encoder. */
    protected TelemetryManager.TelemetryWrapper telemetry;

    private static final MotorSpec[] MOTORS = {new MotorSpec("flywheel_one", false), new MotorSpec("flywheel_two", true)
    };

    // FF ramp stage
    private static final double MAX_POWER = 0.8;
    private static final double POWER_STEP = 0.05;
    private static final double STEADY_STATE_TIME = 0.6;
    private static final double MOTION_THRESHOLD = 3.0;
    private static final double FF_TIMEOUT_SECONDS = 30.0;

    // P relay stage
    private static final double P_SETPOINT = 1500.0;
    private static final double RELAY_POWER = 0.2;
    private static final int RELAY_CYCLES = 8;
    private static final double RELAY_TIMEOUT_SECONDS = 20.0;
    private static final double P_GAIN_FACTOR = 0.5;

    // Verify stage
    private static final double VERIFY_TOLERANCE = 20.0;
    private static final double VERIFY_SETTLE_SECONDS = 0.5;
    private static final double VERIFY_TIMEOUT_SECONDS = 5.0;

    private Flywheel flywheel;
    private PFFAutoTuner tuner;
    private boolean verifyActive = false;
    private final ElapsedTime verifyTimer = new ElapsedTime();
    private double verifyMaxVelocity = Double.NEGATIVE_INFINITY;
    private double verifyMinVelocity = Double.POSITIVE_INFINITY;
    private double verifySumAbsError = 0;
    private int verifySamples = 0;

    private List<LynxModule> hubs;
    private VoltageSensor voltageSensor;
    private double nominalVoltage = 12.0;
    private double nominalVoltageSum = 0.0;
    private int nominalVoltageSamples = 0;
    private boolean nominalVoltageCaptured = false;

    @Override
    public void init() {
        telemetry = PanelsTelemetry.INSTANCE.getTelemetry().getWrapper();

        if (MOTORS.length == 0) {
            throw new IllegalStateException("Configure at least one motor in MOTORS[]");
        }
        if (MOTORS[0].reversed) {
            throw new IllegalStateException("MOTORS[0] is the velocity encoder and must not be reversed");
        }

        // Manually manage bulk caching (Robot is not constructed in this OpMode).
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        Flywheel built = new Flywheel();
        for (MotorSpec spec : MOTORS) {
            built.addMotor(hardwareMap.get(DcMotorEx.class, spec.name), spec.reversed);
        }
        built.setEncoder(hardwareMap.get(DcMotorEx.class, MOTORS[0].name));
        built.setIdlingPower(0);
        flywheel = built;

        voltageSensor = resolveVoltageSensor();
        double initialVoltage = readBatteryVoltage();
        if (!Double.isNaN(initialVoltage)) {
            nominalVoltage = initialVoltage;
        }
        flywheel.setNominalVoltage(nominalVoltage);
        flywheel.setBatteryVoltage(nominalVoltage);

        tuner = new PFFAutoTuner(
                MAX_POWER,
                POWER_STEP,
                STEADY_STATE_TIME,
                MOTION_THRESHOLD,
                FF_TIMEOUT_SECONDS,
                P_SETPOINT,
                RELAY_POWER,
                RELAY_CYCLES,
                RELAY_TIMEOUT_SECONDS,
                P_GAIN_FACTOR);
    }

    @Override
    public void start() {
        tuner.start();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        flywheel.sampleVelocity();

        sampleNominalVoltage();

        PFFAutoTuner.TuningStates state = tuner.getState();

        if (state == PFFAutoTuner.TuningStates.FAILED) {
            flywheel.setOpenLoopPower(0);
        } else if (state == PFFAutoTuner.TuningStates.COMPLETE) {
            if (!verifyActive) {
                startVerify();
            }
            runVerify();
        } else {
            flywheel.setOpenLoopPower(Range.clip(tuner.update(flywheel.getCurrentVelocity()), -MAX_POWER, MAX_POWER));
        }

        telemetry.addData("State", tuneSummary());
        telemetry.addData("Stage", stageSummary());
        telemetry.addData("Velocity", String.format("%.0f", flywheel.getCurrentVelocity()));
        telemetry.addData("Power", String.format("%.3f", flywheel.getPower()));
        telemetry.addData("Battery voltage", String.format("%.2f V", getDisplayVoltage()));

        if (state != PFFAutoTuner.TuningStates.IDLE) {
            telemetry.addLine();
            telemetry.addData("kS", String.format("%.5f", tuner.kS));
            telemetry.addData("kV", String.format("%.7f", tuner.kV));
            if (state != PFFAutoTuner.TuningStates.TUNING || tuner.getStage() == PFFAutoTuner.TuningStages.P_RELAY) {
                telemetry.addData("kU", String.format("%.5f", tuner.ultimateGain));
                telemetry.addData("kP", String.format("%.5f", tuner.kP));
            }
            telemetry.addData("Setpoint", String.format("%.0f", P_SETPOINT));
            telemetry.addData("Nominal voltage", String.format("%.2f V%s", nominalVoltage, nominalVoltageCaptured ? "" : " (measuring)"));
        }

        if (state == PFFAutoTuner.TuningStates.FAILED && tuner.failureReason != null) {
            telemetry.addData("Failure", tuner.failureReason);
        }

        if (state == PFFAutoTuner.TuningStates.COMPLETE) {
            telemetry.addLine();
            telemetry.addData("Verify error", String.format("%.1f", P_SETPOINT - flywheel.getCurrentVelocity()));
            telemetry.addData("Verify reached", flywheel.velocityReached());
            if (verifySamples > 0) {
                telemetry.addData("Verify overshoot", String.format("%.1f", verifyMaxVelocity - P_SETPOINT));
                telemetry.addData("Verify max drop", String.format("%.1f", P_SETPOINT - verifyMinVelocity));
                telemetry.addData("Verify mean |error|", String.format("%.1f", verifySumAbsError / verifySamples));
            }
            if (verifyTimer.seconds() > VERIFY_TIMEOUT_SECONDS) {
                telemetry.addData("Verdict", flywheel.velocityReached() ? "HOLDS" : "DOES NOT HOLD");
            }
            telemetry.addLine("Copy kS, kV, kP, NOMINAL_VOLTAGE into Outtake config.");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (flywheel != null) {
            flywheel.stop();
        }

        if (hubs != null) {
            for (LynxModule hub : hubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }
    }

    private void startVerify() {
        captureNominalVoltage();

        // Persist the measured nominal for this session so the next Outtake instance is plug-and-play.
        Outtake.NOMINAL_VOLTAGE = nominalVoltage;
        flywheel.setNominalVoltage(nominalVoltage);
        flywheel.setBatteryVoltage(nominalVoltage);

        PFFController controller = new PFFController(tuner.kP, tuner.kS, tuner.kV, 0.0, -MAX_POWER, MAX_POWER);

        flywheel.setController(controller);
        flywheel.setTolerance(VERIFY_TOLERANCE);
        flywheel.setTargetVelocity(P_SETPOINT);
        flywheel.mode = Flywheel.FlywheelMode.PRIMED;

        verifyActive = true;
        verifyTimer.reset();
        verifyMaxVelocity = Double.NEGATIVE_INFINITY;
        verifyMinVelocity = Double.POSITIVE_INFINITY;
        verifySumAbsError = 0;
        verifySamples = 0;
    }

    private void runVerify() {
        flywheel.update();

        double velocity = flywheel.getCurrentVelocity();
        double error = P_SETPOINT - velocity;

        if (verifyTimer.seconds() >= VERIFY_SETTLE_SECONDS) {
            verifyMaxVelocity = Math.max(verifyMaxVelocity, velocity);
            verifyMinVelocity = Math.min(verifyMinVelocity, velocity);
            verifySumAbsError += Math.abs(error);
            verifySamples++;
        }
    }

    private void sampleNominalVoltage() {
        if (nominalVoltageCaptured || tuner.getStage() != PFFAutoTuner.TuningStages.FF_RAMP) {
            return;
        }
        double voltage = readBatteryVoltage();
        if (!Double.isNaN(voltage)) {
            nominalVoltageSum += voltage;
            nominalVoltageSamples++;
        }
    }

    private void captureNominalVoltage() {
        if (nominalVoltageCaptured) {
            return;
        }
        if (nominalVoltageSamples > 0) {
            nominalVoltage = nominalVoltageSum / nominalVoltageSamples;
        } else {
            double voltage = readBatteryVoltage();
            if (!Double.isNaN(voltage)) {
                nominalVoltage = voltage;
            }
        }
        nominalVoltageCaptured = true;
    }

    private double getDisplayVoltage() {
        double voltage = readBatteryVoltage();
        return Double.isNaN(voltage) ? nominalVoltage : voltage;
    }

    private VoltageSensor resolveVoltageSensor() {
        VoltageSensor sensor = null;
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor candidate : hardwareMap.voltageSensor) {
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

    private String tuneSummary() {
        switch (tuner.getState()) {
            case IDLE:
                return "IDLE - press START";
            case TUNING:
                return "TUNING";
            case COMPLETE:
                return "COMPLETE";
            case FAILED:
                return "FAILED";
            default:
                return tuner.getState().name();
        }
    }

    private String stageSummary() {
        if (verifyActive) {
            return "VERIFY";
        }

        switch (tuner.getStage()) {
            case FF_RAMP:
                return "FF_RAMP";
            case P_RELAY:
                return "P_RELAY";
            default:
                return tuner.getStage().name();
        }
    }

    private static class MotorSpec {
        private final String name;
        private final boolean reversed;

        private MotorSpec(String name, boolean reversed) {
            this.name = name;
            this.reversed = reversed;
        }
    }
}
