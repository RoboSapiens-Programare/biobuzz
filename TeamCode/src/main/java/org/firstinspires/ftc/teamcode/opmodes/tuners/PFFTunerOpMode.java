package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.List;
import org.firstinspires.ftc.teamcode.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.utils.ControlSystems.PFFController;

/**
 * Tool OpMode that tunes the flywheel's P + feedforward controller live.
 *
 * Edit the MOTORS table below to match your robot: list every motor that drives the flywheel and
 * whether it must be reversed (so all wheels spin the same physical direction under the same power).
 * The first motor is used as the velocity encoder source and must not be reversed.
 *
 * Controls:
 *
 * <ul>
 *   <li>A: toggle the flywheel between stopped and running at the target velocity
 *   <li>B: reset the controller state
 *   <li>LB / RB: select the parameter to adjust
 *   <li>D-pad up / down: coarse adjustment
 *   <li>D-pad left / right: fine adjustment
 * </ul>
 *
 * The gains, target velocity, tolerance, error and applied power are reported to telemetry every
 * cycle. Copy the final gains into the robot's flywheel configuration.
 */
@TeleOp(name = "P+FF Tuner", group = "Tuners")
@Disabled
public class PFFTunerOpMode extends OpMode {
    /** One entry per flywheel motor. The first entry is the velocity encoder. */
    protected TelemetryManager.TelemetryWrapper telemetry;

    private static final MotorSpec[] MOTORS = {new MotorSpec("flywheel_one", false), new MotorSpec("flywheel_two", true)
    };

    private static final double MAX_OUTPUT = 0.8;
    private static final double DEFAULT_KP = 0.0132;
    private static final double DEFAULT_KS = 0.0667;
    private static final double DEFAULT_KV = 0.0003;
    private static final double DEFAULT_TARGET_VELOCITY = 1000.0;
    private static final double DEFAULT_TOLERANCE = 20.0;

    private static final double KP_COARSE_STEP = 0.001;
    private static final double KP_FINE_STEP = 0.0001;
    private static final double KS_COARSE_STEP = 0.005;
    private static final double KS_FINE_STEP = 0.0005;
    private static final double KV_COARSE_STEP = 0.00005;
    private static final double KV_FINE_STEP = 0.000005;
    private static final double TARGET_COARSE_STEP = 50.0;
    private static final double TARGET_FINE_STEP = 5.0;
    private static final double TOLERANCE_COARSE_STEP = 5.0;
    private static final double TOLERANCE_FINE_STEP = 1.0;

    private enum Parameter {
        KP("kP", KP_COARSE_STEP, KP_FINE_STEP),
        KS("kS", KS_COARSE_STEP, KS_FINE_STEP),
        KV("kV", KV_COARSE_STEP, KV_FINE_STEP),
        TARGET("targetVelocity", TARGET_COARSE_STEP, TARGET_FINE_STEP),
        TOLERANCE("tolerance", TOLERANCE_COARSE_STEP, TOLERANCE_FINE_STEP);

        private final String label;
        private final double coarseStep;
        private final double fineStep;

        Parameter(String label, double coarseStep, double fineStep) {
            this.label = label;
            this.coarseStep = coarseStep;
            this.fineStep = fineStep;
        }

        private Parameter next() {
            return values()[(ordinal() + 1) % values().length];
        }

        private Parameter previous() {
            return values()[(ordinal() - 1 + values().length) % values().length];
        }
    }

    private Flywheel flywheel;
    private PFFController controller;
    private List<LynxModule> hubs;

    private double kP = DEFAULT_KP;
    private double kS = DEFAULT_KS;
    private double kV = DEFAULT_KV;
    private double targetVelocity = DEFAULT_TARGET_VELOCITY;
    private double tolerance = DEFAULT_TOLERANCE;

    private Parameter selected = Parameter.KP;
    private boolean running = false;

    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastLeftBumper = false;
    private boolean lastRightBumper = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;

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

        controller = new PFFController(kP, kS, kV, 0.0, -MAX_OUTPUT, MAX_OUTPUT);
        flywheel.setController(controller);
        flywheel.setTolerance(tolerance);
        flywheel.setTargetVelocity(targetVelocity);
        flywheel.mode = Flywheel.FlywheelMode.IDLING;
    }

    @Override
    public void start() {
        controller.reset();
        controller.setTargetVelocity(targetVelocity);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean leftBumper = gamepad1.left_bumper;
        boolean rightBumper = gamepad1.right_bumper;
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        boolean dpadLeft = gamepad1.dpad_left;
        boolean dpadRight = gamepad1.dpad_right;

        if (edge(a, lastA)) {
            running = !running;
            if (running) {
                controller.reset();
                controller.setTargetVelocity(targetVelocity);
                flywheel.mode = Flywheel.FlywheelMode.PRIMED;
            } else {
                flywheel.mode = Flywheel.FlywheelMode.IDLING;
            }
        }

        if (edge(b, lastB)) {
            controller.reset();
            controller.setTargetVelocity(targetVelocity);
        }

        if (edge(leftBumper, lastLeftBumper)) {
            selected = selected.previous();
        }
        if (edge(rightBumper, lastRightBumper)) {
            selected = selected.next();
        }

        if (edge(dpadUp, lastDpadUp)) {
            adjust(selected.coarseStep);
        }
        if (edge(dpadDown, lastDpadDown)) {
            adjust(-selected.coarseStep);
        }
        if (edge(dpadRight, lastDpadRight)) {
            adjust(selected.fineStep);
        }
        if (edge(dpadLeft, lastDpadLeft)) {
            adjust(-selected.fineStep);
        }

        lastA = a;
        lastB = b;
        lastLeftBumper = leftBumper;
        lastRightBumper = rightBumper;
        lastDpadUp = dpadUp;
        lastDpadDown = dpadDown;
        lastDpadLeft = dpadLeft;
        lastDpadRight = dpadRight;

        flywheel.sampleVelocity();
        flywheel.update();

        double currentVelocity = flywheel.getCurrentVelocity();
        double error = targetVelocity - currentVelocity;

        telemetry.addData("Flywheel", running ? "RUNNING" : "OFF");
        telemetry.addData("Selected", selected.label);
        telemetry.addLine();
        telemetry.addData("kP", String.format("%.5f", kP));
        telemetry.addData("kS", String.format("%.5f", kS));
        telemetry.addData("kV", String.format("%.7f", kV));
        telemetry.addData("kA", String.format("%.5f", controller.kA));
        telemetry.addLine();
        telemetry.addData("Target velocity", String.format("%.0f", targetVelocity));
        telemetry.addData("Current velocity", String.format("%.0f", currentVelocity));
        telemetry.addData("Error", String.format("%.1f", error));
        telemetry.addData("Velocity reached", flywheel.velocityReached());
        telemetry.addData("Tolerance", String.format("%.1f", tolerance));
        telemetry.addData("Output power", String.format("%.3f", flywheel.getPower()));
        telemetry.addLine();
        telemetry.addLine("A toggle | B reset | LB/RB select");
        telemetry.addLine("D-pad up/down coarse | left/right fine");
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

    private void adjust(double delta) {
        switch (selected) {
            case KP:
                kP = Math.max(0.0, kP + delta);
                controller.kP = kP;
                controller.reset();
                break;
            case KS:
                kS = Math.max(0.0, kS + delta);
                controller.kS = kS;
                controller.reset();
                break;
            case KV:
                kV = Math.max(0.0, kV + delta);
                controller.kV = kV;
                controller.reset();
                break;
            case TARGET:
                targetVelocity = Math.max(0.0, targetVelocity + delta);
                flywheel.setTargetVelocity(targetVelocity);
                controller.reset();
                break;
            case TOLERANCE:
                tolerance = Math.max(0.0, tolerance + delta);
                flywheel.setTolerance(tolerance);
                break;
        }
    }

    private static boolean edge(boolean current, boolean previous) {
        return current && !previous;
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
