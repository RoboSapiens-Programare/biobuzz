package org.firstinspires.ftc.teamcode.utils.ControlSystems.Tuners;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Combined proportional + feedforward autotuner for velocity plants such as a flywheel.
 *
 * <p>Stage 1 (FF_RAMP) reuses {@link FFTuner} to identify kS / kV from a power ramp. Stage 2
 * (P_RELAY) runs a Ziegler-Nichols relay test on top of the identified feedforward and uses the
 * measured ultimate gain to compute a proportional-only gain: {@code kP = pGainFactor * kU}. No
 * integral or derivative gains are produced.
 *
 * <p>The relay amplitude is reduced when the feedforward power at the setpoint leaves little
 * headroom below {@code maxPower}, so the test never asks for more than the configured maximum.
 *
 * <p>Usage: feed {@link #update(double)} every loop and apply the returned power to the plant.
 */
public class PFFAutoTuner {
    private static final double MIN_RELAY_POWER = 0.02;

    public enum TuningStates {
        IDLE,
        TUNING,
        COMPLETE,
        FAILED
    }

    public enum TuningStages {
        FF_RAMP,
        P_RELAY
    }

    private final FFTuner ffTuner;
    private final double maxPower;
    private final double setpoint;
    private final double relayPower;
    private final int relayCycles;
    private final double relayTimeoutSeconds;
    private final double pGainFactor;

    private final ElapsedTime relayStageTimer = new ElapsedTime();

    private PIDTuner relayTuner;

    public double kS;
    public double kV;
    public double kP;
    public double ultimateGain;

    /** Human-readable reason the last run failed, or null when it has not failed. */
    public String failureReason;

    private TuningStates state = TuningStates.IDLE;
    private TuningStages stage = TuningStages.FF_RAMP;

    public PFFAutoTuner(
            double maxPower,
            double powerStep,
            double settleTime,
            double thresholdVelocity,
            double ffTimeoutSeconds,
            double setpoint,
            double relayPower,
            int relayCycles,
            double relayTimeoutSeconds,
            double pGainFactor) {
        if (maxPower <= 0 || powerStep <= 0) {
            throw new IllegalArgumentException("maxPower and powerStep must be positive");
        }
        if (setpoint <= 0) {
            throw new IllegalArgumentException("setpoint must be positive");
        }
        if (relayPower <= 0) {
            throw new IllegalArgumentException("relayPower must be positive");
        }
        if (relayCycles <= 0) {
            throw new IllegalArgumentException("relayCycles must be positive");
        }
        if (relayTimeoutSeconds <= 0) {
            throw new IllegalArgumentException("relayTimeoutSeconds must be positive");
        }
        if (!Double.isFinite(pGainFactor) || pGainFactor <= 0) {
            throw new IllegalArgumentException("pGainFactor must be positive");
        }

        this.ffTuner = new FFTuner(maxPower, powerStep, settleTime, thresholdVelocity, ffTimeoutSeconds);
        this.maxPower = maxPower;
        this.setpoint = setpoint;
        this.relayPower = relayPower;
        this.relayCycles = relayCycles;
        this.relayTimeoutSeconds = relayTimeoutSeconds;
        this.pGainFactor = pGainFactor;
    }

    public void start() {
        if (state != TuningStates.IDLE) {
            return;
        }

        state = TuningStates.TUNING;
        stage = TuningStages.FF_RAMP;
        relayTuner = null;
        kS = 0;
        kV = 0;
        kP = 0;
        ultimateGain = 0;
        failureReason = null;

        relayStageTimer.reset();
        ffTuner.start();
    }

    public double update(double measuredVelocity) {
        if (state != TuningStates.TUNING) {
            return 0;
        }

        if (stage == TuningStages.P_RELAY) {
            return updateRelayStage(measuredVelocity);
        }

        return updateFeedforwardStage(measuredVelocity);
    }

    private double updateFeedforwardStage(double measuredVelocity) {
        double power = ffTuner.update(measuredVelocity);

        if (ffTuner.getState() == FFTuner.TuningStates.FAILED) {
            fail("Feedforward ramp failed to produce a fit");
            return 0;
        }

        if (ffTuner.getState() != FFTuner.TuningStates.COMPLETE) {
            return power;
        }

        kS = ffTuner.kS;
        kV = ffTuner.kV;

        double feedforwardPower = feedforwardPower(setpoint);
        double availableRelayPower = maxPower - feedforwardPower;
        if (availableRelayPower < MIN_RELAY_POWER) {
            fail("Not enough power headroom for the relay test at the configured setpoint");
            return 0;
        }

        double effectiveRelayPower = Math.min(relayPower, availableRelayPower);
        relayTuner = new PIDTuner(setpoint, effectiveRelayPower, relayCycles);
        relayTuner.start(measuredVelocity);
        stage = TuningStages.P_RELAY;
        relayStageTimer.reset();

        return feedforwardPower;
    }

    private double updateRelayStage(double measuredVelocity) {
        if (relayStageTimer.seconds() > relayTimeoutSeconds) {
            fail("Relay stage timed out");
            return 0;
        }

        if (relayTuner.getState() == PIDTuner.TuningStates.FAILED) {
            fail("Relay stage could not identify the ultimate gain");
            return 0;
        }

        if (relayTuner.getState() == PIDTuner.TuningStates.COMPLETE) {
            ultimateGain = relayTuner.ultimateGain;
            if (!Double.isFinite(ultimateGain) || ultimateGain <= 0) {
                fail("Relay stage produced an invalid ultimate gain");
                return 0;
            }

            kP = computePGain(ultimateGain, pGainFactor);
            if (!Double.isFinite(kP) || kP <= 0) {
                fail("P gain calculation produced an invalid gain");
                return 0;
            }

            state = TuningStates.COMPLETE;
            return 0;
        }

        return feedforwardPower(setpoint) + relayTuner.update(measuredVelocity);
    }

    private void fail(String reason) {
        state = TuningStates.FAILED;
        failureReason = reason;
    }

    /** Feedforward power for a target velocity, using the identified kS / kV. */
    double feedforwardPower(double velocity) {
        return kS + kV * velocity;
    }

    /** Proportional-only Ziegler-Nichols gain from the measured ultimate gain. */
    static double computePGain(double ultimateGain, double pGainFactor) {
        return pGainFactor * ultimateGain;
    }

    public TuningStates getState() {
        return state;
    }

    public TuningStages getStage() {
        return stage;
    }

    public double getSetpoint() {
        return setpoint;
    }
}
