package org.firstinspires.ftc.teamcode.utils.ControlSystems.Tuners;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

class PFFAutoTunerTest {
    private static PFFAutoTuner tuner() {
        return new PFFAutoTuner(0.8, 0.05, 0.1, 3.0, 30.0, 1000.0, 0.2, 8, 20.0, 0.5);
    }

    @Test
    void constructorRejectsInvalidArguments() {
        assertThrows(
                IllegalArgumentException.class,
                () -> new PFFAutoTuner(0.0, 0.05, 0.1, 3.0, 30.0, 1000.0, 0.2, 8, 20.0, 0.5));
        assertThrows(
                IllegalArgumentException.class,
                () -> new PFFAutoTuner(0.8, 0.0, 0.1, 3.0, 30.0, 1000.0, 0.2, 8, 20.0, 0.5));
        assertThrows(
                IllegalArgumentException.class,
                () -> new PFFAutoTuner(0.8, 0.05, 0.1, 3.0, 30.0, 0.0, 0.2, 8, 20.0, 0.5));
        assertThrows(
                IllegalArgumentException.class,
                () -> new PFFAutoTuner(0.8, 0.05, 0.1, 3.0, 30.0, 1000.0, 0.0, 8, 20.0, 0.5));
        assertThrows(
                IllegalArgumentException.class,
                () -> new PFFAutoTuner(0.8, 0.05, 0.1, 3.0, 30.0, 1000.0, 0.2, 0, 20.0, 0.5));
        assertThrows(
                IllegalArgumentException.class,
                () -> new PFFAutoTuner(0.8, 0.05, 0.1, 3.0, 30.0, 1000.0, 0.2, 8, 0.0, 0.5));
        assertThrows(
                IllegalArgumentException.class,
                () -> new PFFAutoTuner(0.8, 0.05, 0.1, 3.0, 30.0, 1000.0, 0.2, 8, 20.0, 0.0));
    }

    @Test
    void initialStateIsIdleAndUpdateDoesNothing() {
        PFFAutoTuner tuner = tuner();

        assertEquals(PFFAutoTuner.TuningStates.IDLE, tuner.getState());
        assertEquals(PFFAutoTuner.TuningStages.FF_RAMP, tuner.getStage());
        assertEquals(0.0, tuner.update(100.0), 1e-12);
    }

    @Test
    void startBeginsFeedforwardRamp() {
        PFFAutoTuner tuner = tuner();

        tuner.start();

        assertEquals(PFFAutoTuner.TuningStates.TUNING, tuner.getState());
        assertEquals(PFFAutoTuner.TuningStages.FF_RAMP, tuner.getStage());
    }

    @Test
    void proportionalGainScalesTheUltimateGain() {
        assertEquals(0.02, PFFAutoTuner.computePGain(0.04, 0.5), 1e-12);
        assertEquals(0.03, PFFAutoTuner.computePGain(0.04, 0.75), 1e-12);
    }

    @Test
    void feedforwardPowerUsesIdentifiedGains() {
        PFFAutoTuner tuner = tuner();
        tuner.kS = 0.1;
        tuner.kV = 0.0002;

        assertEquals(0.3, tuner.feedforwardPower(1000.0), 1e-12);
    }
}
