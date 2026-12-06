package org.firstinspires.ftc.teamcode.utils.ControlSystems.Tuners;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.Arrays;
import org.junit.jupiter.api.Test;

class FFTunerTest {
    @Test
    void constructorRejectsNonPositivePowerOrStep() {
        assertThrows(IllegalArgumentException.class, () -> new FFTuner(0.0, 0.1, 0.1, 1.0));
        assertThrows(IllegalArgumentException.class, () -> new FFTuner(-1.0, 0.1, 0.1, 1.0));
        assertThrows(IllegalArgumentException.class, () -> new FFTuner(1.0, 0.0, 0.1, 1.0));
        assertThrows(IllegalArgumentException.class, () -> new FFTuner(1.0, -0.1, 0.1, 1.0));
    }

    @Test
    void initialStateIsIdleAndStartBeginsRamp() {
        FFTuner tuner = new FFTuner(1.0, 0.1, 0.1, 1.0);

        assertEquals(FFTuner.TuningStates.IDLE, tuner.getState());
        assertEquals(FFTuner.TuningStages.FF_RAMP, tuner.getStage());
        assertEquals(0.0, tuner.update(100.0), 1e-12);

        tuner.start();

        assertEquals(FFTuner.TuningStates.TUNING, tuner.getState());
        assertEquals(FFTuner.TuningStages.FF_RAMP, tuner.getStage());
    }

    @Test
    void leastSquaresFitRecoversGains() {
        FFTuner tuner = new FFTuner(1.0, 0.1, 0.1, 1.0);

        tuner.computeCoefficients(Arrays.asList(1.0, 1.5, 2.0), Arrays.asList(100.0, 200.0, 300.0), false, 0.0);

        assertEquals(0.5, tuner.kS, 1e-12);
        assertEquals(0.005, tuner.kV, 1e-12);
    }

    @Test
    void negativeInterceptFallsBackToMeasuredBreakawayPower() {
        FFTuner tuner = new FFTuner(1.0, 0.1, 0.1, 1.0);

        tuner.computeCoefficients(Arrays.asList(0.1, 0.3, 0.5), Arrays.asList(100.0, 200.0, 300.0), true, 0.25);

        assertEquals(0.25, tuner.kS, 1e-12);
        assertEquals(0.002, tuner.kV, 1e-12);
    }

    @Test
    void negativeInterceptWithNoBreakawaySampleClampsKsToZero() {
        FFTuner tuner = new FFTuner(1.0, 0.1, 0.1, 1.0);

        tuner.computeCoefficients(Arrays.asList(0.1, 0.3, 0.5), Arrays.asList(100.0, 200.0, 300.0), false, 0.25);

        assertEquals(0.0, tuner.kS, 1e-12);
    }

    @Test
    void fitFailsWithFewerThanTwoSamples() {
        FFTuner tuner = new FFTuner(1.0, 0.1, 0.1, 1.0);

        tuner.computeCoefficients(Arrays.asList(1.0), Arrays.asList(100.0), false, 0.0);

        assertEquals(FFTuner.TuningStates.FAILED, tuner.getState());
    }

    @Test
    void fitFailsWithZeroVelocitySpread() {
        FFTuner tuner = new FFTuner(1.0, 0.1, 0.1, 1.0);

        tuner.computeCoefficients(Arrays.asList(1.0, 2.0, 3.0), Arrays.asList(100.0, 100.0, 100.0), false, 0.0);

        assertEquals(FFTuner.TuningStates.FAILED, tuner.getState());
    }
}
