package org.firstinspires.ftc.teamcode.utils.ControlSystems.Tuners;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class PIDTunerTest {
    @Test
    void relayOutputPushesTowardSetpointAndFlipsAboveIt() {
        PIDTuner tuner = new PIDTuner(100.0, 0.5, 3);
        tuner.start(0.0);

        assertEquals(0.5, tuner.update(50.0), 1e-12);
        assertEquals(-0.5, tuner.update(150.0), 1e-12);
    }

    @Test
    void startingAboveSetpointStartsWithNegativePower() {
        PIDTuner tuner = new PIDTuner(100.0, 0.5, 3);
        tuner.start(150.0);

        assertEquals(-0.5, tuner.update(150.0), 1e-12);
    }

    @Test
    void zieglerNicholsMathMatchesFormula() {
        PIDTuner tuner = new PIDTuner(0.0, 2.0, 4);

        tuner.computeCoefficients(4.0, 5.0, 2);

        double tU = 4.0 / 2.0;
        double avgAmplitude = 5.0 / 2.0;
        double kU = (4.0 * 2.0) / (Math.PI * avgAmplitude);

        assertEquals(kU, tuner.ultimateGain, 1e-12);
        assertEquals(0.6 * kU, tuner.kP, 1e-12);
        assertEquals((1.2 * kU) / tU, tuner.kI, 1e-12);
        assertEquals(0.075 * kU * tU, tuner.kD, 1e-12);
        assertEquals(PIDTuner.TuningStates.COMPLETE, tuner.getState());
    }

    @Test
    void fitFailsWithoutCycles() {
        PIDTuner tuner = new PIDTuner(0.0, 1.0, 3);

        tuner.computeCoefficients(1.0, 2.0, 0);

        assertEquals(PIDTuner.TuningStates.FAILED, tuner.getState());
    }

    @Test
    void fitFailsWithZeroAmplitude() {
        PIDTuner tuner = new PIDTuner(0.0, 1.0, 3);

        tuner.computeCoefficients(1.0, 0.0, 2);

        assertEquals(PIDTuner.TuningStates.FAILED, tuner.getState());
    }

    @Test
    void updateReturnsZeroWhenIdleOrComplete() {
        PIDTuner tuner = new PIDTuner(100.0, 0.5, 3);

        assertEquals(0.0, tuner.update(0.0), 1e-12);

        tuner.computeCoefficients(4.0, 5.0, 2);
        assertEquals(0.0, tuner.update(0.0), 1e-12);
    }
}
