package org.firstinspires.ftc.teamcode.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class FrequencyMonitorTest {
    @Test
    void allMetricsStartAtZero() {
        FrequencyMonitor monitor = new FrequencyMonitor();

        assertEquals(0.0, monitor.getInstantHz(), 1e-12);
        assertEquals(0.0, monitor.getSmoothedHz(), 1e-12);
        assertEquals(0.0, monitor.getMs(), 1e-12);
        assertEquals(0.0, monitor.getOnUpdateMs(), 1e-12);
        assertEquals(0.0, monitor.getSchedulerMs(), 1e-12);
        assertEquals(0.0, monitor.getRobotMs(), 1e-12);
        assertEquals(0.0, monitor.getTelemetryMs(), 1e-12);
    }

    @Test
    void stageTimingsAreNonNegative() {
        FrequencyMonitor monitor = new FrequencyMonitor();

        monitor.beginStage();
        monitor.endOnUpdate();
        assertTrue(monitor.getOnUpdateMs() >= 0.0);

        monitor.beginStage();
        monitor.endScheduler();
        assertTrue(monitor.getSchedulerMs() >= 0.0);

        monitor.beginStage();
        monitor.endRobot();
        assertTrue(monitor.getRobotMs() >= 0.0);

        monitor.beginStage();
        monitor.endTelemetry();
        assertTrue(monitor.getTelemetryMs() >= 0.0);
    }
}
