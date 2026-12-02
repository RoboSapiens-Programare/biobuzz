package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DigitalChannel;

public class DebouncedSensor {
    private final DigitalChannel sensor;
    private final long debounceMs;
    private final long pollInterval;
    private boolean occupied;
    private long pendingSinceMs;
    private long lastPoll = 0;
    private final boolean activeHigh;

    public DebouncedSensor(DigitalChannel sensor, long debounceMs, long pollInterval) {
        this(sensor, debounceMs, pollInterval, true);
    }

    public DebouncedSensor(DigitalChannel sensor, long debounceMs, long pollInterval, boolean activeHigh) {
        this.sensor = sensor;
        this.sensor.setMode(DigitalChannel.Mode.INPUT);
        this.debounceMs = debounceMs;
        this.pollInterval = pollInterval;
        this.activeHigh = activeHigh;
    }

    public boolean update(long now) {
        if (now - lastPoll < pollInterval) {
            return false;
        }

        lastPoll = now;

        boolean detected = sensor.getState() == activeHigh;
        if (detected == occupied) {
            pendingSinceMs = 0;
            return false;
        }
        if (pendingSinceMs == 0) {
            pendingSinceMs = now;
            return false;
        }
        if (now - pendingSinceMs >= debounceMs) {
            occupied = detected;
            pendingSinceMs = 0;
            return true;
        }
        return false;
    }

    public boolean isOccupied() {
        return occupied;
    }

    public int get() {
        return isOccupied() ? 1 : 0;
    }
}
