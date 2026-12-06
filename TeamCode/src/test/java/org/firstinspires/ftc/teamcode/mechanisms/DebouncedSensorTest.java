package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DigitalChannelController;
import com.qualcomm.robotcore.hardware.HardwareDevice.Manufacturer;
import org.junit.jupiter.api.Test;

class DebouncedSensorTest {
    private static final class FakeDigitalChannel implements DigitalChannel {
        private boolean state;
        private Mode mode = Mode.INPUT;

        FakeDigitalChannel(boolean state) {
            this.state = state;
        }

        @Override
        public Manufacturer getManufacturer() {
            return Manufacturer.Unknown;
        }

        @Override
        public String getDeviceName() {
            return "fake";
        }

        @Override
        public String getConnectionInfo() {
            return "fake";
        }

        @Override
        public int getVersion() {
            return 1;
        }

        @Override
        public void resetDeviceConfigurationForOpMode() {}

        @Override
        public void close() {}

        @Override
        public Mode getMode() {
            return mode;
        }

        @Override
        public void setMode(Mode mode) {
            this.mode = mode;
        }

        @Override
        public boolean getState() {
            return state;
        }

        @Override
        public void setState(boolean state) {
            this.state = state;
        }

        @Deprecated
        @Override
        public void setMode(DigitalChannelController.Mode mode) {}
    }

    @Test
    void startsNotOccupiedAndConfiguresInputMode() {
        FakeDigitalChannel channel = new FakeDigitalChannel(false);
        DebouncedSensor sensor = new DebouncedSensor(channel, 10, 0);

        assertFalse(sensor.isOccupied());
        assertEquals(0, sensor.get());
        assertEquals(DigitalChannel.Mode.INPUT, channel.getMode());
    }

    @Test
    void activationRequiresFullDebounceWindow() {
        FakeDigitalChannel channel = new FakeDigitalChannel(true);
        DebouncedSensor sensor = new DebouncedSensor(channel, 10, 0);

        assertFalse(sensor.update(100));
        assertFalse(sensor.update(105));
        assertFalse(sensor.update(109));
        assertTrue(sensor.update(110));
        assertTrue(sensor.isOccupied());
        assertEquals(1, sensor.get());
    }

    @Test
    void releaseIsAlsoDebounced() {
        FakeDigitalChannel channel = new FakeDigitalChannel(true);
        DebouncedSensor sensor = new DebouncedSensor(channel, 10, 0);
        sensor.update(100);
        sensor.update(110);
        assertTrue(sensor.isOccupied());

        channel.setState(false);

        assertFalse(sensor.update(200));
        assertFalse(sensor.update(209));
        assertTrue(sensor.update(210));
        assertFalse(sensor.isOccupied());
        assertEquals(0, sensor.get());
    }

    @Test
    void pollIntervalSuppressesReadsBetweenPolls() {
        FakeDigitalChannel channel = new FakeDigitalChannel(true);
        DebouncedSensor sensor = new DebouncedSensor(channel, 10, 50);

        assertFalse(sensor.update(100));
        assertFalse(sensor.update(120));
        assertFalse(sensor.update(149));
        assertTrue(sensor.update(150));
    }

    @Test
    void pendingActivationIsCancelledWhenSignalReturns() {
        FakeDigitalChannel channel = new FakeDigitalChannel(true);
        DebouncedSensor sensor = new DebouncedSensor(channel, 10, 0);

        assertFalse(sensor.update(100));
        channel.setState(false);
        assertFalse(sensor.update(105));

        channel.setState(true);
        assertFalse(sensor.update(106));
        assertFalse(sensor.update(111));
        assertTrue(sensor.update(116));
    }

    @Test
    void activeLowInvertsSensedState() {
        FakeDigitalChannel channel = new FakeDigitalChannel(false);
        DebouncedSensor sensor = new DebouncedSensor(channel, 10, 0, false);

        assertFalse(sensor.update(100));
        assertTrue(sensor.update(110));
        assertTrue(sensor.isOccupied());
    }

    @Test
    void steadyStateDoesNotReportMoreChanges() {
        FakeDigitalChannel channel = new FakeDigitalChannel(true);
        DebouncedSensor sensor = new DebouncedSensor(channel, 10, 0);
        sensor.update(100);
        assertTrue(sensor.update(110));

        assertFalse(sensor.update(200));
        assertFalse(sensor.update(300));
        assertTrue(sensor.isOccupied());
    }
}
