package org.firstinspires.ftc.teamcode.Prism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import org.junit.jupiter.api.Test;

class ColorTest {
    @Test
    void channelsArePreservedAndClampedToByteRange() {
        Color color = new Color(10, 128, 300);

        assertEquals(10, color.red);
        assertEquals(128, color.green);
        assertEquals(255, color.blue);
    }

    @Test
    void toStringUsesCommaSeparatedChannelValues() {
        assertEquals("1, 2, 3", new Color(1, 2, 3).toString());
        assertEquals("255, 0, 128", new Color(255, 0, 128).toString());
    }

    @Test
    void paletteConstantsMatchTheirNames() {
        assertSame(Color.RED, Color.RED);
        assertEquals(255, Color.RED.red);
        assertEquals(0, Color.RED.green);
        assertEquals(0, Color.RED.blue);

        assertEquals(0, Color.GREEN.red);
        assertEquals(255, Color.GREEN.green);
        assertEquals(0, Color.GREEN.blue);

        assertEquals(255, Color.WHITE.red);
        assertEquals(255, Color.WHITE.green);
        assertEquals(255, Color.WHITE.blue);
    }
}
