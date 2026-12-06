package org.firstinspires.ftc.teamcode.Prism;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import java.util.concurrent.TimeUnit;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.AnimationType;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.Blink;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.DroidScan;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.DroidScan.DroidScanStyle;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.PoliceLights;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.PoliceLights.PoliceLightsStyle;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.Pulse;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.Rainbow;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.RainbowSnakes;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.SineWave;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.SingleFill;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.SingleFill.SingleFillStyle;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.Solid;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations.Sparkle;
import org.junit.jupiter.api.Test;

class PrismAnimationsTest {
    @Test
    void animationTypeIndexesAreStable() {
        assertEquals(1, AnimationType.SOLID.AnimationTypeIndex);
        assertEquals(2, AnimationType.BLINK.AnimationTypeIndex);
        assertEquals(5, AnimationType.DROID_SCAN.AnimationTypeIndex);
        assertEquals(6, AnimationType.RAINBOW.AnimationTypeIndex);
        assertEquals(12, AnimationType.POLICE_LIGHTS.AnimationTypeIndex);
    }

    @Test
    void blinkDefaultsAndPeriodUnits() {
        Blink blink = new Blink();

        assertEquals(2000, blink.getPeriod());
        assertEquals(1000, blink.getPrimaryColorPeriod());
        assertSame(Color.BLUE, blink.getPrimaryColor());
        assertSame(Color.RED, blink.getSecondaryColor());

        blink.setPeriod(2, TimeUnit.SECONDS);
        blink.setPrimaryColorPeriod(3, TimeUnit.SECONDS);
        blink.setPrimaryColor(Color.GREEN);
        blink.setSecondaryColor(Color.WHITE);

        assertEquals(2000, blink.getPeriod());
        assertEquals(3000, blink.getPrimaryColorPeriod());
        assertSame(Color.GREEN, blink.getPrimaryColor());
        assertSame(Color.WHITE, blink.getSecondaryColor());
    }

    @Test
    void solidClampsBrightnessAndIndexes() {
        Solid solid = new Solid(Color.RED, 150, 300, 400);

        assertEquals(100, solid.getBrightness());
        assertEquals(255, solid.getStartIndex());
        assertEquals(255, solid.getStopIndex());
        assertSame(Color.RED, solid.getPrimaryColor());

        solid.setBrightness(50);
        solid.setStartIndex(10);
        solid.setStopIndex(20);

        assertEquals(50, solid.getBrightness());
        assertEquals(10, solid.getStartIndex());
        assertEquals(20, solid.getStopIndex());
    }

    @Test
    void droidScanDefaultsAndSetters() {
        DroidScan scan = new DroidScan();

        assertEquals(0.4f, scan.getSpeed(), 1e-6);
        assertEquals(3, scan.getEyeWidth());
        assertEquals(3, scan.getTrailWidth());
        assertEquals(DroidScanStyle.BOTH_TAIL, scan.getDroidScanStyle());
        assertSame(Color.RED, scan.getPrimaryColor());
        assertSame(Color.TRANSPARENT, scan.getSecondaryColor());

        scan.setSpeed(0.8f);
        scan.setEyeWidth(5);
        scan.setTrailWidth(7);
        scan.setDroidScanStyle(DroidScanStyle.FRONT_TAIL);

        assertEquals(0.8f, scan.getSpeed(), 1e-6);
        assertEquals(5, scan.getEyeWidth());
        assertEquals(7, scan.getTrailWidth());
        assertEquals(DroidScanStyle.FRONT_TAIL, scan.getDroidScanStyle());
    }

    @Test
    void rainbowConstructorChainSetsAllFields() {
        Rainbow rainbow = new Rainbow(10f, 200f, 0.25f, Direction.Backward, 8);

        assertEquals(10f, rainbow.getStartHue(), 1e-6);
        assertEquals(200f, rainbow.getStopHue(), 1e-6);
        assertEquals(0.25f, rainbow.getSpeed(), 1e-6);
        assertEquals(Direction.Backward, rainbow.getDirection());
        assertEquals(8, rainbow.getRepeatAfter());
    }

    @Test
    void rainbowSnakesConstructorChainSetsAllFields() {
        RainbowSnakes snakes = new RainbowSnakes(5f, 300f, 4, 6, 3, 12, Color.BLUE, 0.3f, Direction.Forward);

        assertEquals(5f, snakes.getStartHue(), 1e-6);
        assertEquals(300f, snakes.getStopHue(), 1e-6);
        assertEquals(4, snakes.getNumberOfSnakes());
        assertEquals(6, snakes.getSnakeLength());
        assertEquals(3, snakes.getSpacingBetween());
        assertEquals(12, snakes.getRepeatAfter());
        assertSame(Color.BLUE, snakes.getBackgroundColor());
        assertEquals(0.3f, snakes.getSpeed(), 1e-6);
        assertEquals(Direction.Forward, snakes.getDirection());
    }

    @Test
    void sineWaveDefaultsAndSetters() {
        SineWave wave = new SineWave();

        assertEquals(1000, wave.getPeriod());
        assertEquals(0.5f, wave.getSpeed(), 1e-6);
        assertEquals(0.5f, wave.getOffset(), 1e-6);
        assertEquals(Direction.Forward, wave.getDirection());
        assertSame(Color.RED, wave.getPrimaryColor());
        assertSame(Color.BLUE, wave.getSecondaryColor());

        wave.setPeriod(3, TimeUnit.SECONDS);
        wave.setSpeed(0.75f);
        wave.setOffset(0.25f);
        wave.setDirection(Direction.Backward);
        wave.setPrimaryColor(Color.GREEN);

        assertEquals(3000, wave.getPeriod());
        assertEquals(0.75f, wave.getSpeed(), 1e-6);
        assertEquals(0.25f, wave.getOffset(), 1e-6);
        assertEquals(Direction.Backward, wave.getDirection());
        assertSame(Color.GREEN, wave.getPrimaryColor());
    }

    @Test
    void singleFillStoresColorsAndStyle() {
        SingleFill fill = new SingleFill(Color.RED, Color.BLUE);

        assertEquals(2, fill.getColors().length);
        assertSame(Color.RED, fill.getColors()[0]);
        assertSame(Color.BLUE, fill.getColors()[1]);
        assertEquals(750, fill.getPeriod());
        assertEquals(3, fill.getPixelLength());
        assertEquals(Direction.Backward, fill.getDirection());
        assertEquals(SingleFillStyle.FillIn, fill.getStyle());

        fill.setPixelLength(5);
        fill.setStyle(SingleFillStyle.FillOut);
        fill.setDirection(Direction.Forward);

        assertEquals(5, fill.getPixelLength());
        assertEquals(SingleFillStyle.FillOut, fill.getStyle());
        assertEquals(Direction.Forward, fill.getDirection());
    }

    @Test
    void sparkleDefaultsAndSetters() {
        Sparkle sparkle = new Sparkle();

        assertEquals(16, sparkle.getSparkleProbability());
        assertEquals(100, sparkle.getPeriod());
        assertSame(Color.WHITE, sparkle.getPrimaryColor());
        assertSame(Color.TRANSPARENT, sparkle.getSecondaryColor());

        sparkle.setSparkleProbability(8);
        sparkle.setPeriod(250);
        sparkle.setPrimaryColor(Color.GREEN);

        assertEquals(8, sparkle.getSparkleProbability());
        assertEquals(250, sparkle.getPeriod());
        assertSame(Color.GREEN, sparkle.getPrimaryColor());
    }

    @Test
    void pulseDefaultsAndPeriodUnits() {
        Pulse pulse = new Pulse();

        assertEquals(1000, pulse.getPeriod());
        assertSame(Color.GREEN, pulse.getPrimaryColor());
        assertSame(Color.RED, pulse.getSecondaryColor());

        pulse.setPeriod(2, TimeUnit.SECONDS);
        pulse.setPrimaryColor(Color.BLUE);

        assertEquals(2000, pulse.getPeriod());
        assertSame(Color.BLUE, pulse.getPrimaryColor());
    }

    @Test
    void policeLightsDefaultsAndSetters() {
        PoliceLights lights = new PoliceLights();

        assertEquals(PoliceLightsStyle.Style1, lights.getPoliceLightsStyle());
        assertSame(Color.RED, lights.getPrimaryColor());
        assertSame(Color.WHITE, lights.getSecondaryColor());
        assertSame(Color.BLUE, lights.getTertiaryColor());

        lights.setPoliceLightsStyle(PoliceLightsStyle.Style3);
        lights.setPrimaryColor(Color.GREEN);
        lights.setSecondaryColor(Color.YELLOW);

        assertEquals(PoliceLightsStyle.Style3, lights.getPoliceLightsStyle());
        assertSame(Color.GREEN, lights.getPrimaryColor());
        assertSame(Color.YELLOW, lights.getSecondaryColor());
    }
}
