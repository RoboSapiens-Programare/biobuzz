package org.firstinspires.ftc.teamcode.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

class EdgeTriggerTest {
    @Test
    void riseFiresOncePerTransition() {
        AtomicInteger count = new AtomicInteger();
        EdgeTrigger trigger = new EdgeTrigger().onRise(count::incrementAndGet);

        trigger.update(false);
        assertEquals(0, count.get());

        trigger.update(true);
        trigger.update(true);
        assertEquals(1, count.get());

        trigger.update(false);
        assertEquals(1, count.get());

        trigger.update(true);
        assertEquals(2, count.get());
    }

    @Test
    void dropFiresOncePerTransition() {
        AtomicInteger count = new AtomicInteger();
        EdgeTrigger trigger = new EdgeTrigger().onDrop(count::incrementAndGet).reset(true);

        trigger.update(true);
        assertEquals(0, count.get());

        trigger.update(false);
        trigger.update(false);
        assertEquals(1, count.get());

        trigger.update(true);
        assertEquals(1, count.get());

        trigger.update(false);
        assertEquals(2, count.get());
    }

    @Test
    void noCallbackOnUnchangedValue() {
        AtomicInteger rises = new AtomicInteger();
        AtomicInteger drops = new AtomicInteger();
        EdgeTrigger trigger = new EdgeTrigger().onRise(rises::incrementAndGet).onDrop(drops::incrementAndGet);

        for (int i = 0; i < 5; i++) {
            trigger.update(false);
        }

        assertEquals(0, rises.get());
        assertEquals(0, drops.get());
    }

    @Test
    void resetSeedsStateWithoutFiring() {
        AtomicInteger rises = new AtomicInteger();
        AtomicInteger drops = new AtomicInteger();
        EdgeTrigger trigger = new EdgeTrigger()
                .onRise(rises::incrementAndGet)
                .onDrop(drops::incrementAndGet)
                .reset(true);

        trigger.update(true);

        assertEquals(0, rises.get());
        assertEquals(0, drops.get());
    }
}
