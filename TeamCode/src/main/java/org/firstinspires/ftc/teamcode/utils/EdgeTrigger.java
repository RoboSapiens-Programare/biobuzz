package org.firstinspires.ftc.teamcode.utils;

/** Fires callbacks on boolean signal transitions. */
public final class EdgeTrigger {
    private boolean last;
    private Runnable onRise = () -> {};
    private Runnable onDrop = () -> {};

    public EdgeTrigger onRise(Runnable action) {
        this.onRise = action;
        return this;
    }

    public EdgeTrigger onDrop(Runnable action) {
        this.onDrop = action;
        return this;
    }

    /** Samples the signal and fires the matching callback once per transition. */
    public EdgeTrigger update(boolean now) {
        if (now && !last) {
            onRise.run();
        } else if (!now && last) {
            onDrop.run();
        }
        last = now;
        return this;
    }

    /** Seeds the stored state without firing callbacks. */
    public EdgeTrigger reset(boolean value) {
        this.last = value;
        return this;
    }
}
