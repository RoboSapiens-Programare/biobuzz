package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class Models {

    public static double velocityC0 = 2443.0059759;
    public static double velocityC1 = -24.0775104512;
    public static double velocityC2 = 0.355315809822;

    public static double hoodC0 = 0.237193693451;
    public static double hoodC1 = -0.0020008635394;

    public static double tofC0 = 0;
    public static double tofC1 = 0;
    public static double tofC2 = 0;

    public static double velocity(double dist) {
        return velocityC0 + dist * (velocityC1 + dist * velocityC2);
    }

    public static double hood(double dist) {
        double hood = hoodC0 + dist * hoodC1;
        return Math.max(0, Math.min(1, hood));
    }

    public static double tof(double dist) {
        return tofC0 + dist * (tofC1 + dist * tofC2);
    }
}
