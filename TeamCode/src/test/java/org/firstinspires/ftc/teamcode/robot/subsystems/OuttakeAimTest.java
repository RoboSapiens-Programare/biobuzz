package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import org.junit.jupiter.api.Test;

class OuttakeAimTest {
    private static final double DEG = Math.PI / 180.0;

    private static double aim(double targetDeg, double lastDeg) {
        return Outtake.selectAimAngle(targetDeg * DEG, lastDeg * DEG, 0.0);
    }

    @Test
    void zeroAimsAtCenter() {
        assertEquals(0.0, aim(0, 0), 1e-9);
    }

    @Test
    void initAimsAtCenterFromUnsetPosition() {
        // aimAt() recovers "last" from pivotPos; an unset pivotPos of 0 is the negative stop.
        double lastDeg = Math.toDegrees(-Outtake.PIVOT_RANGE / 2);
        assertEquals(0.0, aim(0, lastDeg), 1e-9);
    }

    @Test
    void forwardTargetsAreNotWrappedPastTheEndStop() {
        // 15 + 360 = 375 is outside +/-202.5, so the direct angle must win.
        assertEquals(15 * DEG, aim(15, 0), 1e-9);
        assertEquals(15 * DEG, aim(375, 0), 1e-9);
        assertEquals(-15 * DEG, aim(-15, 0), 1e-9);
    }

    @Test
    void rearTargetUsesOverlapWhenTurretIsOnThatSide() {
        // 170 and -190 are the same direction; -190 is already where the turret is.
        assertEquals(-190 * DEG, aim(170, -190), 1e-9);
        assertEquals(190 * DEG, aim(-170, 190), 1e-9);
    }

    @Test
    void rearTargetStaysDirectWhenOverlapIsFarther() {
        assertEquals(170 * DEG, aim(170, 0), 1e-9);
        assertEquals(-170 * DEG, aim(-170, 0), 1e-9);
    }

    @Test
    void outOfRangeTargetFoldsToReachableEquivalent() {
        assertEquals(-150 * DEG, aim(210, 0), 1e-9);
    }

    @Test
    void aimOffsetShiftsReachableRange() {
        double chosen = Outtake.selectAimAngle(195 * DEG, 0.0, 10 * DEG);
        assertEquals(-165 * DEG, chosen, 1e-9);
        assertNotEquals(195 * DEG, chosen, 1e-9);
    }
}
