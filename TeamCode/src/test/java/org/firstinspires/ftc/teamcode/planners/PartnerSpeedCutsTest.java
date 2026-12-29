package org.firstinspires.ftc.teamcode.planners;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands;
import org.junit.Test;

/**
 * Partner speed cuts (2026-12-28, Shlok's picks): flower dwell
 * 1.2 s, garden return timeout 6 s, heading blend from t=0.5,
 * completion-threshold early end gated on distance too.
 */
public class PartnerSpeedCutsTest {

    @Test public void flowerJiggleReplacesStaticDwell() {
        // 2026-12-28 redesign: no 1.2 s static dwell; jiggle
        // +/-30 deg x3 right after driving in (FlowerMotionTest).
        assertEquals(3, Constants.Values.flowerJiggleCount);
    }

    @Test public void gardenReturnTimeoutIs6s() {
        assertEquals(6000.0, Constants.Tree.Shoot.GARDEN_RETURN_TIMEOUT_MS, 0.0);
        // Preload approach / recovery keep the longer bound.
        assertEquals(10000.0, Constants.Tree.Shoot.SHOOT_APPROACH_TIMEOUT_MS, 0.0);
    }

    @Test public void visionWaitIsZeroImmediateSwitch() {
        assertEquals(0.0, Constants.Tree.Shoot.VISION_WAIT_MS, 0.0);
    }

    @Test public void headingBlendWindowStartsAtHalf() {
        assertEquals(0.5, Constants.Values.headingBlendStartTValue, 0.0);
        assertEquals(0.95, Constants.Values.headingBlendEndTValue, 0.0);
    }

    @Test public void blendedHeadingAtEndpointsAndMidpoint() {
        assertEquals(0.0, CommonKt.blendedHeadingAt(0, Math.PI / 2, 0), 1e-9);
        assertEquals(Math.PI / 2, CommonKt.blendedHeadingAt(0, Math.PI / 2, 1), 1e-9);
        assertEquals(Math.PI / 4, CommonKt.blendedHeadingAt(0, Math.PI / 2, 0.5), 1e-9);
        // Clamped outside [0, 1].
        assertEquals(0.0, CommonKt.blendedHeadingAt(0, Math.PI / 2, -1), 1e-9);
        assertEquals(Math.PI / 2, CommonKt.blendedHeadingAt(0, Math.PI / 2, 2), 1e-9);
    }

    @Test public void blendedHeadingTakesShortestArc() {
        // 170 deg -> -170 deg blends through 180, not back through 0.
        double mid = CommonKt.blendedHeadingAt(
                Math.toRadians(170), Math.toRadians(-170), 0.5);
        assertEquals(Math.PI, Math.abs(mid), 1e-9);
        // North flower return: 90 -> -90 is a 180 blend either way;
        // magnitude at midpoint is 0 or 180, never a partial shortcut.
        double northMid = CommonKt.blendedHeadingAt(Math.PI / 2, -Math.PI / 2, 0.5);
        assertTrue(Math.abs(Math.abs(northMid) - Math.PI) < 1e-9
                || Math.abs(northMid) < 1e-9);
    }

    @Test public void deployerLoweredBeforeTurnRaisedAfterReturn() {
        // 2026-12-28 redesign, Shlok: lower with no pause
        // (travel overlaps turn + drive-in), raise back at the
        // shoot pose after heading finish. Sequence
        // order is in the leg builders; here pin the servo travel
        // allowance and contact-zone leaves it must respect.
        assertEquals(500, Constants.Values.flowerDeployerServoTravelMs);
        assertEquals(0.85, Constants.Values.flowerContactStartTValue, 0.0);
        assertEquals(0.15, Constants.Values.flowerContactEndReturnTValue, 0.0);
        // Partner sweep timing unchanged by the flower sequence.
        assertEquals(0.1, Constants.Values.partnerSweepDeployTValue, 0.0);
        assertEquals(0.5, Constants.Values.partnerSweepStowTValue, 0.0);
    }

    @Test public void flowerHeadingGateToleranceIsAbout10Deg() {
        assertEquals(10.0, Math.toDegrees(
                Constants.Values.flowerHeadingGateToleranceRad), 0.1);
        assertTrue(DrivetrainCommands.headingGateReady(0.1, 0.1746));
        assertFalse(DrivetrainCommands.headingGateReady(1.0, 0.1746));
        // Wrap-safe: 350 deg error is -10 deg.
        assertTrue(DrivetrainCommands.headingGateReady(
                Math.toRadians(350), 0.1746));
        assertFalse(DrivetrainCommands.headingGateReady(Double.NaN, 0.1746));
    }

    @Test public void earlyEndNeedsCompletionAndDistance() {
        double c = Constants.Values.followEarlyEndCompletion;
        double d = Constants.Values.followEarlyEndDistanceIn;
        assertEquals(0.95, c, 0.0);
        assertTrue(DrivetrainCommands.earlyEndReady(0.95, 6.0, c, d));
        assertTrue(DrivetrainCommands.earlyEndReady(1.0, 0.0, c, d));
        assertFalse("completion alone never early-ends",
                DrivetrainCommands.earlyEndReady(0.99, 20.0, c, d));
        assertFalse("distance alone never early-ends",
                DrivetrainCommands.earlyEndReady(0.5, 1.0, c, d));
        assertFalse(DrivetrainCommands.earlyEndReady(Double.NaN, 1.0, c, d));
        assertFalse(DrivetrainCommands.earlyEndReady(0.99, Double.NaN, c, d));
    }
}
