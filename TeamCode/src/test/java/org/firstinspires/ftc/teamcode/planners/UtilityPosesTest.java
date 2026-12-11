package org.firstinspires.ftc.teamcode.planners;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.rmsftc.utils.AllianceColor;

import org.junit.Test;

public class UtilityPosesTest {
    @Test
    public void cornerRezeroesUseConfiguredRedPoses() {
        assertTrue(Constants.UtilityPoses.isCornerLoadingAreaConfigured());
        assertTrue(Constants.UtilityPoses.isCornerGardenAreaConfigured());
    }

    @Test
    public void partnerSweepRowGeometry() {
        // PathPoses are alliance-mutable statics; other tests may have
        // left them BLUE, so pin RED here (also their default).
        Constants.PathPoses.INSTANCE.init(AllianceColor.RED);
        // Row at y = 70.75, sweep west from x = 20 (2.8*4 + 8.8 buffer)
        // to a centre stop at x = 8.5 (half the 17.008 in robot length),
        // so the intake front edge reaches the wall at x = 0.
        assertEquals(70.75, Constants.PathPoses.partnerSweepStart.y(), 1e-9);
        assertEquals(70.75, Constants.PathPoses.partnerSweepEnd.y(), 1e-9);
        assertEquals(20.0, Constants.PathPoses.partnerSweepStart.x(), 1e-9);
        assertEquals(8.5, Constants.PathPoses.partnerSweepEnd.x(), 1e-9);
        assertEquals(180.0, Constants.PathPoses.partnerSweepStart.headingDegrees(), 1e-9);
        assertEquals(180.0, Constants.PathPoses.partnerSweepEnd.headingDegrees(), 1e-9);
        assertEquals(4 * Constants.Field.Balls.POLLEN + 8.8,
                Constants.PathPoses.partnerSweepStart.x(), 1e-9);
        // The whole sweep stays south of the red loading zone (y 96..120).
        assertTrue(Constants.PathPoses.partnerSweepStart.y() < 96.0);
        assertTrue(Constants.PathPoses.partnerSweepEnd.y() < 96.0);
    }
}
