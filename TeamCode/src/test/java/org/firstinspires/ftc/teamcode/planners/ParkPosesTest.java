package org.firstinspires.ftc.teamcode.planners;

import static org.junit.Assert.assertEquals;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;

import org.junit.Test;

/** ParkUpper/ParkLower red values and blue mirrors (Shlok, 2026-12-10). */
public class ParkPosesTest {
    private static final double EPS = 1e-9;

    @Test
    public void redUpperMaximizesLoadingZoneOverlap() {
        // Zone x 0..12, y 96..120; 17x17 body at centre (8.5, 111.5)
        // spans x 0..17, y 103..120: flush with the west wall and the
        // zone's north edge, the maximum overlap geometry allows (the
        // 17 in body cannot fit the zone's 12 in width).
        assertPose(8.5, 111.5, 0.0,
                Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED));
    }

    @Test
    public void redLowerIsJustSouthOfTheLoadingZone() {
        assertPose(9.0, 91.0, 0.0,
                Constants.ParkPoses.poseFor(ParkPosition.LOWER, AllianceColor.RED));
    }

    @Test
    public void bluePosesArePointMirrorsWithFlippedHeading() {
        assertPose(133.0, 30.0, Math.PI,
                Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.BLUE));
        assertPose(132.5, 50.5, Math.PI,
                Constants.ParkPoses.poseFor(ParkPosition.LOWER, AllianceColor.BLUE));
    }

    private static void assertPose(double x, double y, double headingRad, Pose actual) {
        assertEquals(x, actual.x(), EPS);
        assertEquals(y, actual.y(), EPS);
        assertEquals(headingRad, actual.heading(), EPS);
    }
}
