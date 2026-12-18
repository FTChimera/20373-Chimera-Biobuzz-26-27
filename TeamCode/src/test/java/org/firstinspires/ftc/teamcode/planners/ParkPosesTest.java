package org.firstinspires.ftc.teamcode.planners;

import static org.junit.Assert.assertEquals;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;

import org.junit.Test;

/** ParkUpper/ParkLower red values and blue mirrors (verified on robot by Shlok, 2026-12-18). */
public class ParkPosesTest {
    private static final double EPS = 1e-9;

    @Test
    public void redUpperIsClearlyOnTheUpperSide() {
        // Zone x 0..12, y 96..120; 17x17 body at centre (10, 111.5)
        // spans x 1.5..18.5, y 103..120: 1.5 in off the west wall,
        // north edge flush with the zone top (the 17 in body cannot
        // fit the zone's 12 in width, so full containment is impossible).
        assertPose(10.0, 111.5, 0.0,
                Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED));
    }

    @Test
    public void redLowerIsClearlyOnTheLowerSide() {
        // Body at centre (10, 90.5) spans x 1.5..18.5, y 82..99:
        // north edge 3 in inside the zone bottom (y 96), clearly on
        // the lower side, 21 in below Upper.
        assertPose(10.0, 90.5, 0.0,
                Constants.ParkPoses.poseFor(ParkPosition.LOWER, AllianceColor.RED));
    }

    @Test
    public void bluePosesArePointMirrorsWithFlippedHeading() {
        assertPose(131.5, 30.0, Math.PI,
                Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.BLUE));
        assertPose(131.5, 51.0, Math.PI,
                Constants.ParkPoses.poseFor(ParkPosition.LOWER, AllianceColor.BLUE));
    }

    private static void assertPose(double x, double y, double headingRad, Pose actual) {
        assertEquals(x, actual.x(), EPS);
        assertEquals(y, actual.y(), EPS);
        assertEquals(headingRad, actual.heading(), EPS);
    }
}
