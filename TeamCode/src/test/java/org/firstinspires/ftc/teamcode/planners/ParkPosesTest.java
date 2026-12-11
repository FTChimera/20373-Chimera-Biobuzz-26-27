package org.firstinspires.ftc.teamcode.planners;

import static org.junit.Assert.assertEquals;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;

import org.junit.Test;

/** ParkUpper/ParkLower red values and blue mirrors (Shlok, 2026-12-10). */
public class ParkPosesTest {
    private static final double EPS = 1e-9;

    @Test
    public void redUpperIsInsideTheLoadingZone() {
        assertPose(9.0, 115.0, 0.0,
                Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED));
    }

    @Test
    public void redLowerIsJustSouthOfTheLoadingZone() {
        assertPose(9.0, 91.0, 0.0,
                Constants.ParkPoses.poseFor(ParkPosition.LOWER, AllianceColor.RED));
    }

    @Test
    public void bluePosesArePointMirrorsWithFlippedHeading() {
        assertPose(132.5, 26.5, Math.PI,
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
