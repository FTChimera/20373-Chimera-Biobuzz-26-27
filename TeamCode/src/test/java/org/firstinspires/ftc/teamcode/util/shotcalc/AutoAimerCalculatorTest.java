package org.firstinspires.ftc.teamcode.util.shotcalc;

import static org.junit.Assert.assertEquals;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;
import org.junit.Test;

public class AutoAimerCalculatorTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void correctedPoseFallsBackToProvidedPose() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        Pose fallback = new Pose(12.0, 34.0, Math.PI / 4.0);

        Pose corrected = calculator.getCorrectedPoseOrFallback(fallback);

        assertEquals(fallback.x(), corrected.x(), EPSILON);
        assertEquals(fallback.y(), corrected.y(), EPSILON);
        assertEquals(fallback.heading(), corrected.heading(), EPSILON);
    }

    @Test(expected = IllegalArgumentException.class)
    public void correctedPoseFallbackRejectsNull() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        calculator.getCorrectedPoseOrFallback(null);
    }

    @Test
    public void turningPowerIsNegativeWhenHeadingIsAboveTarget() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        calculator.updatePedro(
                new com.pedropathing.math.Pose(0.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 0.0, 0.0),
                0.0);

        // Target heading is 0 (goal straight ahead at (60, 60)). Heading
        // 10 deg above it must give a negative error and negative power;
        // Angle.normalize (unsigned) would read it as +350 deg and turn the
        // wrong way at full power.
        assertEquals(-0.08726646259971647, calculator.calculateTurningPower(Math.toRadians(10.0)), EPSILON);
    }

    @Test
    public void updatePedroAppliesShootOnMoveHeadingOffset() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        calculator.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 30.0, 0.0),
                0.0, true);

        // Raw bearing to the goal is 0. Driving 30 in/s sideways (+y), the
        // ball inherits that velocity, so the aim heading rotates AGAINST
        // the drift by atan2(-30, Vreq) with Vreq = 267.499 * cos(64.0 deg)
        // = 117.26 in/s: -0.25046 rad (-14.35 deg). A + sign here aims with
        // the drift and doubles the miss (see ProjectileShotCalc).
        // updatePedro wraps the heading with Angle.normalize to [0, 2pi),
        // so the equivalent value here is 2pi - 0.25046 = 6.03272 rad.
        assertEquals(6.032723722873551, calculator.getTargetHeading(), EPSILON);
    }

    @Test
    public void updatePedroFlagOffGivesRawBearing() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        calculator.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 30.0, 0.0),
                0.0);

        // Same geometry as updatePedroAppliesShootOnMoveHeadingOffset, but
        // with the SOTM flag off (the 3-arg overload defaults it off): no
        // heading offset, so the aim is the raw bearing to the goal (0).
        assertEquals(0.0, calculator.getTargetHeading(), EPSILON);
    }

    @Test
    public void updatePedroFlagOffIgnoresVelocityForPosePrediction() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        calculator.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 30.0, 0.0),
                1.0);

        // With the flag off the latency pose prediction is skipped too: the
        // corrected pose is the raw pose, so the bearing is still 0. (With
        // the flag on, the pose would predict forward to (20, 90), so the
        // bearing would no longer be 0.)
        assertEquals(0.0, calculator.getTargetHeading(), EPSILON);
    }

    @Test
    public void updatePedroHeadingOffsetMirrorsWithSidewaysDirection() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        calculator.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, -30.0, 0.0),
                0.0, true);

        // Same geometry, drift the other way: the offset mirrors to +14.35 deg.
        assertEquals(0.2504615843060355, calculator.getTargetHeading(), EPSILON);
    }
}
