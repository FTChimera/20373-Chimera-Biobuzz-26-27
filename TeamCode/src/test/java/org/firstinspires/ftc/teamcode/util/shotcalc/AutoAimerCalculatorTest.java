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
        // Gain is 1.0 (TURNING_POWER_GAIN, raised from 0.5 on 2026-12-14),
        // so power is the full -10 deg error in radians.
        assertEquals(-0.17453292519943295, calculator.calculateTurningPower(Math.toRadians(10.0)), EPSILON);
    }

    @Test
    public void updatePedroAppliesShootOnMoveHeadingOffset() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        calculator.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 30.0, 0.0),
                0.0, true);

        // Raw bearing to the goal is 0. Driving 30 in/s sideways (+y), the
        // ball inherits gain * velocity (gain INHERITANCE_GAIN 1.10, so
        // 33 in/s), and the coupled solve rotates the aim heading AGAINST
        // the drift: asin(-33 / L) with solved L = 94.15 in/s at 38.75 in,
        // -0.35811 rad. A + sign here aims with the drift and doubles
        // the miss. updatePedro wraps to [0, 2pi).
        assertEquals(2.0 * Math.PI - 0.3581082950184136,
                calculator.getTargetHeading(), 1e-6);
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

        // Same geometry, drift the other way: the offset mirrors sign.
        assertEquals(0.3581082950184136, calculator.getTargetHeading(), 1e-6);
    }

    @Test
    public void releaseDelayAimsFromReleasePoseCorrectedPoseStaysLoopDt() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        // Driving +y at 30 in/s, loop dt 0.01, release delay 0.5 s:
        // correctedPose (park/end-pose readers) moves only 0.3 in, while
        // the aim bearing comes from 15 in ahead — target heading must
        // differ from the no-delay aim.
        calculator.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 30.0, 0.0),
                0.01, 0.5, true);
        assertEquals(60.3, calculator.getCorrectedPose().y(), 1e-6);
        double withDelay = calculator.getTargetHeading();

        AutoAimerCalculator noDelay = new AutoAimerCalculator(AllianceColor.RED);
        noDelay.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 30.0, 0.0),
                0.01, 0.01, true);
        org.junit.Assert.assertTrue(Math.abs(withDelay - noDelay.getTargetHeading()) > 0.1);
    }

    @Test
    public void turningPowerLeadsWithAngularVelocity() {
        AutoAimerCalculator calculator = new AutoAimerCalculator(AllianceColor.RED);
        // SOTM on, stationary translation, release delay 0.15 s.
        calculator.updatePedro(
                new com.pedropathing.math.Pose(20.0, 60.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 0.0, 0.0),
                new com.pedropathing.math.Velocity(0.0, 0.0, 0.5),
                0.01, 0.15, true);
        // Target heading 0. Heading -0.075 rad rotating at +0.5 rad/s
        // arrives exactly on target at exit: predicted error 0, so no
        // turning power (feedforward default 0). Without the omega
        // lead this would command +0.075 of power and overshoot.
        assertEquals(0.0, calculator.calculateTurningPower(
                -0.075, calculator.getTargetHeading(), 0.5,
                calculator.getDesiredHeadingRate()), 1e-9);
        // Predicted heading at release matches the same arithmetic.
        assertEquals(0.0, calculator.predictedHeadingAtRelease(-0.075, 0.5), 1e-9);
    }
}
