package org.firstinspires.ftc.teamcode.util.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * IntakeBallPath port (old branch v1): gates, area fallback, lateral
 * sign, calibration lock and conservative gates. Legacy multi-ball tests
 * explicitly configure scale 18 (area 36% = 30 in) and their wider limits.
 */
public class IntakeBallPathTest {
    private static final Pose ORIGIN = new Pose(70.75, 70.75, 0.0);

    private static BallDetection pollen(double conf, double area, double tx) {
        return new BallDetection(conf, area, tx, 0.0, "yellow_pollen");
    }

    private static IntakeBallPath.Config legacyCalibratedConfig() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.distanceCalibrated = true;
        config.areaDistanceScale = 18.0;
        config.minConfidence = 0.35;
        config.minTargetArea = 0.15;
        config.minForwardDistanceInches = 1.0;
        config.maxForwardDistanceInches = 48.0;
        config.maxLateralOffsetInches = 10.0;
        config.numBalls = 4;
        return config;
    }

    @Test
    public void rejectsEmptyAndGatedDetections() {
        IntakeBallPath.Config config = legacyCalibratedConfig();
        assertNull(IntakeBallPath.generate(ORIGIN, Collections.emptyList(), config));
        assertNull(IntakeBallPath.generate(ORIGIN, null, config));
        // Below min area gate.
        assertNull(IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(90, 2.0, 0.0)), config));
        // Below min confidence.
        assertNull(IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(20, 36.0, 0.0)), config));
    }

    @Test
    public void areaFallbackDistanceAndLateralSign() {
        IntakeBallPath.Config config = legacyCalibratedConfig();
        // Ball right (tx>0): end pose must be to robot's right.
        // Heading 0 = +x forward, right = -y.
        IntakeBallPath.Result right = IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(90, 36.0, 10.0)), config);
        assertNotNull(right);
        assertEquals(1, right.ballPoses.size());
        assertEquals(70.75 + 30.0, right.endPose.x(), 1e-6);
        assertTrue("ball right should land at y < robot y", right.endPose.y() < 70.75);
        assertEquals(70.75 - 30.0 * Math.tan(Math.toRadians(10.0)),
                right.endPose.y(), 1e-6);

        IntakeBallPath.Result left = IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(90, 36.0, -10.0)), config);
        assertNotNull(left);
        assertTrue(left.endPose.y() > 70.75);
    }

    @Test
    public void sequenceGetsMostBallsInLine() {
        IntakeBallPath.Config config = legacyCalibratedConfig();
        List<BallDetection> detections = Arrays.asList(
                pollen(90, 36.0, 0.0),
                pollen(90, 25.0, 0.0),
                pollen(90, 20.25, 0.0));
        IntakeBallPath.Result result =
                IntakeBallPath.generate(ORIGIN, detections, config);
        assertNotNull(result);
        assertEquals(3, result.ballPoses.size());
        // Forward order, end at farthest ball (40 in).
        assertEquals(70.75 + 40.0, result.endPose.x(), 1e-6);
    }

    @Test
    public void duplicatesMerged() {
        IntakeBallPath.Config config = legacyCalibratedConfig();
        IntakeBallPath.Result result = IntakeBallPath.generate(ORIGIN,
                Arrays.asList(pollen(90, 36.0, 0.0), pollen(99, 36.0, 0.5)),
                config);
        assertNotNull(result);
        assertEquals(1, result.ballPoses.size());
    }

    @Test
    public void defaultsBlockPlanningUntilCalibrationIsConfirmed() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.areaDistanceScale = 4.0;
        IntakeBallPath.Diagnostics diagnostics = new IntakeBallPath.Diagnostics();
        assertNull(IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(90, 25, 0)), config, diagnostics));
        assertTrue(diagnostics.status.contains("Calibration required"));
        assertEquals(0, diagnostics.candidateCount);
    }

    @Test
    public void smallAreaCanPlanWithExplicitSyntheticCalibration() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.distanceCalibrated = true;
        double areaPercent = 0.02669452130794525;
        // Synthetic eight-inch fixture, not a calibration of the screenshot.
        config.areaDistanceScale = 8.0 * Math.sqrt(areaPercent / 100.0);
        BallDetection detection = new BallDetection(
                85.546875, areaPercent, 14.942802623431305, -15.471894453614524,
                "yellow_pollen");
        IntakeBallPath.Result result = IntakeBallPath.generate(
                ORIGIN, Collections.singletonList(detection), config);
        assertNotNull(result);
        assertEquals(ORIGIN.x() + 8, result.endPose.x(), 1e-6);
        assertEquals(ORIGIN.y() - 8 * Math.tan(Math.toRadians(detection.targetXDegrees)),
                result.endPose.y(), 1e-6);
    }

    @Test
    public void conservativeGatesReportConfidenceAreaForwardAndLateralRejections() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.distanceCalibrated = true;
        config.areaDistanceScale = 4.0;
        IntakeBallPath.Diagnostics diagnostics = new IntakeBallPath.Diagnostics();

        assertNull(IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(69, 25, 0)), config, diagnostics));
        assertTrue(diagnostics.status.startsWith("Confidence"));
        assertNull(IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(90, 0.005, 0)), config, diagnostics));
        assertTrue(diagnostics.status.startsWith("Area"));
        assertNull(IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(90, 100 * Math.pow(4.0 / 13.0, 2), 0)),
                config, diagnostics));
        assertTrue(diagnostics.status.startsWith("Forward"));
        assertNull(IntakeBallPath.generate(ORIGIN,
                Collections.singletonList(pollen(90, 25, 30)), config, diagnostics));
        assertTrue(diagnostics.status.startsWith("Lateral"));
    }

    @Test
    public void conservativeDefaultsPlanOnlyOneBall() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.distanceCalibrated = true;
        config.areaDistanceScale = 4.0;
        IntakeBallPath.Diagnostics diagnostics = new IntakeBallPath.Diagnostics();
        IntakeBallPath.Result result = IntakeBallPath.generate(ORIGIN, Arrays.asList(
                pollen(90, 25, 0), pollen(90, 100 * Math.pow(4.0 / 11.0, 2), 0)),
                config, diagnostics);
        assertNotNull(result);
        assertEquals(2, diagnostics.candidateCount);
        assertEquals(1, result.ballPoses.size());
    }

    @Test
    public void forwardLimitsAreInclusiveAndRejectDistancesJustOutside() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.distanceCalibrated = true;
        List<BallDetection> detections = Collections.singletonList(pollen(90, 25, 0));
        config.areaDistanceScale = 0.995;
        assertNull(IntakeBallPath.generate(ORIGIN, detections, config));
        config.areaDistanceScale = 1.0;
        assertNotNull(IntakeBallPath.generate(ORIGIN, detections, config));
        config.areaDistanceScale = 6.0;
        assertNotNull(IntakeBallPath.generate(ORIGIN, detections, config));
        config.areaDistanceScale = 6.005;
        assertNull(IntakeBallPath.generate(ORIGIN, detections, config));
    }

    @Test
    public void unmeasuredLensNeverUsesTyAndUnmeasuredScaleCannotMakeAPath() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.distanceCalibrated = true;
        assertTrue(Double.isNaN(IntakeBallPath.estimateForwardDistanceInches(30, 0.25, config)));
        assertNull(IntakeBallPath.generate(ORIGIN, Collections.singletonList(
                new BallDetection(90, 25, 0, 30, "yellow_pollen")), config));

        config.areaDistanceScale = 4.0;
        assertEquals(8, IntakeBallPath.estimateForwardDistanceInches(30, 0.25, config), 1e-6);

        config.areaDistanceScale = 0;
        config.lensHeightInches = Ball.POLLEN.getRadius() + 8;
        assertEquals(8, IntakeBallPath.estimateForwardDistanceInches(-45, 0.25, config), 1e-6);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanThresholdCannotBypassSafetyGates() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        config.distanceCalibrated = true;
        config.minConfidence = Double.NaN;
        IntakeBallPath.generate(ORIGIN, Collections.singletonList(pollen(90, 25, 0)), config);
    }
}
