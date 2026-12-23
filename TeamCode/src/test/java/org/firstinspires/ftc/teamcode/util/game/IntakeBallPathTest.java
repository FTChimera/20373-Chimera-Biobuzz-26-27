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
 * sign, most-balls sequence. v1 constants: scale 18 (area 36% = 30 in),
 * min area 15%, min confidence 35%.
 */
public class IntakeBallPathTest {
    private static final Pose ORIGIN = new Pose(70.75, 70.75, 0.0);

    private static BallDetection pollen(double conf, double area, double tx) {
        return new BallDetection(conf, area, tx, 0.0, "yellow_pollen");
    }

    @Test
    public void rejectsEmptyAndGatedDetections() {
        IntakeBallPath.Config config = new IntakeBallPath.Config();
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
        IntakeBallPath.Config config = new IntakeBallPath.Config();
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
        IntakeBallPath.Config config = new IntakeBallPath.Config();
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
        IntakeBallPath.Config config = new IntakeBallPath.Config();
        IntakeBallPath.Result result = IntakeBallPath.generate(ORIGIN,
                Arrays.asList(pollen(90, 36.0, 0.0), pollen(99, 36.0, 0.5)),
                config);
        assertNotNull(result);
        assertEquals(1, result.ballPoses.size());
    }
}
