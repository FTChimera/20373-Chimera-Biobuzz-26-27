package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * FrameFreshness for the ArduCam tag stream: stamped only when a frame
 * actually finished processing (freshDetections non-null), never on a bare
 * poll, so there is no pipeline check and no latency bookkeeping — only
 * the frame-processed time.
 */
public class VisionFreshnessTest {
    private static final long NOW = 1_000_000_000L;
    private static final double MAX_AGE_MS = 300;
    private static final double EPS = 1e-9;

    @Test
    public void rejectsUnobservedAndInvalidated() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        assertFalse(frame.isFresh(NOW, MAX_AGE_MS));
        assertFalse(frame.isFreshAfter(NOW, MAX_AGE_MS, NOW - 10_000_000));
        assertEquals(-1.0, frame.estimatedAgeMs(NOW), EPS);
        frame.observe(NOW);
        assertTrue(frame.isFresh(NOW, MAX_AGE_MS));
        frame.invalidate();
        assertFalse(frame.isFresh(NOW, MAX_AGE_MS));
        assertFalse(frame.isFreshAfter(NOW, MAX_AGE_MS, NOW - 10_000_000));
    }

    @Test
    public void freshWithinWindowStaleAfter() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observe(NOW);
        assertTrue(frame.isFresh(NOW + 299_000_000L, MAX_AGE_MS));
        assertTrue(frame.isFresh(NOW + 300_000_000L, MAX_AGE_MS));
        assertFalse(frame.isFresh(NOW + 301_000_000L, MAX_AGE_MS));
        assertEquals(150.0, frame.estimatedAgeMs(NOW + 150_000_000L), EPS);
    }

    @Test
    public void observationMustBeStrictlyAfterBoundary() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observe(NOW);
        assertTrue(frame.isFreshAfter(NOW, MAX_AGE_MS, NOW - 1));
        assertFalse(frame.isFreshAfter(NOW, MAX_AGE_MS, NOW));
        assertFalse(frame.isFreshAfter(NOW, MAX_AGE_MS, NOW + 1));
    }

    @Test
    public void negativeElapsedNeverCountsAsFresh() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observe(NOW);
        assertFalse(frame.isFresh(NOW - 1, MAX_AGE_MS));
    }

    @Test
    public void rejectsInvalidFreshnessLimits() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observe(NOW);
        for (double maxAge : new double[]{Double.NaN, Double.POSITIVE_INFINITY,
                Double.NEGATIVE_INFINITY, -1}) {
            assertFalse(frame.isFresh(NOW, maxAge));
        }
    }

    @Test
    public void ageWorksAcrossNanoTimeWraparound() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observe(Long.MAX_VALUE - 500_000);
        // 1 ms later, across the wrap: still fresh.
        assertTrue(frame.isFresh(Long.MIN_VALUE + 500_000, MAX_AGE_MS));
        assertTrue(frame.isFreshAfter(Long.MIN_VALUE + 500_000, MAX_AGE_MS,
                Long.MAX_VALUE - 600_000));
        assertFalse(frame.isFreshAfter(Long.MIN_VALUE + 500_000, MAX_AGE_MS,
                Long.MAX_VALUE));
        // 301 ms later across the wrap: stale.
        assertFalse(frame.isFresh(Long.MIN_VALUE + 301_000_000, MAX_AGE_MS));
    }
}
