package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * FrameFreshness for the ArduCam tag stream: stamped only when a frame
 * actually finished processing (freshDetections non-null), never on a bare
 * poll. Tag-bearing frames use the SDK capture stamp when it is plausible
 * against delivery time and fall back to delivery time when it is not
 * (wrong clock domain); empty frames, which carry no capture stamp, take
 * the same delivery fallback.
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
        assertEquals(Vision.FrameFreshness.StampSource.NONE, frame.stampSource());
        assertTrue(Double.isNaN(frame.captureAgeMsAtDelivery()));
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

    @Test
    public void saneCaptureStampIsUsedNotDeliveryTime() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        long capture = NOW - 120_000_000L;
        frame.observeFrame(capture, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.CAPTURE, frame.stampSource());
        assertEquals(120.0, frame.captureAgeMsAtDelivery(), EPS);
        // Age runs from capture: fresh for 180 ms more, not 300.
        assertTrue(frame.isFresh(NOW + 180_000_000L, MAX_AGE_MS));
        assertFalse(frame.isFresh(NOW + 181_000_000L, MAX_AGE_MS));
        assertEquals(120.0, frame.estimatedAgeMs(NOW), EPS);
        // The post-arrival gate also sees capture, not delivery.
        assertTrue(frame.isFreshAfter(NOW, MAX_AGE_MS, capture - 1));
        assertFalse(frame.isFreshAfter(NOW, MAX_AGE_MS, capture + 1));
    }

    @Test
    public void plausibleButOldCaptureIsStaleNotResurrected() {
        // 1 s old is inside the 2 s plausibility bound, so the capture
        // stamp stands and the 300 ms gate rejects it. Only an absurd age
        // (wrong clock domain) falls back to delivery.
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observeFrame(NOW - 1_000_000_000L, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.CAPTURE, frame.stampSource());
        assertFalse(frame.isFresh(NOW, MAX_AGE_MS));
    }

    @Test
    public void cameraClockCaptureStampFallsBackToDelivery() {
        // Tiny camera-clock value against a nanoTime-domain delivery
        // (100 s of uptime): age is ~100 s, far outside the bound.
        long delivery = 100_000_000_000L;
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observeFrame(5_000_000L, delivery);
        assertEquals(Vision.FrameFreshness.StampSource.DELIVERY_FALLBACK,
                frame.stampSource());
        assertTrue(frame.captureAgeMsAtDelivery() > 2_000.0);
        assertTrue(frame.isFresh(delivery, MAX_AGE_MS));
        assertTrue(frame.isFresh(delivery + 300_000_000L, MAX_AGE_MS));
        assertFalse(frame.isFresh(delivery + 301_000_000L, MAX_AGE_MS));
    }

    @Test
    public void epochLikeAndFarFutureCaptureStampsFallBackToDelivery() {
        // Epoch nanos (~2023) and an hour in the future are both absurd
        // ages in the nanoTime domain; neither may pin tag-seen false.
        for (long capture : new long[]{1_700_000_000_000_000_000L,
                NOW + 3_600_000_000_000L, NOW - 3_600_000_000_000L}) {
            Vision.FrameFreshness frame = new Vision.FrameFreshness();
            frame.observeFrame(capture, NOW);
            assertEquals(Vision.FrameFreshness.StampSource.DELIVERY_FALLBACK,
                    frame.stampSource());
            assertTrue(Math.abs(frame.captureAgeMsAtDelivery()) > 2_000.0);
            assertTrue(frame.isFresh(NOW, MAX_AGE_MS));
        }
    }

    @Test
    public void plausibilityBoundsAreInclusive() {
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observeFrame(NOW - 2_000_000_000L, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.CAPTURE, frame.stampSource());
        frame.observeFrame(NOW - 2_001_000_000L, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.DELIVERY_FALLBACK,
                frame.stampSource());
        frame.observeFrame(NOW + 500_000_000L, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.CAPTURE, frame.stampSource());
        frame.observeFrame(NOW + 501_000_000L, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.DELIVERY_FALLBACK,
                frame.stampSource());
    }

    @Test
    public void plausibleFutureCaptureIsClampedToDelivery() {
        // A capture stamp up to 0.5 s ahead of delivery is plausible
        // (small SDK conversion offset) but must not stamp the frame in
        // the future: streaming frames would otherwise never read fresh.
        Vision.FrameFreshness frame = new Vision.FrameFreshness();
        frame.observeFrame(NOW + 400_000_000L, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.CAPTURE, frame.stampSource());
        assertEquals(-400.0, frame.captureAgeMsAtDelivery(), EPS);
        assertTrue(frame.isFresh(NOW, MAX_AGE_MS));
        assertEquals(0.0, frame.estimatedAgeMs(NOW), EPS);
        assertTrue(frame.isFreshAfter(NOW, MAX_AGE_MS, NOW - 1));
        assertFalse(frame.isFreshAfter(NOW, MAX_AGE_MS, NOW));
    }

    @Test
    public void emptyFrameTakesTheSameDeliveryFallback() {
        // No detection, so no capture stamp to validate: the empty frame
        // stamps exactly like an implausible-capture frame delivered at
        // the same time, apart from having no raw capture age to report.
        Vision.FrameFreshness empty = new Vision.FrameFreshness();
        empty.observeDeliveredFrame(NOW);
        Vision.FrameFreshness implausible = new Vision.FrameFreshness();
        implausible.observeFrame(NOW + 3_600_000_000_000L, NOW);
        assertEquals(Vision.FrameFreshness.StampSource.DELIVERY_FALLBACK,
                empty.stampSource());
        assertEquals(implausible.stampSource(), empty.stampSource());
        assertTrue(Double.isNaN(empty.captureAgeMsAtDelivery()));
        assertTrue(empty.isFresh(NOW, MAX_AGE_MS));
        assertTrue(empty.isFresh(NOW + 300_000_000L, MAX_AGE_MS));
        assertFalse(empty.isFresh(NOW + 301_000_000L, MAX_AGE_MS));
    }
}
