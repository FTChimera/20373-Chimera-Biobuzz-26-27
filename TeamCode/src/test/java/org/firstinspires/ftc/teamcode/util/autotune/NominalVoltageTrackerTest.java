package org.firstinspires.ftc.teamcode.util.autotune;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class NominalVoltageTrackerTest {
    @Test
    public void averageIsNominalAndSagStaysVisible() {
        NominalVoltageTracker t = new NominalVoltageTracker();
        assertTrue(t.sample(13.8));
        assertTrue(t.sample(13.2));
        assertTrue(t.sample(12.6));
        assertEquals(3, t.count());
        assertEquals(13.2, t.average(), 1e-9);
        assertEquals(13.2, t.nominalVolts(), 1e-9);
        assertFalse(t.usedFallback());
        assertEquals(13.8, t.firstVolts(), 0.0);
        assertEquals(12.6, t.lastVolts(), 0.0);
        assertEquals(12.6, t.minVolts(), 0.0);
        assertEquals(13.8, t.maxVolts(), 0.0);
        assertTrue(t.summary().contains("nominal=13.200V"));
        assertTrue(t.summary().contains("start=13.80"));
        assertTrue(t.summary().contains("min=12.60"));
    }

    @Test
    public void invalidReadingsIgnoredIncludingSimInfinity() {
        NominalVoltageTracker t = new NominalVoltageTracker();
        assertFalse(t.sample(Double.POSITIVE_INFINITY));
        assertFalse(t.sample(Double.NaN));
        assertFalse(t.sample(0.0));
        assertFalse(t.sample(-12.0));
        assertFalse(t.sample(120.0));
        assertEquals(0, t.count());
        assertTrue(t.sample(12.5));
        assertFalse(t.sample(Double.POSITIVE_INFINITY));
        assertEquals(12.5, t.nominalVolts(), 0.0);
    }

    @Test
    public void noValidSamplesFallsBackLoudly() {
        NominalVoltageTracker t = new NominalVoltageTracker();
        assertTrue(Double.isNaN(t.average()));
        assertTrue(t.usedFallback());
        assertEquals(NominalVoltageTracker.FALLBACK_VOLTS, t.nominalVolts(), 0.0);
        assertTrue(t.summary().contains("FALLBACK"));
    }

    @Test
    public void runningAverageTracksSamplesSoFar() {
        // Phases that need a nominal mid-run use the average so far;
        // the final average is what gets pasted.
        NominalVoltageTracker t = new NominalVoltageTracker();
        assertEquals(NominalVoltageTracker.FALLBACK_VOLTS, t.nominalVolts(), 0.0);
        t.sample(14.0);
        assertEquals(14.0, t.nominalVolts(), 0.0);
        t.sample(12.0);
        assertEquals(13.0, t.nominalVolts(), 0.0);
    }
}
