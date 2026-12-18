package org.firstinspires.ftc.teamcode.util.autotune;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Pure-JVM tests for {@link SvaFit} — the three-parameter least-squares
 * fit (y = kS*sgn(v) + kV*v + kA*a) behind the shooter PIDSVA tuner.
 * No hardware, no FTC SDK: samples are synthetic, generated from known
 * constants, so the fit must recover them.
 *
 * <p>The constants here are the main flywheel's tuned values, in volts
 * (voltage compensation on, battery 12 V), so power =
 * (kS + kV*v + kA*a) / 12. The portfolio's claim that the tuner
 * "accurately reaches target velocity" rests on this fit identifying
 * the plant; these tests pin that identification down.
 */
public class SvaFitTest {

    private static final double TRUE_KS = 0.143507;
    private static final double TRUE_KV = 0.00543311;
    private static final double TRUE_KA = 0.00595835;
    private static final double BATTERY_VOLTAGE = 12.0;
    private static final double TOLERANCE = 1e-6;

    /** Builds one synthetic sample from the true constants (volts, comp on). */
    private static SvaFit.Sample sample(double velocityTicksPerSec,
                                        double accelerationTicksPerSecSq,
                                        String phase) {
        double yVolts = TRUE_KS * Math.signum(velocityTicksPerSec)
                + TRUE_KV * velocityTicksPerSec
                + TRUE_KA * accelerationTicksPerSecSq;
        double power = yVolts / BATTERY_VOLTAGE;
        return new SvaFit.Sample(velocityTicksPerSec, accelerationTicksPerSecSq,
                power, BATTERY_VOLTAGE, phase);
    }

    /** Well-conditioned data: quasistatic (a=0) plus two distinct |a| rates. */
    private static List<SvaFit.Sample> goodSamples() {
        List<SvaFit.Sample> samples = new ArrayList<>();
        // Quasistatic (a = 0): identifies kS + kV.
        samples.add(sample(300, 0, "quasistatic"));
        samples.add(sample(600, 0, "quasistatic"));
        samples.add(sample(900, 0, "quasistatic"));
        samples.add(sample(1200, 0, "quasistatic"));
        samples.add(sample(1500, 0, "quasistatic"));
        // Dynamic: two distinct |a| (500 and 1000) identify kA.
        samples.add(sample(800, 500, "dynamic"));
        samples.add(sample(1000, 1000, "dynamic"));
        samples.add(sample(1200, 500, "dynamic"));
        samples.add(sample(600, -500, "dynamic"));
        samples.add(sample(1400, 500, "dynamic"));
        return samples;
    }

    @Test
    public void recoversKnownConstantsFromSyntheticSamples() {
        SvaFit.FitResult result = SvaFit.fit(goodSamples(), true);

        assertTrue("Fit should be accepted: " + result.rejectReason, result.accepted);
        assertEquals(TRUE_KS, result.kS, TOLERANCE);
        assertEquals(TRUE_KV, result.kV, TOLERANCE);
        assertEquals(TRUE_KA, result.kA, TOLERANCE);
        assertEquals(10, result.samplesUsed);
        assertEquals(0, result.samplesExcluded);
        assertTrue("RMSE should be ~0 for exact synthetic data, was " + result.rmse,
                result.rmse < 1e-9);
    }

    @Test
    public void rejectsQuasistaticOnlyDataAsRankDeficient() {
        List<SvaFit.Sample> samples = new ArrayList<>();
        samples.add(sample(300, 0, "quasistatic"));
        samples.add(sample(600, 0, "quasistatic"));
        samples.add(sample(900, 0, "quasistatic"));
        samples.add(sample(1200, 0, "quasistatic"));
        samples.add(sample(1500, 0, "quasistatic"));

        SvaFit.FitResult result = SvaFit.fit(samples, true);

        assertFalse("Quasistatic-only data cannot identify kA and must be rejected",
                result.accepted);
    }

    @Test
    public void excludesRestSegmentSamplesSoKsStaysPositive() {
        // The kS bug: "fast-rest" samples (a=0, wheel braking, power
        // opposite the velocity) drag the fitted kS negative. They must
        // be excluded, and the fit must still recover the true constants.
        List<SvaFit.Sample> samples = goodSamples();
        // Braking-to-rest: v > 0 but power < 0 (controller braking).
        samples.add(new SvaFit.Sample(500, 0, -0.4, BATTERY_VOLTAGE, "rest"));
        samples.add(new SvaFit.Sample(200, 0, -0.2, BATTERY_VOLTAGE, "rest"));

        SvaFit.FitResult result = SvaFit.fit(samples, true);

        assertTrue("Fit should be accepted once rest samples are excluded: " + result.rejectReason,
                result.accepted);
        assertEquals(2, result.samplesExcluded);
        assertTrue("kS must stay positive, was " + result.kS, result.kS > 0.0);
        assertEquals(TRUE_KS, result.kS, TOLERANCE);
        assertEquals(TRUE_KV, result.kV, TOLERANCE);
        assertEquals(TRUE_KA, result.kA, TOLERANCE);
    }

    /** Synthetic sample with an explicit fit weight. */
    private static SvaFit.Sample weightedSample(double velocity, double acceleration,
                                                String phase, double weight) {
        SvaFit.Sample base = sample(velocity, acceleration, phase);
        return new SvaFit.Sample(base.velocityTicksPerSec, base.accelerationTicksPerSecSq,
                base.power, base.batteryVoltage, base.phase, weight);
    }

    /** Nine exact quasistatic means, as the tuner's stepped holds record. */
    private static List<SvaFit.Sample> quasistaticSamples(double weightEach) {
        List<SvaFit.Sample> samples = new ArrayList<>();
        for (int i = 0; i < 9; i++) {
            samples.add(weightedSample(300 + 150.0 * i, 0, "quasistatic", weightEach));
        }
        return samples;
    }

    @Test
    public void fiveArgConstructorDefaultsWeightToOne() {
        assertEquals(1.0, sample(600, 0, "quasistatic").weight, 0.0);
    }

    @Test
    public void excludesSaturatedSamples() {
        // |power| >= 0.99: the input was clipped at the clamp, so the
        // recorded power is not model data. Bogus saturated samples
        // must not move the recovered constants.
        List<SvaFit.Sample> samples = goodSamples();
        samples.add(new SvaFit.Sample(1400, 1000, 1.0, BATTERY_VOLTAGE, "dynamic"));
        samples.add(new SvaFit.Sample(1400, 500, 0.99, BATTERY_VOLTAGE, "dynamic"));
        samples.add(new SvaFit.Sample(1200, 0, -1.0, BATTERY_VOLTAGE, "quasistatic"));

        SvaFit.FitResult result = SvaFit.fit(samples, true);

        assertTrue("Fit should be accepted: " + result.rejectReason, result.accepted);
        assertEquals(3, result.samplesExcluded);
        assertEquals(10, result.samplesUsed);
        assertEquals(TRUE_KS, result.kS, TOLERANCE);
        assertEquals(TRUE_KV, result.kV, TOLERANCE);
        assertEquals(TRUE_KA, result.kA, TOLERANCE);
    }

    @Test
    public void weightedFitRecoversConstantsDespiteDynamicNoise() {
        // Exact quasistatic means weighted so their total equals the
        // dynamic total (200 dynamic samples / 9 quasistatic), against
        // 200 dynamic samples with deterministic +/-0.8 V noise.
        List<SvaFit.Sample> samples = quasistaticSamples(200.0 / 9.0);
        for (int i = 0; i < 200; i++) {
            double velocity = 200 + (i % 9) * 100.0;
            double acceleration = i % 2 == 0 ? 300 : 600;
            double noiseVolts = 0.8 * ((i * 37) % 11 - 5) / 5.0;
            SvaFit.Sample base = sample(velocity, acceleration, "dynamic");
            samples.add(new SvaFit.Sample(velocity, acceleration,
                    base.power + noiseVolts / BATTERY_VOLTAGE, BATTERY_VOLTAGE, "dynamic"));
        }

        SvaFit.FitResult result = SvaFit.fit(samples, true);

        assertTrue("Fit should be accepted: " + result.rejectReason, result.accepted);
        assertEquals(TRUE_KS, result.kS, 0.02);
        assertEquals(TRUE_KV, result.kV, 2e-5);
        assertEquals(TRUE_KA, result.kA, 5e-6);
    }

    @Test
    public void weightingProtectsKsFromBiasedDynamicPhase() {
        // The old failure shape: 9 exact quasistatic means vs 500
        // closed-loop dynamic samples whose recorded power is biased
        // +1.5 V (controller pushing against profile lag). Unweighted,
        // the dynamic phase drags kS ~1.33 V high; with quasistatic
        // total weight = dynamic total weight (500/9 each), kS stays
        // much closer to truth. (The bias still contaminates kA --
        // weighting protects kS/kV identification; the tuner's
        // actual-acceleration regressor and saturation/ramp-down
        // exclusions are what clean up the dynamic phase itself.)
        List<SvaFit.Sample> unweighted = quasistaticSamples(1.0);
        List<SvaFit.Sample> weighted = quasistaticSamples(500.0 / 9.0);
        for (int i = 0; i < 500; i++) {
            double velocity = 200 + (i % 9) * 100.0;
            double acceleration = i % 2 == 0 ? 300 : 600;
            SvaFit.Sample base = sample(velocity, acceleration, "dynamic");
            SvaFit.Sample biased = new SvaFit.Sample(velocity, acceleration,
                    base.power + 1.5 / BATTERY_VOLTAGE, BATTERY_VOLTAGE, "dynamic");
            unweighted.add(biased);
            weighted.add(biased);
        }

        SvaFit.FitResult unweightedResult = SvaFit.fit(unweighted, true);
        SvaFit.FitResult weightedResult = SvaFit.fit(weighted, true);

        assertTrue(unweightedResult.accepted);
        assertTrue(weightedResult.accepted);
        double unweightedKsError = Math.abs(unweightedResult.kS - TRUE_KS);
        double weightedKsError = Math.abs(weightedResult.kS - TRUE_KS);
        assertTrue("Unweighted kS error should show the old failure, was " + unweightedKsError,
                unweightedKsError > 1.0);
        assertTrue("Weighted kS error " + weightedKsError + " should be under half of unweighted "
                + unweightedKsError, weightedKsError < unweightedKsError / 2.0);
        assertEquals(TRUE_KS, weightedResult.kS, 0.35);
    }

    @Test
    public void warnsLoudlyWhenAcceptedFitRmseExceedsOneVolt() {
        // Alternating +/-2 V dynamic residuals: fit is accepted but
        // RMSE > 1 V must produce a loud warning, not silent constants.
        List<SvaFit.Sample> samples = quasistaticSamples(1.0);
        for (int i = 0; i < 100; i++) {
            double velocity = 200 + (i % 7) * 100.0;
            double acceleration = i % 2 == 0 ? 300 : 600;
            double biasVolts = (i / 2) % 2 == 0 ? 2.0 : -2.0;
            SvaFit.Sample base = sample(velocity, acceleration, "dynamic");
            samples.add(new SvaFit.Sample(velocity, acceleration,
                    base.power + biasVolts / BATTERY_VOLTAGE, BATTERY_VOLTAGE, "dynamic"));
        }

        SvaFit.FitResult result = SvaFit.fit(samples, true);

        assertTrue("Fit should be accepted (warning, not rejection): " + result.rejectReason,
                result.accepted);
        assertTrue("RMSE should exceed 1 V, was " + result.rmse, result.rmse > 1.0);
        boolean warned = false;
        for (String warning : result.warnings) {
            if (warning.contains("exceeds 1.0 V")) {
                warned = true;
            }
        }
        assertTrue("Expected a loud RMSE warning, got " + result.warnings, warned);
    }
}
