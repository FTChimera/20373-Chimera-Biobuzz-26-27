package org.firstinspires.ftc.teamcode.util.autotune;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.AbortReason;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.FitResult;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.MotorSelection;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.RunningStats;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.StepSample;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class ShooterCharacterizationTest {
    private static final double EPSILON = 1e-9;

    // --- Regression: synthetic wheel with known kS/kV ---

    @Test
    public void regressionRecoversKnownKsKv() {
        double trueKs = 0.5;      // volts
        double trueKv = 0.005;    // volts per ticks/sec
        double battery = 13.0;
        List<StepSample> samples = new ArrayList<>();
        for (double velocity : new double[]{200, 400, 600, 800, 1000, 1200}) {
            double appliedVolts = trueKs + trueKv * velocity;
            samples.add(new StepSample(appliedVolts / battery, velocity, 5.0, battery, 50));
        }
        FitResult fit = ShooterCharacterization.fitKsKv(samples);
        assertTrue(fit.reason, fit.valid);
        assertEquals(trueKs, fit.kSVolts, 1e-9);
        assertEquals(trueKv, fit.kVVoltsPerTicksPerSec, 1e-12);
        assertEquals(1.0, fit.r2, 1e-9);
        assertEquals(0.0, fit.rmseVolts, 1e-9);
        assertEquals(6, fit.pointsUsed);
    }

    @Test
    public void regressionHandlesSaggingBatteryPerStep() {
        // Same wheel, but the pack sags as power rises: applied volts
        // (power * that step's voltage) still land on the line.
        double trueKs = 3.15;
        double trueKv = 0.00487;
        List<StepSample> samples = new ArrayList<>();
        double[] velocities = {300, 500, 700, 900};
        double[] batteries = {13.8, 13.4, 13.0, 12.6};
        for (int i = 0; i < velocities.length; i++) {
            double appliedVolts = trueKs + trueKv * velocities[i];
            samples.add(new StepSample(appliedVolts / batteries[i], velocities[i],
                    5.0, batteries[i], 50));
        }
        FitResult fit = ShooterCharacterization.fitKsKv(samples);
        assertTrue(fit.reason, fit.valid);
        assertEquals(trueKs, fit.kSVolts, 1e-9);
        assertEquals(trueKv, fit.kVVoltsPerTicksPerSec, 1e-12);
    }

    @Test
    public void regressionExcludesUnsettledAndStalledSteps() {
        List<StepSample> samples = new ArrayList<>();
        // Stalled step: power applied, wheel never broke static
        // friction. Including it would drag the intercept up.
        samples.add(new StepSample(0.15, 3.0, 2.0, 13.0, 50));
        // Unsettled step: huge std (ball through the wheel, bump).
        samples.add(new StepSample(0.45, 700.0, 200.0, 13.0, 50));
        for (double velocity : new double[]{400, 800, 1200}) {
            double appliedVolts = 0.5 + 0.005 * velocity;
            samples.add(new StepSample(appliedVolts / 13.0, velocity, 5.0, 13.0, 50));
        }
        FitResult fit = ShooterCharacterization.fitKsKv(samples);
        assertTrue(fit.reason, fit.valid);
        assertEquals(3, fit.pointsUsed);
        assertEquals(5, fit.pointsTotal);
        assertEquals(0.5, fit.kSVolts, 1e-9);
        assertEquals(0.005, fit.kVVoltsPerTicksPerSec, 1e-12);
    }

    @Test
    public void regressionRejectsTooFewUsableSteps() {
        List<StepSample> samples = Arrays.asList(
                new StepSample(0.3, 400, 5, 13.0, 50),
                new StepSample(0.5, 800, 5, 13.0, 50));
        FitResult fit = ShooterCharacterization.fitKsKv(samples);
        assertFalse(fit.valid);
        assertEquals(2, fit.pointsUsed);
    }

    @Test
    public void regressionRejectsNegativeSlope() {
        // Velocity falls as applied volts rise: sign/wiring fault.
        List<StepSample> samples = Arrays.asList(
                new StepSample(0.3, 1200, 5, 13.0, 50),
                new StepSample(0.5, 800, 5, 13.0, 50),
                new StepSample(0.7, 400, 5, 13.0, 50));
        assertFalse(ShooterCharacterization.fitKsKv(samples).valid);
    }

    // --- Spin-up tau / approx kA ---

    @Test
    public void crossingTimeRecoversFirstOrderTau() {
        double tau = 0.3;
        double steady = 1000.0;
        int n = 200;
        double[] times = new double[n];
        double[] velocities = new double[n];
        for (int i = 0; i < n; i++) {
            times[i] = i * 0.01;
            velocities[i] = steady * (1 - Math.exp(-times[i] / tau));
        }
        double crossing = ShooterCharacterization.firstCrossingTime(
                times, velocities, ShooterCharacterization.TAU_FRACTION * steady);
        assertEquals(tau, crossing, 0.01);
        assertEquals(0.005 * tau,
                ShooterCharacterization.approxKaFromTau(0.005, crossing), 0.005 * 0.01);
    }

    @Test
    public void crossingTimeNaNWhenNeverReached() {
        assertTrue(Double.isNaN(ShooterCharacterization.firstCrossingTime(
                new double[]{0, 0.1}, new double[]{0, 100}, 632)));
        assertTrue(Double.isNaN(ShooterCharacterization.approxKaFromTau(0.005, Double.NaN)));
    }

    // --- Safety ---

    @Test
    public void safetyTripsOnOverspeed() {
        assertEquals(AbortReason.OVERSPEED, ShooterCharacterization.checkSafety(
                1701, 0.85, 1, 180, false, false));
        assertEquals(AbortReason.NONE, ShooterCharacterization.checkSafety(
                1700, 0.85, 1, 180, false, false));
    }

    @Test
    public void safetyTripsOnWrongSignOnlyWhilePowered() {
        assertEquals(AbortReason.WRONG_SIGN, ShooterCharacterization.checkSafety(
                -200, 0.5, 1, 180, false, false));
        // Coasting backwards through zero after a stop is not a fault.
        assertEquals(AbortReason.NONE, ShooterCharacterization.checkSafety(
                -200, 0.0, 1, 180, false, false));
        // Encoder noise around rest is not a fault either.
        assertEquals(AbortReason.NONE, ShooterCharacterization.checkSafety(
                -20, 0.5, 1, 180, false, false));
    }

    @Test
    public void safetyTripsOnOperatorStopAndTimeout() {
        assertEquals(AbortReason.OPERATOR, ShooterCharacterization.checkSafety(
                500, 0.5, 1, 180, true, false));
        assertEquals(AbortReason.STOP_REQUESTED, ShooterCharacterization.checkSafety(
                500, 0.5, 1, 180, false, true));
        assertEquals(AbortReason.TIMEOUT, ShooterCharacterization.checkSafety(
                500, 0.5, 181, 180, false, false));
        assertEquals(AbortReason.NONE, ShooterCharacterization.checkSafety(
                500, 0.5, 10, 180, false, false));
    }

    // --- Config clamping / step generation ---

    @Test
    public void maxPowerHardCappedAtOne() {
        assertEquals(1.0, ShooterCharacterization.clampMaxPower(1.5), EPSILON);
        assertEquals(0.85, ShooterCharacterization.clampMaxPower(0.85), EPSILON);
        assertEquals(0.0, ShooterCharacterization.clampMaxPower(-0.2), EPSILON);
        assertEquals(ShooterCharacterization.DEFAULT_MAX_POWER,
                ShooterCharacterization.clampMaxPower(Double.NaN), EPSILON);
    }

    @Test
    public void stepPowersSpanMinToMaxInclusive() {
        double[] powers = ShooterCharacterization.stepPowers(0.15, 0.85, 8);
        assertEquals(8, powers.length);
        assertEquals(0.15, powers[0], EPSILON);
        assertEquals(0.85, powers[7], EPSILON);
        for (int i = 1; i < powers.length; i++) {
            assertTrue(powers[i] > powers[i - 1]);
        }
        // Crossed dashboard values cannot produce descending powers.
        double[] crossed = ShooterCharacterization.stepPowers(0.9, 0.5, 4);
        assertEquals(0.5, crossed[0], EPSILON);
        assertEquals(0.5, crossed[3], EPSILON);
    }

    @Test
    public void motorSelectionFromDashboard() {
        assertEquals(MotorSelection.MAIN, MotorSelection.fromDashboard(0));
        assertEquals(MotorSelection.COUNTER, MotorSelection.fromDashboard(1));
        assertEquals(MotorSelection.BOTH_SEQUENTIAL, MotorSelection.fromDashboard(2));
        assertEquals(MotorSelection.BOTH_SEQUENTIAL, MotorSelection.fromDashboard(99));
    }

    // --- Stats / settle gate ---

    @Test
    public void runningStatsMeanAndStddev() {
        RunningStats stats = new RunningStats();
        for (double v : new double[]{10, 12, 14}) stats.add(v);
        stats.add(Double.NaN); // ignored
        assertEquals(3, stats.count());
        assertEquals(12.0, stats.mean(), EPSILON);
        assertEquals(Math.sqrt(8.0 / 3.0), stats.stddev(), EPSILON);
    }

    @Test
    public void settleGateScalesWithVelocity() {
        assertTrue(ShooterCharacterization.isSettled(1000, 29));   // 3% of 1000 = 30
        assertFalse(ShooterCharacterization.isSettled(1000, 31));
        assertTrue(ShooterCharacterization.isSettled(200, 15));    // floor gate
        assertFalse(ShooterCharacterization.isSettled(200, 16));
        assertFalse(ShooterCharacterization.isSettled(Double.NaN, 0));
    }
}
