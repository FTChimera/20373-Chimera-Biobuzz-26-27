package org.firstinspires.ftc.teamcode.util.autotune;

import java.util.List;

/**
 * Pure logic for the Shooter Characterization OpMode
 * ({@code robotDev/shooter/ShooterCharacterizationOpMode}): stepped
 * open-loop power sweep, steady-state kS/kV regression, spin-up
 * time-constant estimate, and the safety checks that abort a sweep.
 *
 * <p>Kept free of hardware/Android types so every rule here is unit
 * tested on the VM; the OpMode only drives motors, samples sensors,
 * and renders telemetry/logcat.
 *
 * <p>Units: velocity ticks/sec in the shoot direction (positive =
 * shooting; {@code DcMotorEx.getVelocity()} is direction-adjusted, so
 * this holds for the REVERSE counter roller too), power unitless in
 * [0, 1] for the sweep, voltage volts. The regression fits
 * <b>applied volts</b> ({@code power * measured battery voltage})
 * against velocity: {@code volts = kS + kV * velocity}, so the fitted
 * kS (V) and kV (V per ticks/sec) drop straight into the
 * voltage-compensated controller constants in
 * {@code Constants.Shooter.SmartFlywheel.Main/Counter}.
 */
public final class ShooterCharacterization {
    private ShooterCharacterization() {}

    /** Hard cap on sweep/spin-up power, whatever the dashboard says. */
    public static final double HARD_MAX_POWER = 1.0;
    /** Default dashboard cap: high enough to cover shot speeds, shy of full power. */
    public static final double DEFAULT_MAX_POWER = 0.85;
    /** Abort if |velocity| exceeds this (ticks/sec). Shot targets top out near 900; 1700 is runaway/wrong-motor territory. */
    public static final double OVERSPEED_TICKS_PER_SEC = 1700.0;
    /** Velocity below this (ticks/sec) while powered means the wheel turns against the commanded shoot direction. */
    public static final double WRONG_SIGN_TICKS_PER_SEC = -50.0;
    /** Steps whose mean velocity is below this are excluded from the fit: the wheel may not have broken static friction, so applied volts there measure stall, not the kS/kV line. */
    public static final double MIN_FIT_VELOCITY_TICKS_PER_SEC = 50.0;
    /** Steady gate: velocity std over the record window must be within max(this, 3% of mean). */
    public static final double SETTLE_STD_FLOOR_TICKS_PER_SEC = 15.0;
    public static final double SETTLE_STD_FRACTION = 0.03;
    /** Fraction of steady velocity whose crossing time is the first-order time constant tau (1 - 1/e). */
    public static final double TAU_FRACTION = 1.0 - 1.0 / Math.E;

    /** Which motor(s) a run covers. BOTH_SEQUENTIAL still spins one motor at a time. */
    public enum MotorSelection {
        MAIN, COUNTER, BOTH_SEQUENTIAL;

        /** Dashboard int (0=main, 1=counter, 2=both-sequential); anything else means both-sequential. */
        public static MotorSelection fromDashboard(int value) {
            if (value == 0) return MAIN;
            if (value == 1) return COUNTER;
            return BOTH_SEQUENTIAL;
        }
    }

    /** Why a sweep stopped early; NONE while it may continue. */
    public enum AbortReason {
        NONE, OPERATOR, STOP_REQUESTED, OVERSPEED, WRONG_SIGN, TIMEOUT
    }

    /** Clamps a dashboard power cap to [0, {@link #HARD_MAX_POWER}]; non-finite falls back to the default cap. */
    public static double clampMaxPower(double requested) {
        if (!Double.isFinite(requested)) return DEFAULT_MAX_POWER;
        return Math.max(0.0, Math.min(HARD_MAX_POWER, requested));
    }

    /** Clamps a dashboard step count to [3, 16] (a line fit needs at least 3 usable points). */
    public static int clampStepCount(int requested) {
        return Math.max(3, Math.min(16, requested));
    }

    /** Clamps settle seconds to [1.0, 10.0]; the 0.5 s record window must fit inside it with spin-up room to spare. */
    public static double clampSettleSeconds(double requested) {
        if (!Double.isFinite(requested)) return 2.5;
        return Math.max(1.0, Math.min(10.0, requested));
    }

    /**
     * Ascending sweep powers, evenly spaced from {@code minPower} to
     * {@code maxPower} inclusive. Both ends are clamped to
     * [0, {@link #HARD_MAX_POWER}] and min is pulled down to max if the
     * dashboard values cross.
     */
    public static double[] stepPowers(double minPower, double maxPower, int stepCount) {
        double max = clampMaxPower(maxPower);
        double min = Double.isFinite(minPower)
                ? Math.max(0.0, Math.min(max, minPower))
                : Math.min(0.15, max);
        int count = clampStepCount(stepCount);
        double[] powers = new double[count];
        for (int i = 0; i < count; i++) {
            powers[i] = count == 1 ? max : min + (max - min) * i / (count - 1);
        }
        return powers;
    }

    /**
     * One safety evaluation, called every loop while a motor is powered
     * (and while waiting for rest). Order matters only for which reason
     * is reported when several trip at once: hardware danger first.
     */
    public static AbortReason checkSafety(double velocityTicksPerSec, double commandedPower,
                                          double elapsedSeconds, double timeoutSeconds,
                                          boolean operatorAbort, boolean stopRequested) {
        if (Double.isFinite(velocityTicksPerSec)
                && Math.abs(velocityTicksPerSec) > OVERSPEED_TICKS_PER_SEC) {
            return AbortReason.OVERSPEED;
        }
        if (commandedPower > 0.05 && Double.isFinite(velocityTicksPerSec)
                && velocityTicksPerSec < WRONG_SIGN_TICKS_PER_SEC) {
            return AbortReason.WRONG_SIGN;
        }
        if (stopRequested) return AbortReason.STOP_REQUESTED;
        if (operatorAbort) return AbortReason.OPERATOR;
        if (Double.isFinite(timeoutSeconds) && timeoutSeconds > 0
                && elapsedSeconds > timeoutSeconds) {
            return AbortReason.TIMEOUT;
        }
        return AbortReason.NONE;
    }

    /** Running mean / population stddev for the record window. */
    public static final class RunningStats {
        private int count;
        private double mean;
        private double m2;

        public void add(double value) {
            if (!Double.isFinite(value)) return;
            count++;
            double delta = value - mean;
            mean += delta / count;
            m2 += delta * (value - mean);
        }

        public int count() { return count; }
        public double mean() { return count == 0 ? Double.NaN : mean; }
        public double stddev() {
            return count == 0 ? Double.NaN : Math.sqrt(Math.max(0.0, m2 / count));
        }
    }

    /** True when the record window looks steady enough to trust its mean. */
    public static boolean isSettled(double meanVelocity, double stdVelocity) {
        if (!Double.isFinite(meanVelocity) || !Double.isFinite(stdVelocity)) return false;
        double gate = Math.max(SETTLE_STD_FLOOR_TICKS_PER_SEC,
                SETTLE_STD_FRACTION * Math.abs(meanVelocity));
        return stdVelocity <= gate;
    }

    /** One recorded sweep step: held power, steady-window means, and the settle verdict. */
    public static final class StepSample {
        public final double power;
        public final double meanVelocityTicksPerSec;
        public final double stdVelocityTicksPerSec;
        public final double meanVoltage;
        public final int sampleCount;
        public final boolean settled;

        public StepSample(double power, double meanVelocityTicksPerSec,
                          double stdVelocityTicksPerSec, double meanVoltage,
                          int sampleCount) {
            this.power = power;
            this.meanVelocityTicksPerSec = meanVelocityTicksPerSec;
            this.stdVelocityTicksPerSec = stdVelocityTicksPerSec;
            this.meanVoltage = meanVoltage;
            this.sampleCount = sampleCount;
            this.settled = isSettled(meanVelocityTicksPerSec, stdVelocityTicksPerSec);
        }

        /** Volts actually applied to the motor during the record window. */
        public double appliedVolts() {
            return power * meanVoltage;
        }

        /** Usable for the kS/kV fit: steady, clearly turning, real voltage reading. */
        public boolean usableForFit() {
            return settled
                    && sampleCount > 0
                    && Double.isFinite(meanVelocityTicksPerSec)
                    && meanVelocityTicksPerSec >= MIN_FIT_VELOCITY_TICKS_PER_SEC
                    && Double.isFinite(meanVoltage) && meanVoltage > 0;
        }
    }

    /** kS/kV regression result. {@code valid} false carries a human-readable {@code reason} instead of numbers to paste. */
    public static final class FitResult {
        public final boolean valid;
        public final String reason;
        public final double kSVolts;
        public final double kVVoltsPerTicksPerSec;
        public final double r2;
        public final double rmseVolts;
        public final int pointsUsed;
        public final int pointsTotal;

        private FitResult(boolean valid, String reason, double kS, double kV,
                          double r2, double rmse, int used, int total) {
            this.valid = valid;
            this.reason = reason;
            this.kSVolts = kS;
            this.kVVoltsPerTicksPerSec = kV;
            this.r2 = r2;
            this.rmseVolts = rmse;
            this.pointsUsed = used;
            this.pointsTotal = total;
        }

        static FitResult invalid(String reason, int used, int total) {
            return new FitResult(false, reason, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, used, total);
        }
    }

    /**
     * Inverse regression for {@code appliedVolts = kS + kV * velocity}
     * over the usable steps (BeepBot99 FlywheelSysIdTuner, 2026-12-20):
     * applied volts are commanded (near-exact) and velocity is the noisy
     * measurement, so fit {@code velocity = a + b * appliedVolts} and
     * invert ({@code kV = 1/b}, {@code kS = -a/b}). Regressing volts on
     * noisy velocity instead biases kV toward zero
     * (errors-in-variables attenuation). R2 is therefore in velocity
     * space; RMSE is still reported in volts from the inverted line.
     * Needs at least 3 usable points spanning a real voltage range; a
     * negative slope is rejected as a wiring / sign problem.
     */
    public static FitResult fitKsKv(List<StepSample> samples) {
        int total = samples == null ? 0 : samples.size();
        if (samples == null) return FitResult.invalid("no samples", 0, 0);
        int used = 0;
        double sumX = 0, sumY = 0;
        for (StepSample s : samples) {
            if (s != null && s.usableForFit()) {
                used++;
                sumX += s.appliedVolts();
                sumY += s.meanVelocityTicksPerSec;
            }
        }
        if (used < 3) {
            return FitResult.invalid(
                    "only " + used + " usable step(s), need >= 3 (settled, >= "
                            + (int) MIN_FIT_VELOCITY_TICKS_PER_SEC + " ticks/sec, voltage read)",
                    used, total);
        }
        double meanX = sumX / used;
        double meanY = sumY / used;
        double sxx = 0, sxy = 0, syy = 0;
        for (StepSample s : samples) {
            if (s == null || !s.usableForFit()) continue;
            double dx = s.appliedVolts() - meanX;
            double dy = s.meanVelocityTicksPerSec - meanY;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if (!(sxx > 0)) {
            return FitResult.invalid("usable steps span no applied-voltage range", used, total);
        }
        double b = sxy / sxx;
        double a = meanY - b * meanX;
        double kV = b > 0 ? 1.0 / b : Double.NaN;
        double kS = b > 0 ? -a / b : Double.NaN;
        if (!(kV > 0)) {
            return FitResult.invalid("fitted kV <= 0 — check motor direction / velocity sign", used, total);
        }
        double ssRes = 0;
        for (StepSample s : samples) {
            if (s == null || !s.usableForFit()) continue;
            double residual = s.appliedVolts() - (kS + kV * s.meanVelocityTicksPerSec);
            ssRes += residual * residual;
        }
        double rmse = Math.sqrt(ssRes / used);
        double ssResVel = 0;
        for (StepSample s : samples) {
            if (s == null || !s.usableForFit()) continue;
            double residual = s.meanVelocityTicksPerSec - (a + b * s.appliedVolts());
            ssResVel += residual * residual;
        }
        double r2 = syy > 0 ? 1.0 - ssResVel / syy : Double.NaN;
        return new FitResult(true, "", kS, kV, r2, rmse, used, total);
    }

    /**
     * First time the velocity series crosses {@code threshold} upward,
     * linearly interpolated between samples. NaN if it never crosses.
     * {@code timesSeconds} must be ascending and the same length as
     * {@code velocities}.
     */
    public static double firstCrossingTime(double[] timesSeconds, double[] velocities,
                                           double threshold) {
        if (timesSeconds == null || velocities == null
                || timesSeconds.length != velocities.length
                || !Double.isFinite(threshold)) {
            return Double.NaN;
        }
        for (int i = 0; i < velocities.length; i++) {
            if (!Double.isFinite(velocities[i]) || velocities[i] < threshold) continue;
            if (i == 0) return timesSeconds[0];
            double v0 = velocities[i - 1], v1 = velocities[i];
            double t0 = timesSeconds[i - 1], t1 = timesSeconds[i];
            if (!(v1 > v0) || !(t1 > t0)) return t1;
            return t0 + (t1 - t0) * (threshold - v0) / (v1 - v0);
        }
        return Double.NaN;
    }

    /**
     * Approximate kA from a spin-up time constant: for a first-order
     * wheel, {@code volts = kS + kV*v + kA*dv/dt} with
     * {@code tau = kA / kV}, so {@code kA ≈ kV * tau}. Labelled
     * approximate wherever shown — real spin-up is not exactly
     * first-order and tau here comes from one 63% crossing.
     */
    public static double approxKaFromTau(double kVVoltsPerTicksPerSec, double tauSeconds) {
        if (!Double.isFinite(kVVoltsPerTicksPerSec) || !Double.isFinite(tauSeconds)
                || kVVoltsPerTicksPerSec <= 0 || tauSeconds <= 0) {
            return Double.NaN;
        }
        return kVVoltsPerTicksPerSec * tauSeconds;
    }
}
