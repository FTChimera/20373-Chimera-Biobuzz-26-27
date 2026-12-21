package org.firstinspires.ftc.teamcode.util.autotune;

import java.util.Locale;

/**
 * Nominal voltage for a tuning run IS the voltage while tuning:
 * measured at the start of the tuning OpMode, sampled throughout,
 * and averaged at the end. That average becomes the nominal voltage
 * in the pasted constants, replacing any hardcoded 12.0 — the
 * controller's voltage compensation ({@code nominal / measured})
 * then reproduces exactly the conditions the gains were tuned at
 * when the battery sits at that average, and scales correctly away
 * from it.
 *
 * <p>Per-sample applied volts in a fit are a different thing and
 * stay per-sample; this tracker only summarizes the run for the
 * nominal. Start/end/min/max are kept so sag during the run is
 * visible in telemetry and paste provenance instead of hidden by
 * the average.
 *
 * <p>Invalid readings (NaN, Infinity — ftcsim reports Infinity —
 * zero/negative, implausibly high) are ignored. With no valid
 * samples the nominal falls back to {@link #FALLBACK_VOLTS} and
 * {@link #usedFallback()} says so, so callers can warn loudly
 * instead of silently pasting a made-up nominal. Pure Java, unit
 * tested.
 */
public final class NominalVoltageTracker {
    /** Nominal used only when no valid voltage was ever measured. */
    public static final double FALLBACK_VOLTS = 12.0;
    /** Above this a reading is not a 12 V FTC pack; treat as sensor garbage. */
    public static final double MAX_PLAUSIBLE_VOLTS = 20.0;

    private int count;
    private double sum;
    private double first = Double.NaN;
    private double last = Double.NaN;
    private double min = Double.NaN;
    private double max = Double.NaN;

    /** Records one battery reading; invalid readings are ignored. Returns true if recorded. */
    public boolean sample(double volts) {
        if (!isValid(volts)) return false;
        if (count == 0) {
            first = volts;
            min = volts;
            max = volts;
        }
        last = volts;
        min = Math.min(min, volts);
        max = Math.max(max, volts);
        sum += volts;
        count++;
        return true;
    }

    public static boolean isValid(double volts) {
        return Double.isFinite(volts) && volts > 0.0 && volts <= MAX_PLAUSIBLE_VOLTS;
    }

    public int count() { return count; }

    /** Mean of sampled voltage, NaN if nothing valid was sampled. */
    public double average() {
        return count == 0 ? Double.NaN : sum / count;
    }

    /** The nominal to paste: the run average, or the fallback when unmeasured. */
    public double nominalVolts() {
        double avg = average();
        return Double.isFinite(avg) ? avg : FALLBACK_VOLTS;
    }

    /** True when nominalVolts() is the fallback, not a measurement. */
    public boolean usedFallback() {
        return count == 0;
    }

    public double firstVolts() { return first; }
    public double lastVolts() { return last; }
    public double minVolts() { return min; }
    public double maxVolts() { return max; }

    /** One-line provenance for telemetry/paste: nominal + start/end/min/max + samples. */
    public String summary() {
        if (usedFallback()) {
            return String.format(Locale.US,
                    "nominal=%.2fV FALLBACK (no valid voltage measured; constants assume %.2fV)",
                    FALLBACK_VOLTS, FALLBACK_VOLTS);
        }
        return String.format(Locale.US,
                "nominal=%.3fV (avg of %d samples while tuning; start=%.2f end=%.2f min=%.2f max=%.2f)",
                average(), count, first, last, min, max);
    }
}
