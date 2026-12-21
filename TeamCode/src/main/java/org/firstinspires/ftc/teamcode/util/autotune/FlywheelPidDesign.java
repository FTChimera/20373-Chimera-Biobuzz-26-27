package org.firstinspires.ftc.teamcode.util.autotune;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Model-based PI(D) design from identified flywheel feedforward
 * constants — the system-identification half of PIDSVA autotuning.
 *
 * <p>Plant (volts in, ticks/sec out), ignoring static friction and
 * delay: {@code kA * dv/dt + kV * v = V}, i.e.
 * {@code V(s)/v(s) = 1 / (kV + kA*s)}, time constant
 * {@code tau = kA / kV}. With PI feedback in volts
 * ({@code V_fb = kP_v * e + kI_v * integral(e)}) the closed-loop
 * characteristic polynomial is
 * {@code kA*s^2 + (kV + kP_v)*s + kI_v}. Placing it at
 * {@code s^2 + 2*zeta*wn*s + wn^2} gives
 * {@code kP_v = 2*zeta*wn*kA - kV} and {@code kI_v = kA*wn^2}.
 *
 * <p>Our controller's feedback gains are power units scaled by
 * {@code nominalVoltage / measuredVoltage}, so one unit of gain
 * delivers {@code nominalVoltage} volts per unit error regardless of
 * battery: power gain = volt gain / nominalVoltage. Feedforward
 * kS/kV/kA stay in volts, unchanged. Nominal voltage is the
 * averaged battery voltage while tuning (NominalVoltageTracker),
 * never a hardcoded 12.0: the pasted NOMINAL_VOLTAGE must be the
 * same value these gains were scaled by.
 *
 * <p>kD is designed as 0 by default: the plant is first-order, the
 * derivative term in our controller acts on error through a 0.02 s
 * low-pass, and encoder velocity noise is the usual limit — D earns
 * its place only if validation shows overshoot/ringing that lowering
 * wn does not fix. {@link Design#kD} carries an optional
 * {@code kP * derivativeTimeSeconds} value for that experiment.
 *
 * <p>Limits, stated plainly: this designs gains for the no-load,
 * single-motor plant the characterization measured. Ball impact,
 * counter-roller coupling through the ball/ramp, voltage sag under
 * combined load, and loop delay are disturbances the design does not
 * model — validation (step holds + shot recovery, fresh vs mid pack)
 * decides whether the numbers paste. Pure Java, unit tested.
 */
public final class FlywheelPidDesign {
    private FlywheelPidDesign() {}

    /** Default closed-loop natural frequency, rad/s (~0.35 s settling at zeta 1). */
    public static final double DEFAULT_OMEGA_N_RAD_PER_SEC = 12.0;
    /** Default damping ratio: critically damped, no overshoot by design. */
    public static final double DEFAULT_ZETA = 1.0;
    /** Above this wn, loop delay + encoder filtering usually dominate; warn, don't refuse. */
    public static final double OMEGA_WARN_RAD_PER_SEC = 25.0;

    public static final class Design {
        public final boolean valid;
        public final String reason;
        /** Power-unit gains for Common.kt KP/KI/KD. */
        public final double kP;
        public final double kI;
        public final double kD;
        /** Suggested integral cap (ticks): integral term alone may command this fraction of full power. */
        public final double integralLimitTicks;
        public final double plantTauSeconds;
        public final double omegaN;
        public final double zeta;
        public final double predictedSettlingSeconds;
        /** Nominal voltage the power gains were scaled by: the averaged voltage while tuning. */
        public final double nominalVoltage;
        public final List<String> warnings;

        private Design(boolean valid, String reason, double kP, double kI, double kD,
                       double integralLimitTicks, double tau, double wn, double zeta,
                       double settling, double nominalVoltage, List<String> warnings) {
            this.valid = valid; this.reason = reason;
            this.kP = kP; this.kI = kI; this.kD = kD;
            this.integralLimitTicks = integralLimitTicks;
            this.plantTauSeconds = tau; this.omegaN = wn; this.zeta = zeta;
            this.predictedSettlingSeconds = settling;
            this.nominalVoltage = nominalVoltage; this.warnings = warnings;
        }

        static Design invalid(String reason) {
            return new Design(false, reason, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, new ArrayList<>());
        }

        /**
         * Paste-ready Common.kt lines. NOMINAL_VOLTAGE is the averaged
         * voltage while tuning; the gains are valid at that nominal and
         * the controller's voltage compensation scales away from it.
         */
        public String pasteBlock(String motorName, double kS, double kV, double kA,
                                 String nominalProvenance) {
            return String.format(Locale.US,
                    "// %s sysid design: wn=%.1f rad/s zeta=%.2f tau=%.3fs settling~%.2fs%n"
                            + "// %s%n"
                            + "KP = %.8f%nKI = %.8f%nKD = %.8f%n"
                            + "KS = %.6f%nKV = %.8f%nKA = %.8f%nINTEGRAL_LIMIT_TICKS = %.4f%n"
                            + "NOMINAL_VOLTAGE = %.3f",
                    motorName, omegaN, zeta, plantTauSeconds, predictedSettlingSeconds,
                    nominalProvenance,
                    kP, kI, kD, kS, kV, kA, integralLimitTicks, nominalVoltage);
        }
    }

    /**
     * Designs PI gains from identified kV/kA (volts).
     *
     * @param integralPowerFraction max fraction of full power the integral
     *                              term alone may command (0..1, e.g. 0.25)
     * @param derivativeTimeSeconds 0 for kD = 0 (default recommendation)
     */
    public static Design design(double kVVoltsPerTps, double kAVoltsPerTpsSq,
                                double nominalVoltage, double omegaN, double zeta,
                                double integralPowerFraction, double derivativeTimeSeconds) {
        if (!Double.isFinite(kVVoltsPerTps) || kVVoltsPerTps <= 0) {
            return Design.invalid("kV must be positive (got " + kVVoltsPerTps + ")");
        }
        if (!Double.isFinite(kAVoltsPerTpsSq) || kAVoltsPerTpsSq <= 0) {
            return Design.invalid("kA must be positive — run spin-up/dynamic phase (got "
                    + kAVoltsPerTpsSq + ")");
        }
        if (!Double.isFinite(nominalVoltage) || nominalVoltage <= 0) {
            return Design.invalid("nominal voltage must be positive");
        }
        if (!Double.isFinite(omegaN) || omegaN <= 0 || !Double.isFinite(zeta) || zeta <= 0) {
            return Design.invalid("omega/zeta must be positive");
        }
        List<String> warnings = new ArrayList<>();
        double tau = kAVoltsPerTpsSq / kVVoltsPerTps;
        double kPv = 2.0 * zeta * omegaN * kAVoltsPerTpsSq - kVVoltsPerTps;
        double kIv = kAVoltsPerTpsSq * omegaN * omegaN;
        if (kPv < 0) {
            warnings.add("kP_v negative: wn below open-loop pole 1/tau="
                    + String.format(Locale.US, "%.1f", 1.0 / tau)
                    + " rad/s; feedforward alone is faster — raise wn or accept kP=0");
            kPv = 0;
        }
        if (omegaN > OMEGA_WARN_RAD_PER_SEC) {
            warnings.add("wn=" + omegaN + " rad/s is aggressive for FTC loop delay/encoder "
                    + "filtering; validate for ringing before pasting");
        }
        double kP = kPv / nominalVoltage;
        double kI = kIv / nominalVoltage;
        double kD = Double.isFinite(derivativeTimeSeconds) && derivativeTimeSeconds > 0
                ? kP * derivativeTimeSeconds : 0.0;
        double frac = Double.isFinite(integralPowerFraction)
                ? Math.max(0.0, Math.min(1.0, integralPowerFraction)) : 0.25;
        double integralLimit = kI > 0 ? frac / kI : 0.0;
        double settling = 4.0 / (zeta * omegaN);
        return new Design(true, "", kP, kI, kD, integralLimit, tau, omegaN, zeta,
                settling, nominalVoltage, warnings);
    }

    /** Convenience: default wn/zeta, integral cap 25% power, kD = 0. */
    public static Design designDefault(double kV, double kA, double nominalVoltage) {
        return design(kV, kA, nominalVoltage, DEFAULT_OMEGA_N_RAD_PER_SEC, DEFAULT_ZETA,
                0.25, 0.0);
    }
}
