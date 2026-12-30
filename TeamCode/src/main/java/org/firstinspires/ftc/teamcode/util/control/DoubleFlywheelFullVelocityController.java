package org.firstinspires.ftc.teamcode.util.control;

import com.rmsftc.utils.Clock;

import org.firstinspires.ftc.teamcode.planners.Constants;
import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * PIDSVA full-velocity controller for a single flywheel.
 *
 * <p>Units (single source of truth): state and target are <b>ticks per
 * second</b>, time is <b>seconds</b>, output is unitless motor power in
 * {@code [-1, 1]}. Gains: {@code kP} power per ticks/sec, {@code kI}
 * power per (ticks/sec * s), {@code kD} power per (ticks/sec^2),
 * {@code kS} power (or volts — see voltage compensation), {@code kV}
 * power per ticks/sec, {@code kA} power per (ticks/sec^2).
 * {@code tolerance} is ticks/sec, {@code integralLimit} is the cap on
 * |integralSum| in ticks. RPM is a tuner/UI unit only and must be
 * converted to ticks/sec at the tuner boundary, never here.
 *
 * <p>Control law per update:
 * <pre>
 *   feedforward = sgn(target) * |kS| + kV * target + kA * targetAcceleration
 *       (feedforward is voltage-scaled when compensation is active; see below)
 *   feedback    = feedbackScale * (kP * error + kI * integralSum
 *                   + kD * filteredDerivative)
 *       (error = target - state; derivative is of error, first-order
 *        low-pass filtered; integral is clamped and frozen on saturation;
 *        feedbackScale is nominal/measured voltage when compensation is
 *        active with a valid reading, else 1.0 — see below)
 *   output      = clamp(feedforward + feedback, -1, 1)
 * </pre>
 * {@code targetAcceleration} is {@code (target - lastTarget) / dt}, i.e.
 * the rate of change of the velocity setpoint, <b>clamped to
 * ±{@link #MAX_TARGET_ACCELERATION_TICKS_PER_SEC_SQ}</b>. It is exactly
 * zero for a constant setpoint, so {@code kA} contributes only during
 * setpoint changes/ramps. The clamp matters because real setpoints step:
 * the shot table re-issues a (slightly different) target every loop, and
 * a 0 -&gt; 1300 ticks/sec step in one 20 ms loop is an unclamped
 * 65000 ticks/sec^2, i.e. a ~380 V kA term at the main motor's
 * kA = 0.00584196 — pure saturation noise that also poisons the
 * anti-windup decision for that cycle. 4000 ticks/sec^2 is twice the
 * tuner's fast-ramp acceleration (2000 ticks/sec^2, the fastest ramp
 * kA was fit/validated on), so genuine ramps pass through untouched and
 * only steps are bounded. Callers should still ramp setpoints where
 * possible; the derivative term is not clamped by this.
 *
 * <p>Zero-target deadband: when {@code target == 0} and
 * {@code |state| <= tolerance}, the output is forced to 0 and the
 * integral/derivative state is cleared, instead of servoing to exactly
 * zero. The feedback gains are tuned at speed (Ziegler-Nichols), where
 * the velocity signal dwarfs encoder noise; at standstill the same
 * gains amplify that noise into full-scale power oscillation (the
 * derivative term dominates). The wheel still brakes normally from
 * speed; the deadband only engages once it is nearly stopped.
 *
 * <p>Voltage compensation (default ON, per the 2026-11-01 decision):
 * when {@link DoubleFlywheelFullVelocityConstants#voltageCompensation}
 * is true, the stored {@code kS}/{@code kV}/{@code kA} are in
 * <b>volts</b> and the feedforward voltage is <b>divided by the
 * measured battery voltage</b> once per update, using a fresh reading
 * from the supplier set with {@link #setVoltageSupplier(DoubleSupplier)}
 * (so {@code u_ff = V_ff / Vbatt}, matching the SVA fit, which stores
 * per-sample {@code power * Vbatt}). Feedback terms are scaled by
 * {@code nominalVoltage / Vbatt} under exactly the same conditions
 * (compensation on, valid fresh reading): the gains were tuned as power
 * at nominal voltage, and one unit of power delivers
 * {@code Vbatt / nominalVoltage} times the voltage at a sagging battery,
 * so unscaled feedback would lose loop gain exactly when the battery is
 * weakest (at 9.6 V, 20% of the tuned gain is gone). Scaling by
 * nominal/measured makes the <i>voltage</i> the loop commands per unit
 * error battery-invariant; at nominal voltage the scale is 1.0 and
 * behaviour is unchanged. On the no-reading fallback the feedback scale
 * is 1.0 (divisor = nominal), and with compensation off it is always
 * 1.0 (gains are plain power units, valid only near the tuning
 * voltage). When the flag is true but no supplier is set,
 * the reading is non-finite or not positive (no data), or the
 * supplier throws, the divisor for that cycle is
 * {@code nominalVoltage} (the no-reading fallback) — never a stale
 * reading, never an exception. A finite positive reading is always
 * used, <b>clamped</b> into {@code [0.75 * nominal, 1.20 * nominal]}
 * ([9.0, 14.4] V at 12 V nominal): the clamp bounds the scale
 * against a glitched reading, and unlike rejecting the reading it is
 * continuous at the bounds. (Until 2026-12-29 out-of-window readings
 * fell back to nominal, so a fresh pack reading 14.5 V ran ~21% hot
 * and a sag below 9.0 V ran at least 25% cold, with a 20-25% step in
 * output wherever the reading crossed a bound; see
 * VoltageComp_Review in .github/misc.) When the flag is false, the stored
 * {@code kS}/{@code kV}/{@code kA} are in power units and the
 * feedforward is used as-is (scale 1.0), valid only near the battery
 * voltage recorded during tuning. The scale actually applied is
 * visible via {@link #getAppliedVoltageScale()}.
 *
 * <p>CONVENTION FIX (coordinator, draft stage): the first draft of
 * this file multiplied the feedforward by
 * {@code nominalVoltage / measuredVoltage}. That is only correct if
 * the stored constants are power-at-nominal-voltage, which
 * contradicts the constants Javadoc and the SVA fit (both volts).
 * This file was corrected to the volts/divide convention so the
 * tuner, the fit, and the controller agree. The auditor's FR-1.6
 * {@code nominal/measured} scale is superseded; see the coordinator
 * report for the evidence.
 *
 * <p>Threading: this controller assumes a single calling thread (the
 * OpMode loop). It is not synchronised. Callers must not mutate the
 * constants object's fields mid-loop. {@code getOutput()} before the
 * first update returns {@code 0.0}; {@code atTarget()} returns
 * {@code false} until the first update.
 *
 * <p>DRAFT ONLY — corrected in place from HEAD 31b4a45 (FR-1). Fixes,
 * each verified against the original file: double-seconds {@code dt}
 * (was {@code TimeUnit.toSeconds} truncation to whole seconds);
 * {@code reset()} restores the {@code lastTime = -1} sentinel (was
 * {@code 0}, making the sentinel dead and the first {@code dt} huge);
 * kS is zero at target zero (was {@code +|kS|} at stop); output
 * clamping; derivative low-pass filtering; saturation-aware integral
 * anti-windup; {@code integralLimit == 0} documented as integral
 * disabled; {@code atTarget()} false until first update; null and
 * non-finite guards. See the coordinator's fix record FR-1 for
 * before/after behaviour and on-robot verification still needed.
 */
public class DoubleFlywheelFullVelocityController implements Controller<Double, Double, Double> {
    /** Filter time constant for the derivative term, seconds. Internal tuning state, not a public gain. TODO-USER-CONSTANTS: confirm on robot. */
    static final double DERIVATIVE_FILTER_TAU_SECONDS = 0.02;

    /**
     * Cap on |targetAcceleration| (ticks/sec^2) fed to the kA term.
     * Twice the Shooter PIDSVA Tuner's fast-ramp acceleration
     * (2000 ticks/sec^2): real ramps the gains were validated on pass
     * through, while a setpoint step (shot-table retarget, 0 -&gt; shot
     * speed in one loop) cannot demand hundreds of volts. See the
     * class Javadoc.
     */
    public static final double MAX_TARGET_ACCELERATION_TICKS_PER_SEC_SQ = 4000.0;

    private final DoubleFlywheelFullVelocityConstants constants;
    private final Clock clock;
    private DoubleSupplier voltageSupplier;
    private double appliedVoltageScale = 1.0;

    private double lastError;
    private double integralSum;
    private double filteredDerivative;
    private boolean hasUpdate;
    private long lastTime = -1;
    private double target;
    private double lastTarget;
    private double output;

    public DoubleFlywheelFullVelocityController(DoubleFlywheelFullVelocityConstants constants) {
        this(constants, Clock.SYSTEM);
    }

    public DoubleFlywheelFullVelocityController(DoubleFlywheelFullVelocityConstants constants, Clock clock) {
        this.constants = Objects.requireNonNull(constants, "constants must not be null");
        this.clock = Objects.requireNonNull(clock, "clock must not be null");
        reset();
    }

    /** Returns the constants object. The object itself remains mutable by shape preservation; do not mutate it mid-loop. */
    public DoubleFlywheelFullVelocityConstants getConstants() {
        return constants;
    }

    /**
     * Sets the battery-voltage source used for voltage compensation, e.g.
     * {@code () -> readBatteryVoltage(hardwareMap)}. May be null to clear
     * the supplier (compensation then uses the no-reading fallback every
     * cycle: feedforward divided by nominal, feedback scale 1.0).
     */
    public void setVoltageSupplier(DoubleSupplier voltageSupplier) {
        this.voltageSupplier = voltageSupplier;
    }

    /** Scale applied to the feedforward terms on the most recent update: {@code 1 / Vbatt} (Vbatt clamped to the compensation window) when compensation is active with a finite positive reading, {@code 1 / nominalVoltage} on the no-reading fallback, and {@code 1.0} when compensation is off (power-unit constants). */
    public double getAppliedVoltageScale() {
        return appliedVoltageScale;
    }

    /**
     * Timed update. {@code dt} is in seconds. Non-finite or negative
     * {@code dt} is treated as 0 for this cycle. Non-finite state or
     * target leaves the previous output unchanged for this cycle.
     */
    public void update(Double state, double dt) {
        Objects.requireNonNull(state, "state must not be null");
        if (!Double.isFinite(state) || !Double.isFinite(target)) {
            return;
        }
        boolean usableDt = Double.isFinite(dt) && dt >= 0.0;
        double effectiveDt = usableDt ? dt : 0.0;
        boolean isFirstUpdate = !hasUpdate;

        double error = target - state;

        // Zero-target deadband: when commanded to stop and the wheel is
        // already within tolerance of stopped, cut power instead of
        // servoing to exactly zero. Without this, the feedback terms
        // (kP/kD from Ziegler-Nichols, tuned at speed) amplify encoder
        // velocity noise into full-scale power oscillation at standstill
        // (verified by simulation: RMS output ~0.73, peak +/-1.0, 116
        // sign flips / 200 steps at target 0 with modest noise, the
        // derivative term dominating). The wheel still brakes normally
        // from speed (|state| > tolerance); the deadband only engages
        // once it is nearly stopped, where coasting the last few
        // ticks/sec to zero is harmless. Integral and derivative state
        // are cleared so no stale term kicks in when a nonzero target
        // resumes.
        if (target == 0.0 && Math.abs(state) <= constants.tolerance) {
            // Keep the debug scale honest even though no power is
            // applied: without this it kept whatever value the last
            // spinning cycle computed, so telemetry at standstill
            // showed a stale battery scale.
            appliedVoltageScale = computeFeedforwardScale();
            output = 0.0;
            integralSum = 0.0;
            filteredDerivative = 0.0;
            lastTarget = target;
            lastError = error;
            hasUpdate = true;
            return;
        }

        // Feedforward divided by measured voltage; feedback scaled by
        // nominal/measured so loop gain is voltage-invariant. Both use
        // the same divisor decision (see class Javadoc): when
        // compensation is off, scale is 1.0 and feedbackScale must stay
        // 1.0 too (gains are power units); when compensation is on,
        // scale = 1/divisor, so nominal * scale = nominal/divisor,
        // which is nominal/measured for a valid reading and exactly
        // 1.0 on the no-reading fallback (divisor = nominal).
        double scale = computeFeedforwardScale();
        appliedVoltageScale = scale;
        double feedbackScale = constants.voltageCompensation
                ? constants.nominalVoltage * scale
                : 1.0;

        double feedforward = 0.0;
        if (target != 0.0) {
            // Static friction follows the commanded direction, never the
            // measured direction (which would chatter at standstill).
            feedforward += Math.signum(target) * Math.abs(constants.kS) * scale;
        }
        feedforward += constants.kV * target * scale;

        // Setpoint acceleration: rate of change of the velocity setpoint.
        double targetAcceleration = 0.0;
        if (!isFirstUpdate && effectiveDt > 0.0) {
            targetAcceleration = Math.max(
                    -MAX_TARGET_ACCELERATION_TICKS_PER_SEC_SQ,
                    Math.min(MAX_TARGET_ACCELERATION_TICKS_PER_SEC_SQ,
                            (target - lastTarget) / effectiveDt));
        }
        feedforward += constants.kA * targetAcceleration * scale;

        // Integral, with clamping and saturation-aware anti-windup.
        // The pre-cycle sum is kept so accumulation can be discarded if
        // this cycle's output saturates in the direction of the error.
        double integralBefore = integralSum;
        if (!isFirstUpdate && effectiveDt > 0.0) {
            integralSum += error * effectiveDt;
            if (Math.abs(integralSum) > constants.integralLimit) {
                integralSum = Math.copySign(constants.integralLimit, integralSum);
            }
        }

        // Derivative of error, first-order low-pass filtered.
        double rawDerivative = 0.0;
        if (!isFirstUpdate && effectiveDt > 0.0) {
            rawDerivative = (error - lastError) / effectiveDt;
        }
        if (isFirstUpdate) {
            filteredDerivative = 0.0;
        } else if (effectiveDt > 0.0) {
            double alpha = effectiveDt / (DERIVATIVE_FILTER_TAU_SECONDS + effectiveDt);
            filteredDerivative += alpha * (rawDerivative - filteredDerivative);
        }

        double feedback = feedbackScale * (constants.kP * error
                + constants.kI * integralSum
                + constants.kD * filteredDerivative);

        double unsaturated = feedforward + feedback;
        double clamped = Math.max(-1.0, Math.min(1.0, unsaturated));
        if (clamped != unsaturated && Math.signum(error) == Math.signum(clamped) && clamped != 0.0) {
            // Saturated and the error would push further the same way:
            // discard this cycle's integral accumulation.
            integralSum = integralBefore;
            feedback = feedbackScale * (constants.kP * error
                    + constants.kI * integralSum
                    + constants.kD * filteredDerivative);
            clamped = Math.max(-1.0, Math.min(1.0, feedforward + feedback));
        }
        output = clamped;

        lastTarget = target;
        lastError = error;
        hasUpdate = true;
    }

    @Override
    public void update(Double state) {
        long now = clock.nowNanos();
        double dt;
        if (lastTime == -1) {
            // First call (or just after reset): baseline only, no elapsed time.
            dt = 0.0;
        } else {
            dt = (now - lastTime) / 1e9;
        }
        lastTime = now;
        update(state, dt);
    }

    /**
     * Scale applied to the feedforward terms. Compensation on: stored
     * constants are volts, so the scale is {@code 1 / divisor} where
     * the divisor is the fresh measured voltage clamped into the
     * compensation window when the reading is finite and positive,
     * else the nominal voltage (no-reading fallback). Compensation
     * off: 1.0 (constants are already in power units).
     */
    private double computeFeedforwardScale() {
        if (!constants.voltageCompensation) {
            return 1.0;
        }
        double divisor = constants.nominalVoltage;
        if (voltageSupplier != null) {
            double measured;
            try {
                measured = voltageSupplier.getAsDouble();
            } catch (RuntimeException e) {
                measured = Double.NaN;
            }
            if (Double.isFinite(measured) && measured > 0.0) {
                divisor = compensationDivisor(measured, constants.nominalVoltage);
            }
        }
        return 1.0 / divisor;
    }

    /**
     * Divisor for a finite positive battery reading: the reading
     * clamped into {@code [MIN_VALID_COMPENSATION_RATIO,
     * MAX_VALID_COMPENSATION_RATIO] * nominal}. Clamping, not
     * rejecting: a real 14.5 V fresh pack or 8.5 V sag is compensated
     * as 14.4 V / 9.0 V (within 1% / 6%), instead of jumping to the
     * nominal divisor (21% / 29% off) the moment it leaves the window.
     */
    static double compensationDivisor(double measuredVolts, double nominalVolts) {
        double lo = Constants.Shooter.SmartFlywheel.MIN_VALID_COMPENSATION_RATIO * nominalVolts;
        double hi = Constants.Shooter.SmartFlywheel.MAX_VALID_COMPENSATION_RATIO * nominalVolts;
        return Math.max(lo, Math.min(hi, measuredVolts));
    }

    public double lastError() {
        return lastError;
    }

    @Override
    public void reset() {
        hasUpdate = false;
        integralSum = 0.0;
        lastError = 0.0;
        filteredDerivative = 0.0;
        lastTime = -1;
        lastTarget = 0.0;
        output = 0.0;
        appliedVoltageScale = 1.0;
        // target is intentionally left unchanged, matching sibling controllers.
    }

    @Override
    public void setTarget(Double target) {
        this.target = Objects.requireNonNull(target, "target must not be null");
    }

    @Override
    public Double getTarget() {
        return target;
    }

    @Override
    public Double getOutput() {
        return output;
    }

    @Override
    public boolean atTarget() {
        if (!hasUpdate) {
            return false;
        }
        return atTarget(lastError);
    }

    public boolean atTarget(double error) {
        return Math.abs(error) <= constants.tolerance;
    }
}
