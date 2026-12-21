package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.rmsftc.utils.Clock;
import static org.firstinspires.ftc.teamcode.pedro.procedures.ShooterPIDSVATuner.FlywheelPhase.elapsedSeconds;

import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.util.autotune.NominalVoltageTracker;
import org.firstinspires.ftc.teamcode.util.autotune.RelayTuner;
import org.firstinspires.ftc.teamcode.util.autotune.SvaFit;
import org.firstinspires.ftc.teamcode.util.autotune.VelocityFilter;
import org.firstinspires.ftc.teamcode.util.autotune.ZieglerNichols;
import org.firstinspires.ftc.teamcode.util.control.DoubleFlywheelFullVelocityConstants;
import org.firstinspires.ftc.teamcode.util.control.DoubleFlywheelFullVelocityController;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Function;

/**
 * PIDSVA tuner for one or two shooter flywheels. With a single motor it
 * behaves exactly like the original single-motor tuner; with two motors
 * (main + counter roller) it runs both at the same time through the same
 * algorithm and reports a set of constants for each.
 *
 * <p>Phases, in order: (0a) manual spin direction, (0b) power direction
 * check, (1) breakaway probe for a preliminary kS, (2) relay test for
 * Ku/Tu and the PID candidates, (3) quasistatic stepped holds for kS/kV,
 * (4) dynamic trapezoid ramps for kA, (5) a three-parameter least-squares
 * fit of kS/kV/kA per motor, and (6) live validation of the
 * Ziegler-Nichols candidates in order 2 (no overshoot) -&gt; 3 -&gt; 4,
 * the first passing candidate winning per motor.
 *
 * <p>Direction signs are measured, not configured: the two setup OpModes
 * at the front of the Procedure find them per motor (manual spin for the
 * desired direction, +0.3 spin for the power direction), so the phases
 * work regardless of encoder wiring or whether getVelocity() is
 * direction-adjusted. A wrong hand-spin direction is harmless: the fit
 * is invariant to flipping both the recorded power and velocity signs.
 *
 * <p>Dual-motor notes: both wheels spin together in every powered phase
 * (same power profile / velocity profile / target), each with its own
 * preliminary controller, relay tuner, samples, fit, and validation
 * candidates. The manual-spin setup tracks both wheels' peaks in one
 * OpMode (spin the main by hand, then the counter roller by hand, then
 * stop it); the power-direction check spins both at +0.3 at once.
 * Validation picks each motor's first passing candidate independently,
 * so the two motors can end up on different candidates.
 *
 * <p>Nominal voltage is the voltage while tuning: measured at the
 * start of the first powered phase, sampled in every phase loop, and
 * averaged at the end. That average is the nominalVoltage in the
 * reported constants (no nominal input, no hardcoded 12.0 except as
 * the no-valid-reading fallback). Phases that need a nominal mid-run
 * use the running average so far; per-sample fit volts stay
 * per-sample. Start/end/min/max are reported so sag is visible.
 */
public class ShooterPIDSVATuner extends Procedure {

    // TODO-USER-CONSTANTS: confirm every default below against the actual
    // motor, shot table, and safe relay amplitude before first use.
    static final double DEFAULT_TICKS_PER_REV_FALLBACK = 28.0;
    static final double DEFAULT_TARGET_RPM = 2875.0;
    static final double DEFAULT_RELAY_AMPLITUDE = 0.9;
    static final double DEFAULT_HYSTERESIS_RPM = 30.0;
    static final double DEFAULT_RELAY_TIMEOUT_SECONDS = 15.0;
    static final double DEFAULT_FEEDFORWARD_SETTLE_SECONDS = 1.5;
    // Nominal fallback only, when no valid voltage is ever measured;
    // normally nominal is the averaged voltage while tuning.
    static final double DEFAULT_NOMINAL_VOLTAGE = NominalVoltageTracker.FALLBACK_VOLTS;
    static final double DEFAULT_TOLERANCE_TICKS_PER_SEC = 30.0;
    static final double DEFAULT_INTEGRAL_LIMIT_TICKS = 1000.0;
    static final double DERIVATIVE_FILTER_TAU_SECONDS = 0.04;
    static final double VELOCITY_FILTER_TAU_SECONDS = 0.04;
    static final double OVERSPEED_MARGIN_TICKS_PER_SEC = 300.0;

    /** One flywheel to tune: a name for labels/results and the motor supplier. */
    public static final class MotorSpec {
        public final String name;
        public final Function<HardwareMap, DcMotorEx> supplier;

        public MotorSpec(String name, Function<HardwareMap, DcMotorEx> supplier) {
            if (name == null || supplier == null) {
                throw new IllegalArgumentException("MotorSpec name and supplier must not be null.");
            }
            this.name = name;
            this.supplier = supplier;
        }
    }

    /** A motor being tuned: its spec plus the per-run direction signs and the opened motor. */
    static final class MotorChannel {
        final String name;
        final Function<HardwareMap, DcMotorEx> supplier;
        int desiredVelocitySign;
        int powerVelocitySign;
        DcMotorEx motor;

        MotorChannel(MotorSpec spec) {
            this.name = spec.name;
            this.supplier = spec.supplier;
        }
    }

    private final List<MotorChannel> channels;
    private final double ticksPerRev;

    /** Single-motor tuner (keeps the original behaviour and result keys). */
    public ShooterPIDSVATuner(Function<HardwareMap, DcMotorEx> shooterMotorSupplier, double ticksPerRev) {
        this(List.of(new MotorSpec("", shooterMotorSupplier)), ticksPerRev);
    }

    /** Multi-motor tuner: tunes every listed motor at the same time, same algorithm. */
    public ShooterPIDSVATuner(List<MotorSpec> motorSpecs, double ticksPerRev) {
        super("Shooter PIDSVA Tuner", "Tunes PIDSVA values for the shooter");
        if (motorSpecs == null || motorSpecs.isEmpty()) {
            throw new IllegalArgumentException("At least one motor is required.");
        }
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0.0) {
            throw new IllegalArgumentException("ticksPerRev must be finite and > 0.");
        }
        this.channels = new ArrayList<>();
        for (MotorSpec spec : motorSpecs) {
            if (spec == null) {
                throw new IllegalArgumentException("MotorSpec must not be null.");
            }
            this.channels.add(new MotorChannel(spec));
        }
        this.ticksPerRev = ticksPerRev;
    }

    /** True when more than one motor is being tuned (result keys are then prefixed per motor). */
    boolean isDual() {
        return channels.size() > 1;
    }

    /** Result key: unprefixed for a single motor, "name.key" for a dual run. */
    String key(MotorChannel channel, String base) {
        return isDual() ? channel.name + "." + base : base;
    }

    @Override
    public void run() throws InterruptedException {
        Inputs inputs = inputs("Tuning Inputs", "Inputs for the autotuner");
        Inputs.NumberField<Double> relayAmplitude = inputs.d("Relay Amplitude (bang-bang output magnitude)")
                .min(0.0).max(1.0).withDefault(DEFAULT_RELAY_AMPLITUDE);
        Inputs.NumberField<Integer> cyclesToCollect = inputs.i("Number of Oscillations (Cycles) to Collect")
                .min(4).withDefault(6);
        Inputs.NumberField<Integer> cyclesToIgnore = inputs.i("Number of Oscillations (Cycles) to Ignore")
                .min(0).withDefault(2);
        Inputs.NumberField<Double> relayTestTimeoutSecs = inputs.d("Relay Test Timeout (seconds)")
                .min(1.0).withDefault(DEFAULT_RELAY_TIMEOUT_SECONDS);
        Inputs.NumberField<Integer> targetRpm = inputs.i("Target RPM")
                .min(1).withDefault((int) DEFAULT_TARGET_RPM);
        Inputs.NumberField<Double> velocityHysteresisRpm = inputs.d("Velocity Hysteresis (Deadband) (RPM)")
                .min(0.0).withDefault(DEFAULT_HYSTERESIS_RPM);
        Inputs.StringField feedforwardTestPowers = inputs.s("Feedforward Test Powers (comma-separated)")
                .withDefault("0.15,0.25,0.35,0.50,0.75,0.95");
        Inputs.NumberField<Double> feedforwardSettleTimeSecs = inputs.d("Feedforward Settle Time (seconds)")
                .min(0.0).withDefault(DEFAULT_FEEDFORWARD_SETTLE_SECONDS);
        Inputs.Field<Boolean> tuneIntegralTerm = inputs.b("Tune Integral Term").withDefault(false);
        Inputs.Field<Boolean> voltageCompensation = inputs.b("Voltage compensation").withDefault(true);
        // No nominal-voltage input: nominal IS the averaged voltage
        // while tuning (NominalVoltageTracker), measured from the
        // first powered phase to the end of validation.

        awaitInputs(inputs);

        // Defensive re-validation: Inputs validation failure is fatal to
        // the whole session with no re-prompt (Checkpoint finding C6),
        // so re-check here and abort visibly rather than starting a phase
        // with a bad value.
        double relayAmp = relayAmplitude.get();
        int collect = cyclesToCollect.get();
        int ignore = cyclesToIgnore.get();
        double relayTimeout = relayTestTimeoutSecs.get();
        int targetRpmValue = targetRpm.get();
        double hysteresisRpm = velocityHysteresisRpm.get();
        double settleSecs = feedforwardSettleTimeSecs.get();
        boolean tuneIntegral = tuneIntegralTerm.get();
        boolean voltageOn = voltageCompensation.get();
        NominalVoltageTracker nominalTracker = new NominalVoltageTracker();
        // Direction signs are measured, not configured: the two setup
        // OpModes at the front of the Procedure find them (manual spin
        // for the desired direction, +0.3 spin for the power
        // direction). There is no "Reversed" input -- a manual reversal
        // flag only invited sign errors, spinning the wheel opposite
        // to the direction the operator wants and corrupting the
        // dynamic-phase fit into "kS materially negative".
        List<Double> ffPowers;
        try {
            ffPowers = parseFeedforwardPowers(feedforwardTestPowers.get());
        } catch (IllegalArgumentException e) {
            abort("Invalid feedforward test powers: " + e.getMessage());
            return;
        }
        if (!(relayAmp > 0.0 && relayAmp <= 1.0) || collect < 4 || ignore < 0
                || relayTimeout <= 0.0 || targetRpmValue <= 0 || hysteresisRpm <= 0.0
                || settleSecs <= 0.0 || ffPowers.isEmpty()) {
            abort("Invalid tuning inputs; check relay amplitude, cycles, target RPM, hysteresis, and settle time.");
            return;
        }
        // Relay default choice (documented): 0.9 is kept as the default
        // because it is the TuningConfig placeholder the user asked to
        // model on, and it is overridable from this input. It is
        // aggressive for a first run (typical flywheel range 0.5-0.7);
        // above 0.7 the confirmation screen below says so explicitly,
        // so the operator must acknowledge it before any phase spins.
        String safetyWarning = relayAmp > 0.7
                ? " WARNING: relay amplitude " + relayAmp + " is aggressive (typical flywheel range 0.5-0.7). Consider stopping and lowering it for a first run."
                : "";

        String motorWord = isDual() ? "both flywheels" : "the flywheel";
        String spinWord = isDual()
                ? "First spin the main flywheel BY HAND in the direction you want it to shoot, then spin the counter roller BY HAND in its shoot direction, then STOP that OpMode (like the Pinpoint encoder direction test) -- the motors are unpowered for that step. "
                : "First you will spin the wheel BY HAND in the direction you want it to shoot, then STOP that OpMode (like the Pinpoint encoder direction test) -- the motor is unpowered for that step. ";
        confirmation("Flywheel tuning",
                "Are you ready to start tuning " + motorWord + "? "
                        + spinWord
                        + "After that the powered phases run: no balls may be loaded. Keep hands clear of the flywheel and confirm the area is clear. "
                        + "The wheel will spin at up to the target RPM and reverse briefly during the relay test."
                        + safetyWarning);

        double targetTicksPerSec = rpmToTicksPerSec(targetRpmValue);
        double hysteresisTicksPerSec = rpmToTicksPerSec(hysteresisRpm);

        // Setup OpMode 1 of 2: manual spin -- the operator spins each
        // wheel by hand in its desired shoot direction, then stops the
        // OpMode. Returns the velocity sign per motor.
        List<Integer> desiredSigns = runOpMode(new ManualSpinPhase(channels));
        if (desiredSigns == null) {
            abort("Manual spin ended without a direction for every motor. Spin each flywheel by hand in the direction you want it to shoot, then STOP the OpMode, and try again.");
            return;
        }
        for (int i = 0; i < channels.size(); i++) {
            channels.get(i).desiredVelocitySign = desiredSigns.get(i);
        }

        // Setup OpMode 2 of 2: brief +0.3 spin -- learns which velocity
        // sign a positive power produces per motor, so the phases know
        // which raw power sign drives each wheel in its desired direction.
        List<Integer> powerSigns = runOpMode(new PowerDirectionPhase(channels));
        if (powerSigns == null) {
            abort("Power direction check ended without a result for every motor. A wheel did not move at +0.3 power; check the motor and try again.");
            return;
        }
        for (int i = 0; i < channels.size(); i++) {
            channels.get(i).powerVelocitySign = powerSigns.get(i);
        }
        for (MotorChannel ch : channels) {
            result(key(ch, "desired velocity sign (manual spin)"), Integer.toString(ch.desiredVelocitySign));
            result(key(ch, "power velocity sign (+0.3 power)"), Integer.toString(ch.powerVelocitySign));
        }

        // Phase 1: breakaway probe for kS, per motor. Each result
        // carries the measured battery voltage at breakaway so the
        // preliminary kS uses real volts, not the nominal input.
        List<BreakawayResult> breakaways = runOpMode(new BreakawayPhase(
                channels, ticksPerRev, voltageOn, nominalTracker));
        if (breakaways == null) {
            abort("Breakaway phase ended without a result. A wheel did not break away or the phase was stopped. Try again.");
            return;
        }
        for (int i = 0; i < channels.size(); i++) {
            if (breakaways.get(i) == null) {
                abort("Breakaway phase: motor '" + channels.get(i).name + "' did not break away. Try again.");
                return;
            }
        }

        // Phase 2: relay test for PID, per motor.
        List<RelayTuner.Result> relayResults = runOpMode(new RelayPhase(
                channels, ticksPerRev, voltageOn, nominalTracker,
                targetTicksPerSec, relayAmp, hysteresisTicksPerSec, collect, ignore, relayTimeout));
        if (relayResults == null) {
            abort("Relay phase ended without a result. No Ku/Tu issued. Adjust relay amplitude, hysteresis, or target RPM and try again.");
            return;
        }
        for (int i = 0; i < channels.size(); i++) {
            RelayTuner.Result r = relayResults.get(i);
            if (r == null || !r.success) {
                String detail = r == null ? "no result returned"
                        : r.failure + ": " + r.failureDetail;
                abort("Relay phase failed for motor '" + channels.get(i).name + "' (" + detail + "). No Ku/Tu issued. Adjust relay amplitude, hysteresis, or target RPM and try again.");
                return;
            }
        }

        // Phase 3: quasistatic stepped holds for kS/kV, per motor.
        List<List<SvaFit.Sample>> quasistaticSamples = runOpMode(new QuasistaticPhase(
                channels, ticksPerRev, voltageOn, nominalTracker, ffPowers, settleSecs));
        if (quasistaticSamples == null) {
            abort("Quasistatic phase ended without usable samples. Try again.");
            return;
        }
        for (int i = 0; i < channels.size(); i++) {
            if (quasistaticSamples.get(i) == null || quasistaticSamples.get(i).isEmpty()) {
                abort("Quasistatic phase ended without usable samples for motor '" + channels.get(i).name + "'. Try again.");
                return;
            }
        }

        // Preliminary kS/kV per motor (breakaway + quasistatic line,
        // intercept fixed at kS) so the dynamic phase can follow a
        // velocity profile.
        List<Double> preliminaryKs = new ArrayList<>();
        List<Double> preliminaryKv = new ArrayList<>();
        for (int i = 0; i < channels.size(); i++) {
            double[] preliminary = preliminaryKsKv(quasistaticSamples.get(i), breakaways.get(i).power,
                    breakaways.get(i).batteryVoltage, voltageOn, nominalTracker.nominalVolts());
            preliminaryKs.add(preliminary[0]);
            preliminaryKv.add(preliminary[1]);
        }

        // Phase 4: dynamic trapezoid ramps for kA, per motor, following
        // a velocity profile with the preliminary controller.
        List<List<SvaFit.Sample>> dynamicSamples = runOpMode(new DynamicPhase(
                channels, ticksPerRev, voltageOn, nominalTracker,
                preliminaryKs, preliminaryKv, relayResults, tuneIntegral));
        if (dynamicSamples == null) {
            abort("Dynamic phase ended without usable samples. Try again.");
            return;
        }
        for (int i = 0; i < channels.size(); i++) {
            if (dynamicSamples.get(i) == null || dynamicSamples.get(i).isEmpty()) {
                abort("Dynamic phase ended without usable samples for motor '" + channels.get(i).name + "'. Try again.");
                return;
            }
        }

        // Fit per motor (pure math, no hardware). Samples are combined
        // with quasistatic weighting (see combineWeighted): ~9 settled
        // quasistatic means must not be drowned by hundreds of
        // closed-loop dynamic loop samples.
        List<SvaFit.FitResult> fits = new ArrayList<>();
        List<Double> quasistaticWeights = new ArrayList<>();
        for (int i = 0; i < channels.size(); i++) {
            quasistaticWeights.add(quasistaticWeightEach(quasistaticSamples.get(i), dynamicSamples.get(i)));
            List<SvaFit.Sample> allSamples = combineWeighted(quasistaticSamples.get(i), dynamicSamples.get(i));
            SvaFit.FitResult fit = SvaFit.fit(allSamples, voltageOn);
            if (!fit.accepted) {
                abort("SVA fit rejected for motor '" + channels.get(i).name + "': " + fit.rejectReason + " Re-run the missing phase; no constants are reported.");
                return;
            }
            if (fit.kARejected) {
                abort("SVA fit rejected the dynamic phase for motor '" + channels.get(i).name + "' (kA materially negative). kA is not reported; re-run the dynamic phase.");
                return;
            }
            fits.add(fit);
        }

        // Holding-power cross-check per motor, against the quasistatic
        // level nearest the target.
        List<String> holdChecks = new ArrayList<>();
        for (int i = 0; i < channels.size(); i++) {
            holdChecks.add(holdingPowerCheck(quasistaticSamples.get(i), fits.get(i), targetTicksPerSec, voltageOn));
        }

        // Candidates and validation, in order 2 -> 3 -> 4, per motor.
        // Each motor picks its first passing candidate independently.
        List<List<ZieglerNichols.Candidate>> candidatesPerMotor = new ArrayList<>();
        for (int i = 0; i < channels.size(); i++) {
            candidatesPerMotor.add(ZieglerNichols.computeCandidates(relayResults.get(i).ku, relayResults.get(i).tuSeconds, tuneIntegral));
        }
        int[] tryOrder = new int[]{2, 3, 4};
        List<ZieglerNichols.Candidate> chosenCandidates = new ArrayList<>();
        List<DoubleFlywheelFullVelocityConstants> chosenConstantsList = new ArrayList<>();
        List<ValidationResult> chosenValidations = new ArrayList<>();
        List<Boolean> passedFlags = new ArrayList<>();
        List<ValidationResult> firstValidations = new ArrayList<>();
        for (int i = 0; i < channels.size(); i++) {
            chosenCandidates.add(null);
            chosenConstantsList.add(null);
            chosenValidations.add(null);
            passedFlags.add(false);
            firstValidations.add(null);
        }
        for (int round = 0; round < tryOrder.length; round++) {
            int index = tryOrder[round];
            boolean anyUnpassed = false;
            for (int i = 0; i < channels.size(); i++) {
                if (!passedFlags.get(i)) {
                    anyUnpassed = true;
                    break;
                }
            }
            if (!anyUnpassed) {
                break;
            }
            // Constants for this round: the candidate at this index for
            // motors still unpassed, the already-chosen constants for
            // motors that passed (they spin along; their result is ignored).
            List<DoubleFlywheelFullVelocityConstants> roundConstants = new ArrayList<>();
            for (int i = 0; i < channels.size(); i++) {
                if (passedFlags.get(i)) {
                    roundConstants.add(chosenConstantsList.get(i));
                } else {
                    roundConstants.add(buildConstants(
                            candidatesPerMotor.get(i).get(index), fits.get(i), targetTicksPerSec,
                            tuneIntegral, voltageOn, nominalTracker.nominalVolts()));
                }
            }
            List<ValidationResult> roundResults = runOpMode(new ValidationPhase(
                    channels, ticksPerRev, voltageOn, nominalTracker,
                    roundConstants, targetTicksPerSec,
                    "candidate " + candidatesPerMotor.get(0).get(index).label));
            if (roundResults == null) {
                abort("Validation phase ended without a result for candidate index " + index + ". Try again.");
                return;
            }
            for (int i = 0; i < channels.size(); i++) {
                if (passedFlags.get(i)) {
                    continue;
                }
                ValidationResult validation = roundResults.get(i);
                if (validation == null) {
                    abort("Validation phase ended without a result for motor '" + channels.get(i).name + "' at candidate index " + index + ". Try again.");
                    return;
                }
                if (round == 0) {
                    firstValidations.set(i, validation);
                }
                if (validation.passed) {
                    chosenCandidates.set(i, candidatesPerMotor.get(i).get(index));
                    chosenConstantsList.set(i, roundConstants.get(i));
                    chosenValidations.set(i, validation);
                    passedFlags.set(i, true);
                }
            }
        }
        // Fallback for motors that never passed: the first tried candidate
        // (index 2) with its validation result, matching the single-motor tuner.
        for (int i = 0; i < channels.size(); i++) {
            if (!passedFlags.get(i)) {
                chosenCandidates.set(i, candidatesPerMotor.get(i).get(tryOrder[0]));
                chosenConstantsList.set(i, buildConstants(
                        candidatesPerMotor.get(i).get(tryOrder[0]), fits.get(i), targetTicksPerSec,
                        tuneIntegral, voltageOn, nominalTracker.nominalVolts()));
                chosenValidations.set(i, firstValidations.get(i));
            }
            if (chosenCandidates.get(i) == null || chosenConstantsList.get(i) == null || chosenValidations.get(i) == null) {
                abort("Validation produced no candidate for motor '" + channels.get(i).name + "'. No constants are reported.");
                return;
            }
        }

        // Nominal voltage is final only now: the average over the whole
        // tuning run. Rebuild the chosen constants with it so the pasted
        // nominalVoltage is the voltage the gains were tuned at (gains
        // themselves are power/volt units and do not change).
        double nominalVolts = nominalTracker.nominalVolts();
        for (int i = 0; i < channels.size(); i++) {
            chosenConstantsList.set(i, buildConstants(
                    chosenCandidates.get(i), fits.get(i), targetTicksPerSec,
                    tuneIntegral, voltageOn, nominalVolts));
        }

        // Results per motor: always at least two entries (Checkpoint finding C5).
        // Every value reported here was measured or fitted; nothing is a
        // placeholder or dummy (the MotorPIDVelocityTuner lesson).
        for (int i = 0; i < channels.size(); i++) {
            MotorChannel ch = channels.get(i);
            DoubleFlywheelFullVelocityConstants constants = chosenConstantsList.get(i);
            SvaFit.FitResult fit = fits.get(i);
            RelayTuner.Result relayResult = relayResults.get(i);
            ValidationResult validation = chosenValidations.get(i);
            result(key(ch, "kP"), format(constants.kP));
            result(key(ch, "kI"), format(constants.kI));
            result(key(ch, "kD"), format(constants.kD));
            result(key(ch, "kS"), format(constants.kS));
            result(key(ch, "kV"), format(constants.kV));
            result(key(ch, "kA"), format(constants.kA));
            result(key(ch, "tolerance (ticks/sec)"), format(constants.tolerance));
            result(key(ch, "integralLimit (ticks)"), format(constants.integralLimit));
            result(key(ch, "voltageCompensation"), Boolean.toString(voltageOn));
            result(key(ch, "nominalVoltage (V, avg while tuning)"), format(nominalVolts));
            result(key(ch, "nominalVoltageProvenance"), nominalTracker.summary()
                    + (nominalTracker.usedFallback()
                            ? " WARNING: no valid voltage measured" : ""));
            result(key(ch, "fitUnits"), fit.fittedInVolts ? "volts" : "power");
            result(key(ch, "Ku"), format(relayResult.ku));
            result(key(ch, "Tu (s)"), format(relayResult.tuSeconds));
            result(key(ch, "relayOscillationAmplitude"), format(relayResult.amplitudeTicksPerSec));
            result(key(ch, "relayPeriodCv"), format(relayResult.periodCv));
            result(key(ch, "relayAmplitudeCv"), format(relayResult.amplitudeCv));
            result(key(ch, "relaySwitches"), Integer.toString(relayResult.switchCount));
            result(key(ch, "relayDiscardedCycles"), Integer.toString(relayResult.discardedCycleCount));
            result(key(ch, "relayWarnings"), relayResult.warnings.isEmpty() ? "none" : String.join("; ", relayResult.warnings));
            result(key(ch, "breakawayPower"), format(breakaways.get(i).power));
            result(key(ch, "breakawayVoltage (V, measured; NaN = nominal used)"), format(breakaways.get(i).batteryVoltage));
            result(key(ch, "preliminaryKs"), format(preliminaryKs.get(i)));
            result(key(ch, "preliminaryKv"), format(preliminaryKv.get(i)));
            result(key(ch, "fitRmse"), format(fit.rmse));
            result(key(ch, "fitRSquared"), format(fit.rSquared));
            result(key(ch, "fitScaledCondition"), format(fit.scaledConditionNumber));
            result(key(ch, "fitSamplesUsed"), Integer.toString(fit.samplesUsed));
            result(key(ch, "fitSamplesExcluded"), Integer.toString(fit.samplesExcluded));
            result(key(ch, "fitWarnings"), fit.warnings.isEmpty() ? "none" : String.join("; ", fit.warnings));
            result(key(ch, "fitRmseByPhase"), formatRmseByPhase(fit));
            result(key(ch, "quasistaticSamples"), Integer.toString(quasistaticSamples.get(i).size()));
            result(key(ch, "dynamicSamples"), Integer.toString(dynamicSamples.get(i).size()));
            result(key(ch, "quasistaticWeightEach"), format(quasistaticWeights.get(i)));
            result(key(ch, "holdCheck"), holdChecks.get(i));
            result(key(ch, "targetRpm"), Integer.toString(targetRpmValue));
            result(key(ch, "ticksPerRev"), format(ticksPerRev));
            result(key(ch, "chosenCandidate"), chosenCandidates.get(i).label);
            result(key(ch, "validationPassed"), Boolean.toString(validation.passed));
            result(key(ch, "validationSpinUpSeconds"), format(validation.spinUpSeconds));
            result(key(ch, "validationOvershootFraction"), format(validation.overshootFraction));
            result(key(ch, "validationSettleSeconds"), format(validation.settleSeconds));
            result(key(ch, "validationSteadyMeanError"), format(validation.steadyMeanErrorTicksPerSec));
            result(key(ch, "validationSteadyStd"), format(validation.steadyStdTicksPerSec));
            result(key(ch, "validationGates"), validation.gateDetail.isEmpty() ? "all passed" : String.join("; ", validation.gateDetail));
        }

        code(Language.JAVA, generatedConstantsCode(chosenConstantsList, relayResults, fits, targetRpmValue, voltageOn, nominalTracker));
    }

    // ------------------------------------------------------------------
    // Helpers (Procedure boundary: RPM <-> ticks/sec, parsing, reporting)
    // ------------------------------------------------------------------

    double rpmToTicksPerSec(double rpm) {
        return rpm * ticksPerRev / 60.0;
    }

    static double ticksPerSecToRpm(double ticksPerSec, double ticksPerRev) {
        return ticksPerSec * 60.0 / ticksPerRev;
    }

    static List<Double> parseFeedforwardPowers(String raw) {
        if (raw == null || raw.trim().isEmpty()) {
            throw new IllegalArgumentException("feedforward test powers must not be empty.");
        }
        List<Double> powers = new ArrayList<>();
        for (String part : raw.split(",")) {
            String trimmed = part.trim();
            if (trimmed.isEmpty()) {
                continue;
            }
            double power;
            try {
                power = Double.parseDouble(trimmed);
            } catch (NumberFormatException e) {
                throw new IllegalArgumentException("'" + trimmed + "' is not a number.", e);
            }
            if (!Double.isFinite(power) || power <= 0.0 || power > 1.0) {
                throw new IllegalArgumentException("power " + power + " must be in (0, 1].");
            }
            powers.add(power);
        }
        if (powers.isEmpty()) {
            throw new IllegalArgumentException("no usable powers parsed.");
        }
        return powers;
    }

    /**
     * Preliminary kS (from breakaway) and kV (quasistatic line,
     * intercept fixed at kS), in fitted units. The breakaway power is
     * converted with the battery voltage measured at breakaway when
     * available (finite and positive), falling back to the nominal
     * voltage input only when no valid reading was recorded -- using
     * nominal volts on a sagging battery misstates kS by the sag
     * fraction.
     */
    static double[] preliminaryKsKv(List<SvaFit.Sample> quasistaticSamples, double breakawayPower,
                                    double breakawayVoltage, boolean voltageOn, double nominalVolts) {
        double volts = Double.isFinite(breakawayVoltage) && breakawayVoltage > 0.0
                ? breakawayVoltage : nominalVolts;
        double kS = voltageOn ? breakawayPower * volts : breakawayPower;
        double sumVv = 0.0;
        double sumYv = 0.0;
        for (SvaFit.Sample s : quasistaticSamples) {
            double y = voltageOn ? s.power * s.batteryVoltage : s.power;
            sumVv += s.velocityTicksPerSec * s.velocityTicksPerSec;
            sumYv += (y - kS) * s.velocityTicksPerSec;
        }
        double kV = sumVv > 0.0 ? sumYv / sumVv : 0.0;
        return new double[]{kS, kV};
    }

    /**
     * Weight given to each usable quasistatic sample so the
     * quasistatic phase and the dynamic phase carry equal total
     * weight in the fit:
     *
     * <pre>w_q = (sum of weights of usable dynamic samples)
     *       / (number of usable quasistatic samples)</pre>
     *
     * Dynamic samples keep their recorded weight (1.0 as recorded by
     * {@link DynamicPhase}), so with the usual counts (~9 quasistatic
     * means vs ~500 dynamic loop samples before decimation) each
     * quasistatic mean counts as much as ~55 dynamic samples and the
     * two phases contribute 50/50. "Usable" mirrors the main
     * {@link SvaFit#fit} exclusions (finite values, |v| &gt;= 50,
     * |power| &lt; 0.99 saturated samples excluded, positive weight)
     * so the totals stay equal after the fit drops saturated/rest
     * samples. Returns 1.0 when either phase has no usable samples
     * (the fit then rejects or proceeds unweighted, as before).
     */
    static double quasistaticWeightEach(List<SvaFit.Sample> quasistaticSamples,
                                        List<SvaFit.Sample> dynamicSamples) {
        int usableQuasistatic = 0;
        for (SvaFit.Sample s : quasistaticSamples) {
            if (isUsableForWeighting(s)) {
                usableQuasistatic++;
            }
        }
        double dynamicTotalWeight = 0.0;
        for (SvaFit.Sample s : dynamicSamples) {
            if (isUsableForWeighting(s)) {
                dynamicTotalWeight += s.weight;
            }
        }
        if (usableQuasistatic == 0 || dynamicTotalWeight <= 0.0) {
            return 1.0;
        }
        return dynamicTotalWeight / usableQuasistatic;
    }

    /** Mirrors the main SvaFit exclusions, for weighting totals only. */
    private static boolean isUsableForWeighting(SvaFit.Sample s) {
        return s != null && Double.isFinite(s.velocityTicksPerSec)
                && Double.isFinite(s.accelerationTicksPerSecSq) && Double.isFinite(s.power)
                && Double.isFinite(s.weight) && s.weight > 0.0
                && Math.abs(s.velocityTicksPerSec) >= 50.0
                && Math.abs(s.power) < 0.99;
    }

    /**
     * Combines quasistatic + dynamic samples for the fit, re-creating
     * each usable quasistatic sample with weight
     * {@link #quasistaticWeightEach} (dynamic samples pass through
     * unchanged). See that method for the exact formula and why:
     * unweighted, hundreds of closed-loop dynamic samples dominate
     * the ~9 settled quasistatic means that identify kS/kV.
     */
    static List<SvaFit.Sample> combineWeighted(List<SvaFit.Sample> quasistaticSamples,
                                               List<SvaFit.Sample> dynamicSamples) {
        double weightEach = quasistaticWeightEach(quasistaticSamples, dynamicSamples);
        List<SvaFit.Sample> all = new ArrayList<>();
        for (SvaFit.Sample s : quasistaticSamples) {
            if (isUsableForWeighting(s)) {
                all.add(new SvaFit.Sample(s.velocityTicksPerSec, s.accelerationTicksPerSecSq,
                        s.power, s.batteryVoltage, s.phase, weightEach));
            } else {
                all.add(s);
            }
        }
        all.addAll(dynamicSamples);
        return all;
    }

    /** Per-phase weighted RMSE as "phase=value, ..." for result reporting. */
    static String formatRmseByPhase(SvaFit.FitResult fit) {
        if (fit.rmseByPhase.isEmpty()) {
            return "none";
        }
        List<String> parts = new ArrayList<>();
        fit.rmseByPhase.forEach((phase, rmse) -> parts.add(phase + "=" + format(rmse)));
        return String.join(", ", parts);
    }

    /** Holding-power cross-check: fitted holding power at the target vs the measured quasistatic level nearest the target. */
    static String holdingPowerCheck(List<SvaFit.Sample> quasistaticSamples, SvaFit.FitResult fit,
                                    double targetTicksPerSec, boolean voltageOn) {
        SvaFit.Sample nearest = null;
        double nearestDiff = Double.POSITIVE_INFINITY;
        for (SvaFit.Sample s : quasistaticSamples) {
            double diff = Math.abs(s.velocityTicksPerSec - targetTicksPerSec);
            if (diff < nearestDiff) {
                nearestDiff = diff;
                nearest = s;
            }
        }
        if (nearest == null) {
            return "no quasistatic level recorded";
        }
        double fittedHolding = fit.kS + fit.kV * targetTicksPerSec;
        double measuredHolding = voltageOn ? nearest.power * nearest.batteryVoltage : nearest.power;
        double diff = Math.abs(fittedHolding - measuredHolding);
        double limit = voltageOn ? 1.2 : 0.10;
        String verdict = diff < limit ? "OK" : "HOLD_MISMATCH warning: difference exceeds " + limit + (voltageOn ? " V" : " power");
        return verdict + " (fitted " + format(fittedHolding) + ", measured " + format(measuredHolding) + ")";
    }

    static DoubleFlywheelFullVelocityConstants buildConstants(ZieglerNichols.Candidate candidate,
                                                              SvaFit.FitResult fit, double targetTicksPerSec,
                                                              boolean tuneIntegral, boolean voltageOn,
                                                              double nominalVolts) {
        double kI = tuneIntegral ? candidate.kI : 0.0;
        double integralLimit = kI != 0.0 ? 0.25 / Math.abs(kI) : DEFAULT_INTEGRAL_LIMIT_TICKS;
        double tolerance = Math.max(DEFAULT_TOLERANCE_TICKS_PER_SEC, 0.02 * targetTicksPerSec);
        return new DoubleFlywheelFullVelocityConstants(
                candidate.kP, kI, candidate.kD,
                fit.kS, fit.kV, fit.kA,
                tolerance, integralLimit,
                voltageOn, nominalVolts);
    }

    static String format(double value) {
        if (!Double.isFinite(value)) {
            return "NaN";
        }
        return String.format(Locale.US, "%.6g", value);
    }

    /** Generated constants for every tuned motor, one block per motor. */
    String generatedConstantsCode(List<DoubleFlywheelFullVelocityConstants> constantsList,
                                  List<RelayTuner.Result> relayResults, List<SvaFit.FitResult> fits,
                                  int targetRpm, boolean voltageOn,
                                  NominalVoltageTracker nominalTracker) {
        StringBuilder sb = new StringBuilder();
        sb.append("// Generated by the Shooter PIDSVA Tuner (Pedro AutoTune Procedure).\n");
        sb.append("// Target: ").append(targetRpm).append(" RPM.\n");
        sb.append("// ").append(nominalTracker.summary()).append("\n");
        sb.append("// Constants are valid at that nominal; voltage compensation scales away from it.\n");
        for (int i = 0; i < channels.size(); i++) {
            MotorChannel ch = channels.get(i);
            DoubleFlywheelFullVelocityConstants constants = constantsList.get(i);
            RelayTuner.Result relayResult = relayResults.get(i);
            SvaFit.FitResult fit = fits.get(i);
            String label = isDual() ? ch.name : "shooter";
            sb.append("// ---- ").append(label).append(" ----\n");
            sb.append("// Ku=").append(format(relayResult.ku));
            sb.append(", Tu=").append(format(relayResult.tuSeconds)).append(" s.\n");
            sb.append("// SVA fit: RMSE=").append(format(fit.rmse));
            sb.append(fit.fittedInVolts ? " V" : " power");
            sb.append(", R^2=").append(format(fit.rSquared));
            sb.append(", samples=").append(fit.samplesUsed).append(".\n");
            if (!fit.warnings.isEmpty()) {
                sb.append("// Fit warnings: ").append(String.join("; ", fit.warnings)).append("\n");
            }
            sb.append("// kS/kV/kA are in ").append(fit.fittedInVolts ? "volts" : "power units");
            sb.append(" (voltage compensation ").append(voltageOn ? "ON" : "OFF").append(").\n");
            sb.append("// TODO-USER-CONSTANTS: verify ticksPerRev and the shot table before use.\n");
            sb.append("DoubleFlywheelFullVelocityConstants ").append(isDual() ? ch.name + "Constants" : "constants");
            sb.append(" = new DoubleFlywheelFullVelocityConstants(\n");
            sb.append("        ").append(format(constants.kP)).append(",  // kP\n");
            sb.append("        ").append(format(constants.kI)).append(",  // kI\n");
            sb.append("        ").append(format(constants.kD)).append(",  // kD\n");
            sb.append("        ").append(format(constants.kS)).append(",  // kS\n");
            sb.append("        ").append(format(constants.kV)).append(",  // kV\n");
            sb.append("        ").append(format(constants.kA)).append(",  // kA\n");
            sb.append("        ").append(format(constants.tolerance)).append(",  // tolerance (ticks/sec)\n");
            sb.append("        ").append(format(constants.integralLimit)).append(",  // integralLimit (ticks)\n");
            sb.append("        ").append(constants.voltageCompensation).append(",  // voltageCompensation\n");
            sb.append("        ").append(format(constants.nominalVoltage)).append("); // nominalVoltage (V)\n");
        }
        return sb.toString();
    }

    // ------------------------------------------------------------------
    // Shared phase infrastructure
    // ------------------------------------------------------------------

    /**
     * Shared phase base. Subclasses implement the test loop; this base
     * owns motor setup (RUN_WITHOUT_ENCODER, FLOAT), sign conversion
     * for the two direction signs measured by the setup OpModes
     * (desiredVelocitySign, powerVelocitySign), voltage reads, and
     * the stop-on-every-exit contract. Phases return null when
     * stopped without usable data.
     */
    abstract static class FlywheelPhase<Result> extends TuningOpMode<Result> {
        final List<MotorChannel> channels;
        final double ticksPerRev;
        // Direction signs, measured once per tuner run by the two setup
        // OpModes at the front of the Procedure (ManualSpinPhase and
        // PowerDirectionPhase) and shared by every phase after them:
        // desiredVelocitySign is the velocity sign for the spin
        // direction the operator wants (found by spinning the wheel by
        // hand); powerVelocitySign is the velocity sign that a positive
        // raw power produces (found by a brief +0.3 spin). Positive
        // effective power always spins the wheel in the desired
        // direction, and a positive recorded velocity always means the
        // desired direction -- regardless of encoder wiring or whether
        // getVelocity() is direction-adjusted. That is what keeps the
        // SVA fit from seeing opposite-sign (power, velocity) data and
        // rejecting with "kS materially negative" / "kV is not
        // positive".
        final boolean voltageCompensation;
        /** Shared across every phase of one tuner run; sampled in readBatteryVoltage(). */
        final NominalVoltageTracker nominalTracker;

        FlywheelPhase(String name, String description,
                      List<MotorChannel> channels, double ticksPerRev,
                      boolean voltageCompensation, NominalVoltageTracker nominalTracker) {
            super(name, description, true);
            this.channels = channels;
            this.ticksPerRev = ticksPerRev;
            this.voltageCompensation = voltageCompensation;
            this.nominalTracker = nominalTracker;
        }

        /**
         * Nominal so far: running average of voltage while tuning
         * (fallback 12.0 until the first valid reading). The final
         * average over the whole run is what gets pasted.
         */
        double nominalVoltage() {
            return nominalTracker.nominalVolts();
        }

        /** Opens every channel's motor (RUN_WITHOUT_ENCODER, FLOAT, power 0). */
        List<DcMotorEx> openMotors() {
            List<DcMotorEx> motors = new ArrayList<>();
            for (MotorChannel ch : channels) {
                DcMotorEx motor = ch.supplier.apply(hardwareMap);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                motor.setPower(0.0);
                ch.motor = motor;
                motors.add(motor);
            }
            return motors;
        }

        /** Stops every channel's motor. */
        void stopMotors() {
            for (MotorChannel ch : channels) {
                if (ch.motor != null) {
                    ch.motor.setPower(0.0);
                }
            }
        }

        /**
         * Effective (forward-positive) power: positive always spins
         * the wheel in the desired direction. The raw power applied to
         * the motor is the effective power times
         * desiredVelocitySign * powerVelocitySign: since a raw power
         * of sign s gives a velocity of sign s * powerVelocitySign,
         * applying s = desiredVelocitySign * powerVelocitySign gives
         * a velocity of sign desiredVelocitySign, which is the
         * direction the operator wants.
         */
        void applyPower(MotorChannel channel, double effectivePower) {
            channel.motor.setPower(effectivePower * channel.desiredVelocitySign * channel.powerVelocitySign);
        }

        /**
         * Effective (forward-positive) velocity in ticks/sec: positive
         * always means spinning in the desired direction.
         */
        double readVelocity(MotorChannel channel) {
            return channel.motor.getVelocity() * channel.desiredVelocitySign;
        }

        /**
         * Best available battery voltage, or NaN when no valid sensor
         * reading exists. Every read also samples the nominal tracker,
         * so nominal averages the whole tuning run.
         */
        double readBatteryVoltage() {
            double best = Double.NaN;
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double v = sensor.getVoltage();
                if (Double.isFinite(v) && v > 0.0 && (Double.isNaN(best) || v < best)) {
                    best = v;
                }
            }
            nominalTracker.sample(best);
            return best;
        }

        static double elapsedSeconds(long startNano) {
            return (Clock.SYSTEM.nowNanos() - startNano) / 1e9;
        }

        void report(String label, Object value) {
            telemetry.addData(label, value);
        }
    }

    /**
     * Setup OpMode 1 of 2 (runs first, before any powered phase): the
     * operator spins each flywheel BY HAND in the direction they want
     * it to spin for shooting, then STOPS the OpMode -- the same
     * "you stop it" flow as the Pinpoint tuner forward/strafe encoder
     * direction tests. The motors are never powered here; this only
     * reads the velocity encoders. Returns the velocity sign (+1 or
     * -1) per motor, or null when a wheel was never spun fast enough
     * to tell. For a dual run, spin the main wheel, then the counter
     * roller, then stop the OpMode; both peaks are tracked at once.
     */
    static final class ManualSpinPhase extends TuningOpMode<List<Integer>> {
        static final double MOTION_THRESHOLD_TICKS_PER_SEC = 50.0;
        final List<MotorChannel> channels;

        ManualSpinPhase(List<MotorChannel> channels) {
            super("Manual Spin Direction", "Spin each flywheel BY HAND in the direction you want it to shoot, then STOP the OpMode.", true);
            this.channels = channels;
        }

        @Override
        protected List<Integer> runTuningOpMode() throws InterruptedException {
            waitForStart();
            List<DcMotorEx> motors = new ArrayList<>();
            for (MotorChannel ch : channels) {
                DcMotorEx motor = ch.supplier.apply(hardwareMap);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                motor.setPower(0.0);
                ch.motor = motor;
                motors.add(motor);
            }
            try {
                List<Double> peakVelocities = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    peakVelocities.add(0.0);
                }
                while (!isStopRequested()) {
                    for (int i = 0; i < channels.size(); i++) {
                        double velocity = motors.get(i).getVelocity();
                        if (Math.abs(velocity) > Math.abs(peakVelocities.get(i))) {
                            peakVelocities.set(i, velocity);
                        }
                        String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                        telemetry.addData(label + " live velocity (ticks/sec)", "%.0f", velocity);
                        telemetry.addData(label + " peak velocity (ticks/sec)", "%.0f", peakVelocities.get(i));
                        telemetry.addData(label + " detected desired sign",
                                Math.abs(peakVelocities.get(i)) > MOTION_THRESHOLD_TICKS_PER_SEC
                                        ? (peakVelocities.get(i) > 0 ? "+1 (positive velocity)" : "-1 (negative velocity)")
                                        : "not yet -- spin it faster");
                    }
                    telemetry.addData("Spin each wheel by hand (desired shoot direction), then STOP", "");
                    telemetry.update();
                    sleep(50);
                }
                // Stopped by the operator: each peak velocity's sign is
                // that motor's desired direction.
                List<Integer> signs = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    double peak = peakVelocities.get(i);
                    if (Math.abs(peak) <= MOTION_THRESHOLD_TICKS_PER_SEC) {
                        String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                        telemetry.addData("manual spin", "no spin detected for " + label + " (peak " + peak + " ticks/sec); spin the wheel faster and try again");
                        return null;
                    }
                    signs.add(peak > 0 ? 1 : -1);
                }
                for (int i = 0; i < channels.size(); i++) {
                    String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                    telemetry.addData(label + " desired velocity sign (manual spin)", signs.get(i));
                    telemetry.addData(label + " peak velocity (ticks/sec)", peakVelocities.get(i));
                }
                return signs;
            } finally {
                for (DcMotorEx motor : motors) {
                    motor.setPower(0.0);
                }
            }
        }
    }

    /**
     * Setup OpMode 2 of 2 (runs after the manual spin, before any
     * powered phase): spins every wheel briefly at a raw +0.3 power and
     * measures which velocity sign a positive power produces per motor.
     * Returns that sign (+1 or -1) per motor, or null when a wheel
     * never moved enough to tell. Together with the manual spin sign,
     * this tells the phases which raw power sign drives each wheel in
     * the direction the operator wants.
     */
    static final class PowerDirectionPhase extends TuningOpMode<List<Integer>> {
        static final double TEST_POWER = 0.3;
        static final double MOTION_THRESHOLD_TICKS_PER_SEC = 50.0;
        static final double TIMEOUT_SECONDS = 2.0;
        final List<MotorChannel> channels;

        PowerDirectionPhase(List<MotorChannel> channels) {
            super("Power Direction Check", "Brief +0.3 spin to learn which velocity sign positive power gives. No balls loaded.", true);
            this.channels = channels;
        }

        @Override
        protected List<Integer> runTuningOpMode() throws InterruptedException {
            waitForStart();
            List<DcMotorEx> motors = new ArrayList<>();
            for (MotorChannel ch : channels) {
                DcMotorEx motor = ch.supplier.apply(hardwareMap);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                motor.setPower(0.0);
                ch.motor = motor;
                motors.add(motor);
            }
            try {
                // Raw +0.3 on every motor at once, bypassing any sign
                // conversion: the raw power-to-velocity relationship is
                // what is measured.
                for (DcMotorEx motor : motors) {
                    motor.setPower(TEST_POWER);
                }
                long start = Clock.SYSTEM.nowNanos();
                List<Double> velocities = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    velocities.add(0.0);
                }
                while (!isStopRequested() && elapsedSeconds(start) < TIMEOUT_SECONDS) {
                    sleep(50);
                    boolean allMoved = true;
                    for (int i = 0; i < channels.size(); i++) {
                        double velocity = motors.get(i).getVelocity();
                        velocities.set(i, velocity);
                        String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                        telemetry.addData(label + " live velocity (ticks/sec)", "%.0f", velocity);
                        if (Math.abs(velocity) <= MOTION_THRESHOLD_TICKS_PER_SEC) {
                            allMoved = false;
                        }
                    }
                    telemetry.addData("Testing +0.3 power...", "");
                    telemetry.update();
                    if (allMoved) {
                        break;
                    }
                }
                for (DcMotorEx motor : motors) {
                    motor.setPower(0.0);
                }
                List<Integer> signs = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    double velocity = velocities.get(i);
                    if (Math.abs(velocity) <= MOTION_THRESHOLD_TICKS_PER_SEC) {
                        String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                        telemetry.addData("power direction check", label + " did not move (velocity " + velocity + " ticks/sec at +0.3); check the motor and try again");
                        return null;
                    }
                    signs.add(velocity > 0 ? 1 : -1);
                }
                for (int i = 0; i < channels.size(); i++) {
                    String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                    telemetry.addData(label + " power velocity sign (+0.3 power)", signs.get(i));
                    telemetry.addData(label + " velocity at +0.3 (ticks/sec)", velocities.get(i));
                }
                return signs;
            } finally {
                for (DcMotorEx motor : motors) {
                    motor.setPower(0.0);
                }
            }
        }
    }

    /** Breakaway outcome per motor: power at first sustained motion and the battery voltage measured then (NaN when no valid reading). */
    static final class BreakawayResult {
        final double power;
        final double batteryVoltage;

        BreakawayResult(double power, double batteryVoltage) {
            this.power = power;
            this.batteryVoltage = batteryVoltage;
        }
    }

    /** Breakaway probe: slow ramp 0 -> 0.35 over 6 s; power at first sustained motion (with measured battery voltage) is the result, per motor. */
    static final class BreakawayPhase extends FlywheelPhase<List<BreakawayResult>> {
        static final double RAMP_SECONDS = 6.0;
        static final double PEAK_POWER = 0.35;
        static final double MOTION_THRESHOLD_TICKS_PER_SEC = 50.0;
        static final double MOTION_SUSTAIN_SECONDS = 0.2;
        static final double TIMEOUT_SECONDS = 10.0;

        BreakawayPhase(List<MotorChannel> channels, double ticksPerRev,
                       boolean voltageCompensation, NominalVoltageTracker nominalTracker) {
            super("Breakaway Probe", "Slow ramp to find breakaway power (kS). No balls loaded.",
                    channels, ticksPerRev, voltageCompensation, nominalTracker);
        }

        @Override
        protected List<BreakawayResult> runTuningOpMode() throws InterruptedException {
            waitForStart();
            List<DcMotorEx> motors = openMotors();
            try {
                List<VelocityFilter> filters = new ArrayList<>();
                List<BreakawayResult> breakawayPowers = new ArrayList<>();
                List<Long> motionStarts = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    filters.add(new VelocityFilter(VELOCITY_FILTER_TAU_SECONDS));
                    breakawayPowers.add(null);
                    motionStarts.add(-1L);
                }
                long start = Clock.SYSTEM.nowNanos();
                long previous = start;
                while (!isStopRequested()) {
                    long now = Clock.SYSTEM.nowNanos();
                    double dt = Math.max((now - previous) / 1e9, 1e-3);
                    previous = now;
                    double elapsed = elapsedSeconds(start);
                    if (elapsed > TIMEOUT_SECONDS) {
                        break;
                    }
                    double power = PEAK_POWER * Math.min(1.0, elapsed / RAMP_SECONDS);
                    boolean allFound = true;
                    for (int i = 0; i < channels.size(); i++) {
                        if (breakawayPowers.get(i) != null) {
                            continue;
                        }
                        allFound = false;
                        applyPower(channels.get(i), power);
                        double velocity = filters.get(i).update(readVelocity(channels.get(i)), dt);
                        String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                        report(label + " power", power);
                        report(label + " velocity (ticks/s)", velocity);
                        if (velocity > MOTION_THRESHOLD_TICKS_PER_SEC) {
                            if (motionStarts.get(i) < 0) {
                                motionStarts.set(i, Clock.SYSTEM.nowNanos());
                            } else if ((Clock.SYSTEM.nowNanos() - motionStarts.get(i)) / 1e9 >= MOTION_SUSTAIN_SECONDS) {
                                double vBatt = readBatteryVoltage();
                                breakawayPowers.set(i, new BreakawayResult(power,
                                        Double.isFinite(vBatt) && vBatt > 0.0 ? vBatt : Double.NaN));
                            }
                        } else {
                            motionStarts.set(i, -1L);
                        }
                    }
                    telemetry.update();
                    if (allFound) {
                        break;
                    }
                    sleep(10);
                }
                return breakawayPowers;
            } finally {
                stopMotors();
            }
        }
    }

    /** Relay test: bang-bang relay around the target, with corrected per-interval extrema bookkeeping, per motor. */
    static final class RelayPhase extends FlywheelPhase<List<RelayTuner.Result>> {
        private final double targetTicksPerSec;
        private final double relayAmplitude;
        private final double hysteresisTicksPerSec;
        private final int cyclesToCollect;
        private final int cyclesToIgnore;
        private final double timeoutSeconds;

        RelayPhase(List<MotorChannel> channels, double ticksPerRev,
                   boolean voltageCompensation, NominalVoltageTracker nominalTracker,
                   double targetTicksPerSec, double relayAmplitude, double hysteresisTicksPerSec,
                   int cyclesToCollect, int cyclesToIgnore, double timeoutSeconds) {
            super("Relay Test", "Bang-bang relay test for Ku/Tu. No balls loaded; the wheel oscillates around the target.",
                    channels, ticksPerRev, voltageCompensation, nominalTracker);
            this.targetTicksPerSec = targetTicksPerSec;
            this.relayAmplitude = relayAmplitude;
            this.hysteresisTicksPerSec = hysteresisTicksPerSec;
            this.cyclesToCollect = cyclesToCollect;
            this.cyclesToIgnore = cyclesToIgnore;
            this.timeoutSeconds = timeoutSeconds;
        }

        @Override
        protected List<RelayTuner.Result> runTuningOpMode() throws InterruptedException {
            waitForStart();
            List<DcMotorEx> motors = openMotors();
            try {
                List<RelayTuner> tuners = new ArrayList<>();
                List<VelocityFilter> filters = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    tuners.add(new RelayTuner(targetTicksPerSec, relayAmplitude, hysteresisTicksPerSec,
                            cyclesToCollect, cyclesToIgnore, timeoutSeconds, 3.0));
                    filters.add(new VelocityFilter(VELOCITY_FILTER_TAU_SECONDS));
                }
                long start = Clock.SYSTEM.nowNanos();
                long previous = start;
                while (!isStopRequested()) {
                    long now = Clock.SYSTEM.nowNanos();
                    double dt = (now - previous) / 1e9;
                    previous = now;
                    double elapsed = (now - start) / 1e9;
                    boolean allFinished = true;
                    for (int i = 0; i < channels.size(); i++) {
                        double velocity = filters.get(i).update(readVelocity(channels.get(i)), Math.max(dt, 1e-3));
                        double power = tuners.get(i).update(velocity, elapsed);
                        if (power > 1.0) {
                            power = 1.0;
                        } else if (power < 0.0) {
                            power = 0.0;
                        }
                        applyPower(channels.get(i), power);
                        String label = channels.size() > 1 ? channels.get(i).name : "wheel";
                        report(label + " target (ticks/s)", targetTicksPerSec);
                        report(label + " velocity (ticks/s)", velocity);
                        report(label + " power", power);
                        report(label + " switches", tuners.get(i).getSwitchCount());
                        if (!tuners.get(i).isFinished()) {
                            allFinished = false;
                        }
                    }
                    report("battery (V)", readBatteryVoltage());
                    telemetry.update();
                    if (allFinished) {
                        break;
                    }
                    sleep(5);
                }
                List<RelayTuner.Result> results = new ArrayList<>();
                for (RelayTuner tuner : tuners) {
                    results.add(tuner.computeResult());
                }
                return results;
            } finally {
                stopMotors();
            }
        }
    }

    /** Quasistatic stepped holds: one settled mean sample per power level (plus a descending re-check), per motor. */
    static final class QuasistaticPhase extends FlywheelPhase<List<List<SvaFit.Sample>>> {
        private final List<Double> powers;
        private final double settleSeconds;

        QuasistaticPhase(List<MotorChannel> channels, double ticksPerRev,
                         boolean voltageCompensation, NominalVoltageTracker nominalTracker,
                         List<Double> powers, double settleSeconds) {
            super("Quasistatic Ramp", "Stepped power holds for kS/kV. No balls loaded.",
                    channels, ticksPerRev, voltageCompensation, nominalTracker);
            this.powers = new ArrayList<>(powers);
            this.settleSeconds = settleSeconds;
        }

        @Override
        protected List<List<SvaFit.Sample>> runTuningOpMode() throws InterruptedException {
            waitForStart();
            List<DcMotorEx> motors = openMotors();
            try {
                List<List<SvaFit.Sample>> allSamples = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    allSamples.add(new ArrayList<>());
                }
                // Ascending sweep, then a descending re-check of the upper levels.
                List<Double> levels = new ArrayList<>(powers);
                int[] descending = new int[]{powers.size() - 2, powers.size() - 3, powers.size() - 4};
                for (int idx : descending) {
                    if (idx >= 0 && idx < powers.size()) {
                        levels.add(powers.get(idx));
                    }
                }
                for (int i = 0; i < levels.size(); i++) {
                    double power = levels.get(i);
                    String phaseLabel = i < powers.size() ? "quasistatic" : "quasistatic-descending";
                    List<VelocityFilter> filters = new ArrayList<>();
                    List<List<Double>> windowVelocities = new ArrayList<>();
                    List<List<Double>> windowVoltages = new ArrayList<>();
                    for (int c = 0; c < channels.size(); c++) {
                        filters.add(new VelocityFilter(VELOCITY_FILTER_TAU_SECONDS));
                        windowVelocities.add(new ArrayList<>());
                        windowVoltages.add(new ArrayList<>());
                    }
                    long start = Clock.SYSTEM.nowNanos();
                    long previous = start;
                    while (!isStopRequested()) {
                        long now = Clock.SYSTEM.nowNanos();
                        double dt = Math.max((now - previous) / 1e9, 1e-3);
                        previous = now;
                        double elapsed = (now - start) / 1e9;
                        if (elapsed >= settleSeconds) {
                            break;
                        }
                        for (int c = 0; c < channels.size(); c++) {
                            applyPower(channels.get(c), power);
                            double velocity = filters.get(c).update(readVelocity(channels.get(c)), dt);
                            if (elapsed >= settleSeconds - 0.5) {
                                windowVelocities.get(c).add(velocity);
                                double vBatt = readBatteryVoltage();
                                if (Double.isFinite(vBatt) && vBatt > 0.0) {
                                    windowVoltages.get(c).add(vBatt);
                                }
                            }
                        }
                        report("power", power);
                        telemetry.update();
                        sleep(10);
                    }
                    if (isStopRequested()) {
                        break;
                    }
                    for (int c = 0; c < channels.size(); c++) {
                        List<Double> window = windowVelocities.get(c);
                        if (window.isEmpty()) {
                            continue;
                        }
                        double mean = 0.0;
                        for (double v : window) {
                            mean += v;
                        }
                        mean /= window.size();
                        double variance = 0.0;
                        for (double v : window) {
                            variance += (v - mean) * (v - mean);
                        }
                        double std = Math.sqrt(variance / window.size());
                        double meanVoltage = nominalVoltage();
                        if (!windowVoltages.get(c).isEmpty()) {
                            double sum = 0.0;
                            for (double v : windowVoltages.get(c)) {
                                sum += v;
                            }
                            meanVoltage = sum / windowVoltages.get(c).size();
                        }
                        // Valid only if the wheel is actually moving and settled.
                        if (mean > 50.0 && std < 0.05 * mean) {
                            allSamples.get(c).add(new SvaFit.Sample(mean, 0.0, power, meanVoltage, phaseLabel));
                        } else {
                            String label = channels.size() > 1 ? channels.get(c).name : "wheel";
                            report(label + " skipped level (unsettled/stalled)", power);
                            telemetry.update();
                        }
                    }
                }
                return allSamples;
            } finally {
                stopMotors();
            }
        }
    }

    /**
     * Dynamic trapezoid ramps: follows a velocity profile with the
     * preliminary controller. The recorded acceleration regressor is
     * the ACTUAL acceleration -- an EMA-filtered derivative (tau
     * {@link #ACCEL_FILTER_TAU_SECONDS}) of the filtered velocity --
     * not the profile acceleration: the wheel lags the profile and
     * the controller saturates, so profile a is not the plant's a and
     * pairing it with recorded power corrupts kA. Ramp-down and rest
     * segments are not recorded (braking under FLOAT/negative power
     * is friction braking, not the driven plant the model describes);
     * only ramp-up and hold segments are characterisation data.
     * Recording is decimated to at most one sample per
     * {@link #RECORD_INTERVAL_SECONDS} per channel so loop-rate
     * samples do not dominate by sheer count/autocorrelation, and
     * the first {@link #SEGMENT_EXCLUSION_SECONDS} after each segment
     * change are excluded while the velocity/accel filters settle.
     */
    static final class DynamicPhase extends FlywheelPhase<List<List<SvaFit.Sample>>> {
        private static final double ACCEL_FILTER_TAU_SECONDS = 0.08;
        private static final double SEGMENT_EXCLUSION_SECONDS = 0.25;
        private static final double RECORD_INTERVAL_SECONDS = 0.05;
        private static final double FAST_ACCEL_TICKS_PER_SEC_SQ = 2000.0;
        private static final double FAST_CEILING_TICKS_PER_SEC = 1000.0;
        private static final double SLOW_ACCEL_TICKS_PER_SEC_SQ = 100.0;
        private static final double SLOW_CEILING_TICKS_PER_SEC = 1200.0;
        private static final int FAST_REPEATS = 3;
        private static final double OVERSPEED_LIMIT_TICKS_PER_SEC = 1600.0;

        private final List<Double> preliminaryKs;
        private final List<Double> preliminaryKv;
        private final List<RelayTuner.Result> relayResults;
        private final boolean tuneIntegral;

        DynamicPhase(List<MotorChannel> channels, double ticksPerRev,
                     boolean voltageCompensation, NominalVoltageTracker nominalTracker,
                     List<Double> preliminaryKs, List<Double> preliminaryKv,
                     List<RelayTuner.Result> relayResults, boolean tuneIntegral) {
            super("Dynamic Ramps", "Trapezoid velocity ramps for kA (actual filtered acceleration is the regressor). No balls loaded.",
                    channels, ticksPerRev, voltageCompensation, nominalTracker);
            this.preliminaryKs = new ArrayList<>(preliminaryKs);
            this.preliminaryKv = new ArrayList<>(preliminaryKv);
            this.relayResults = new ArrayList<>(relayResults);
            this.tuneIntegral = tuneIntegral;
        }

        @Override
        protected List<List<SvaFit.Sample>> runTuningOpMode() throws InterruptedException {
            waitForStart();
            List<DcMotorEx> motors = openMotors();
            try {
                List<DoubleFlywheelFullVelocityController> controllers = new ArrayList<>();
                List<VelocityFilter> filters = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    List<ZieglerNichols.Candidate> candidates =
                            ZieglerNichols.computeCandidates(relayResults.get(i).ku, relayResults.get(i).tuSeconds, tuneIntegral);
                    ZieglerNichols.Candidate candidate = candidates.get(2);
                    double kI = tuneIntegral ? candidate.kI : 0.0;
                    double integralLimit = kI != 0.0 ? 0.25 / Math.abs(kI) : DEFAULT_INTEGRAL_LIMIT_TICKS;
                    DoubleFlywheelFullVelocityConstants preliminary = new DoubleFlywheelFullVelocityConstants(
                            candidate.kP, kI, candidate.kD,
                            preliminaryKs.get(i), preliminaryKv.get(i), 0.0,
                            DEFAULT_TOLERANCE_TICKS_PER_SEC, integralLimit,
                            voltageCompensation, nominalVoltage());
                    DoubleFlywheelFullVelocityController controller =
                            new DoubleFlywheelFullVelocityController(preliminary);
                    controller.setVoltageSupplier(this::readBatteryVoltage);
                    controllers.add(controller);
                    filters.add(new VelocityFilter(VELOCITY_FILTER_TAU_SECONDS));
                }

                // Segment table: duration, start velocity, end velocity, label.
                List<double[]> segments = new ArrayList<>();
                List<String> labels = new ArrayList<>();
                double fastUp = FAST_CEILING_TICKS_PER_SEC / FAST_ACCEL_TICKS_PER_SEC_SQ;
                for (int r = 0; r < FAST_REPEATS; r++) {
                    addSegment(segments, labels, fastUp, 0.0, FAST_CEILING_TICKS_PER_SEC, "fast-ramp-up");
                    addSegment(segments, labels, 1.0, FAST_CEILING_TICKS_PER_SEC, FAST_CEILING_TICKS_PER_SEC, "fast-hold");
                    addSegment(segments, labels, fastUp, FAST_CEILING_TICKS_PER_SEC, 0.0, "fast-ramp-down");
                    addSegment(segments, labels, 0.5, 0.0, 0.0, "fast-rest");
                }
                double slowUp = SLOW_CEILING_TICKS_PER_SEC / SLOW_ACCEL_TICKS_PER_SEC_SQ;
                addSegment(segments, labels, slowUp, 0.0, SLOW_CEILING_TICKS_PER_SEC, "slow-ramp");
                addSegment(segments, labels, 1.0, SLOW_CEILING_TICKS_PER_SEC, SLOW_CEILING_TICKS_PER_SEC, "slow-hold");
                addSegment(segments, labels, fastUp * (SLOW_CEILING_TICKS_PER_SEC / FAST_CEILING_TICKS_PER_SEC),
                        SLOW_CEILING_TICKS_PER_SEC, 0.0, "slow-ramp-down");

                List<List<SvaFit.Sample>> allSamples = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    allSamples.add(new ArrayList<>());
                }
                // Per-channel actual-acceleration state: previous
                // filtered velocity and its EMA-filtered derivative.
                // Updated every loop (including unrecorded ramp-down /
                // rest segments) so the estimate is settled when a
                // recorded segment starts; never reset at segment
                // changes, the exclusion window covers the transient.
                double[] previousVelocity = new double[channels.size()];
                double[] filteredAccel = new double[channels.size()];
                boolean[] accelInitialised = new boolean[channels.size()];
                long[] lastRecordNano = new long[channels.size()];
                boolean[] recordedOnce = new boolean[channels.size()];
                long start = Clock.SYSTEM.nowNanos();
                long previous = start;
                int segmentIndex = 0;
                long segmentStart = start;
                while (!isStopRequested() && segmentIndex < segments.size()) {
                    long now = Clock.SYSTEM.nowNanos();
                    double dt = Math.max((now - previous) / 1e9, 1e-3);
                    previous = now;
                    double[] segment = segments.get(segmentIndex);
                    double segmentElapsed = (now - segmentStart) / 1e9;
                    if (segmentElapsed >= segment[0]) {
                        segmentIndex++;
                        segmentStart = now;
                        continue;
                    }
                    double fraction = segment[0] > 0.0 ? segmentElapsed / segment[0] : 1.0;
                    double profileVelocity = segment[1] + (segment[2] - segment[1]) * fraction;
                    boolean overspeed = false;
                    for (int i = 0; i < channels.size(); i++) {
                        double velocity = filters.get(i).update(readVelocity(channels.get(i)), dt);
                        if (!accelInitialised[i]) {
                            previousVelocity[i] = velocity;
                            filteredAccel[i] = 0.0;
                            accelInitialised[i] = true;
                        } else {
                            double rawAccel = (velocity - previousVelocity[i]) / dt;
                            double alpha = dt / (ACCEL_FILTER_TAU_SECONDS + dt);
                            filteredAccel[i] += alpha * (rawAccel - filteredAccel[i]);
                            previousVelocity[i] = velocity;
                        }
                        controllers.get(i).setTarget(profileVelocity);
                        controllers.get(i).update(velocity, dt);
                        double power = controllers.get(i).getOutput();
                        applyPower(channels.get(i), power);
                        if (velocity > OVERSPEED_LIMIT_TICKS_PER_SEC) {
                            overspeed = true;
                        }
                        // Exclude the first SEGMENT_EXCLUSION_SECONDS
                        // after a segment change: the filtered velocity
                        // and the accel EMA are still settling.
                        // Ramp-down and rest segments are not
                        // characterisation data: the wheel is braking
                        // there (FLOAT / negative controller power,
                        // friction braking), which is not the driven
                        // plant y = kS + kV*v + kA*a describes; rest
                        // samples in simulation move kS from +0.15 to
                        // -0.28. Only ramp-up and hold segments record.
                        // Decimate to RECORD_INTERVAL_SECONDS per
                        // channel. The recorded acceleration is the
                        // actual filtered derivative, never the
                        // profile acceleration.
                        String segmentLabel = labels.get(segmentIndex);
                        boolean recordableSegment = !segmentLabel.contains("ramp-down")
                                && !segmentLabel.contains("rest");
                        boolean decimationOk = !recordedOnce[i]
                                || (now - lastRecordNano[i]) / 1e9 >= RECORD_INTERVAL_SECONDS;
                        if (segmentElapsed >= SEGMENT_EXCLUSION_SECONDS && recordableSegment && decimationOk) {
                            double vBatt = readBatteryVoltage();
                            if (!Double.isFinite(vBatt) || vBatt <= 0.0) {
                                vBatt = nominalVoltage();
                            }
                            allSamples.get(i).add(new SvaFit.Sample(velocity, filteredAccel[i], power, vBatt, segmentLabel));
                            lastRecordNano[i] = now;
                            recordedOnce[i] = true;
                        }
                    }
                    if (overspeed) {
                        report("overspeed abort", "a wheel exceeded " + OVERSPEED_LIMIT_TICKS_PER_SEC + " ticks/sec");
                        telemetry.update();
                        break;
                    }
                    report("target (ticks/s)", profileVelocity);
                    report("segment", labels.get(segmentIndex));
                    telemetry.update();
                    sleep(5);
                }
                return allSamples;
            } finally {
                stopMotors();
            }
        }

        private static void addSegment(List<double[]> segments, List<String> labels,
                                       double duration, double startV, double endV, String label) {
            segments.add(new double[]{duration, startV, endV});
            labels.add(label);
        }
    }

    /** Outcome of one live validation run against the gate set in the math design. */
    static final class ValidationResult {
        final boolean passed;
        final double spinUpSeconds;
        final double overshootFraction;
        final double settleSeconds;
        final double steadyMeanErrorTicksPerSec;
        final double steadyStdTicksPerSec;
        final double steadyMaxExcursionTicksPerSec;
        final int zeroCrossings;
        final List<String> gateDetail;

        ValidationResult(boolean passed, double spinUpSeconds, double overshootFraction,
                         double settleSeconds, double steadyMeanErrorTicksPerSec,
                         double steadyStdTicksPerSec, double steadyMaxExcursionTicksPerSec,
                         int zeroCrossings, List<String> gateDetail) {
            this.passed = passed;
            this.spinUpSeconds = spinUpSeconds;
            this.overshootFraction = overshootFraction;
            this.settleSeconds = settleSeconds;
            this.steadyMeanErrorTicksPerSec = steadyMeanErrorTicksPerSec;
            this.steadyStdTicksPerSec = steadyStdTicksPerSec;
            this.steadyMaxExcursionTicksPerSec = steadyMaxExcursionTicksPerSec;
            this.zeroCrossings = zeroCrossings;
            this.gateDetail = gateDetail;
        }
    }

    /** Live validation: ramp to the target, hold 5 s, ramp down; checks spin-up, overshoot, settle, and steady-state gates, per motor. */
    static final class ValidationPhase extends FlywheelPhase<List<ValidationResult>> {
        private static final double RAMP_ACCEL_TICKS_PER_SEC_SQ = 2000.0;
        private static final double HOLD_SECONDS = 5.0;
        private static final double STEADY_WINDOW_SECONDS = 3.0;

        private final List<DoubleFlywheelFullVelocityConstants> constantsList;
        private final double targetTicksPerSec;
        private final String candidateLabel;

        ValidationPhase(List<MotorChannel> channels, double ticksPerRev,
                        boolean voltageCompensation, NominalVoltageTracker nominalTracker,
                        List<DoubleFlywheelFullVelocityConstants> constantsList, double targetTicksPerSec,
                        String candidateLabel) {
            super("Validation: " + candidateLabel, "Live test of candidate " + candidateLabel + " at the target RPM. No balls loaded.",
                    channels, ticksPerRev, voltageCompensation, nominalTracker);
            this.constantsList = new ArrayList<>(constantsList);
            this.targetTicksPerSec = targetTicksPerSec;
            this.candidateLabel = candidateLabel;
        }

        @Override
        protected List<ValidationResult> runTuningOpMode() throws InterruptedException {
            waitForStart();
            List<DcMotorEx> motors = openMotors();
            try {
                List<DoubleFlywheelFullVelocityController> controllers = new ArrayList<>();
                List<VelocityFilter> filters = new ArrayList<>();
                List<Double> tolerances = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    DoubleFlywheelFullVelocityController controller =
                            new DoubleFlywheelFullVelocityController(constantsList.get(i));
                    controller.setVoltageSupplier(this::readBatteryVoltage);
                    controllers.add(controller);
                    filters.add(new VelocityFilter(VELOCITY_FILTER_TAU_SECONDS));
                    tolerances.add(Math.max(constantsList.get(i).tolerance, 30.0));
                }
                double rampSeconds = targetTicksPerSec / RAMP_ACCEL_TICKS_PER_SEC_SQ;
                double totalSeconds = rampSeconds + HOLD_SECONDS + rampSeconds;

                List<List<Double>> errorsPerMotor = new ArrayList<>();
                List<List<Double>> timesPerMotor = new ArrayList<>();
                List<Double> maxVelocities = new ArrayList<>();
                List<Double> firstBandTimes = new ArrayList<>();
                List<Double> lastOutOfBandTimes = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    errorsPerMotor.add(new ArrayList<>());
                    timesPerMotor.add(new ArrayList<>());
                    maxVelocities.add(0.0);
                    firstBandTimes.add(Double.NaN);
                    lastOutOfBandTimes.add(Double.NaN);
                }
                long start = Clock.SYSTEM.nowNanos();
                long previous = start;
                while (!isStopRequested()) {
                    long now = Clock.SYSTEM.nowNanos();
                    double dt = Math.max((now - previous) / 1e9, 1e-3);
                    previous = now;
                    double elapsed = (now - start) / 1e9;
                    if (elapsed >= totalSeconds) {
                        break;
                    }
                    double profileVelocity;
                    if (elapsed < rampSeconds) {
                        profileVelocity = targetTicksPerSec * (elapsed / rampSeconds);
                    } else if (elapsed < rampSeconds + HOLD_SECONDS) {
                        profileVelocity = targetTicksPerSec;
                    } else {
                        double downElapsed = elapsed - rampSeconds - HOLD_SECONDS;
                        profileVelocity = targetTicksPerSec * Math.max(0.0, 1.0 - downElapsed / rampSeconds);
                    }
                    for (int i = 0; i < channels.size(); i++) {
                        double velocity = filters.get(i).update(readVelocity(channels.get(i)), dt);
                        controllers.get(i).setTarget(profileVelocity);
                        controllers.get(i).update(velocity, dt);
                        applyPower(channels.get(i), controllers.get(i).getOutput());
                        if (velocity > maxVelocities.get(i)) {
                            maxVelocities.set(i, velocity);
                        }
                        if (elapsed >= rampSeconds && elapsed < rampSeconds + HOLD_SECONDS) {
                            double error = targetTicksPerSec - velocity;
                            errorsPerMotor.get(i).add(error);
                            timesPerMotor.get(i).add(elapsed - rampSeconds);
                            if (Math.abs(error) <= tolerances.get(i)) {
                                if (Double.isNaN(firstBandTimes.get(i))) {
                                    firstBandTimes.set(i, elapsed - rampSeconds);
                                }
                            } else {
                                lastOutOfBandTimes.set(i, elapsed - rampSeconds);
                            }
                        }
                    }
                    report("target (ticks/s)", profileVelocity);
                    telemetry.update();
                    sleep(5);
                }
                List<ValidationResult> results = new ArrayList<>();
                for (int i = 0; i < channels.size(); i++) {
                    List<Double> errors = errorsPerMotor.get(i);
                    List<Double> times = timesPerMotor.get(i);
                    double tolerance = tolerances.get(i);
                    double spinUp = Double.isNaN(firstBandTimes.get(i)) ? Double.NaN : firstBandTimes.get(i);
                    double overshoot = targetTicksPerSec > 0.0 ? Math.max(0.0, maxVelocities.get(i) / targetTicksPerSec - 1.0) : Double.NaN;
                    // Settle: 0.5 s of continuous in-band after the last out-of-band sample; NaN if never settled.
                    double settle = Double.NaN;
                    if (!Double.isNaN(lastOutOfBandTimes.get(i))) {
                        settle = lastOutOfBandTimes.get(i) + 0.5;
                        if (settle > HOLD_SECONDS) {
                            settle = Double.NaN;
                        }
                    } else if (!errors.isEmpty()) {
                        settle = 0.0;
                    }
                    // Steady-state window: last STEADY_WINDOW_SECONDS of the hold.
                    List<Double> steadyErrors = new ArrayList<>();
                    for (int j = 0; j < errors.size(); j++) {
                        if (times.get(j) >= HOLD_SECONDS - STEADY_WINDOW_SECONDS) {
                            steadyErrors.add(errors.get(j));
                        }
                    }
                    double meanError = Double.NaN;
                    double std = Double.NaN;
                    double maxExcursion = Double.NaN;
                    if (!steadyErrors.isEmpty()) {
                        double sum = 0.0;
                        for (double e : steadyErrors) {
                            sum += e;
                        }
                        meanError = sum / steadyErrors.size();
                        double variance = 0.0;
                        for (double e : steadyErrors) {
                            variance += (e - meanError) * (e - meanError);
                        }
                        std = Math.sqrt(variance / steadyErrors.size());
                        maxExcursion = 0.0;
                        for (double e : steadyErrors) {
                            maxExcursion = Math.max(maxExcursion, Math.abs(e));
                        }
                    }
                    // Ringing: zero-crossings of the error in the 2 s after settle.
                    int crossings = 0;
                    double settleStart = Double.isNaN(settle) ? 0.0 : settle;
                    Double previousError = null;
                    for (int j = 0; j < errors.size(); j++) {
                        if (times.get(j) >= settleStart && times.get(j) <= settleStart + 2.0) {
                            double e = errors.get(j);
                            if (previousError != null && Math.signum(e) != Math.signum(previousError) && e != 0.0) {
                                crossings++;
                            }
                            previousError = e;
                        }
                    }
                    List<String> gateDetail = new ArrayList<>();
                    boolean passed = true;
                    if (!(spinUp <= 1.5)) {
                        passed = false;
                        gateDetail.add("spin-up " + format(spinUp) + " s exceeds 1.5 s");
                    }
                    if (!(overshoot <= 0.05)) {
                        passed = false;
                        gateDetail.add("overshoot " + format(overshoot) + " exceeds 5%");
                    }
                    if (!(settle <= 2.0)) {
                        passed = false;
                        gateDetail.add("settle " + format(settle) + " s exceeds 2.0 s (or never settled)");
                    }
                    if (!Double.isFinite(meanError) || Math.abs(meanError) > tolerance) {
                        passed = false;
                        gateDetail.add("steady mean error " + format(meanError) + " outside tolerance " + format(tolerance));
                    }
                    if (!(std <= 0.015 * targetTicksPerSec)) {
                        passed = false;
                        gateDetail.add("steady std " + format(std) + " exceeds 1.5% of target");
                    }
                    if (!(maxExcursion <= 0.03 * targetTicksPerSec)) {
                        passed = false;
                        gateDetail.add("max excursion " + format(maxExcursion) + " exceeds 3% of target");
                    }
                    if (crossings > 4) {
                        passed = false;
                        gateDetail.add("ringing: " + crossings + " zero-crossings in 2 s after settle (limit 4)");
                    }
                    results.add(new ValidationResult(passed, spinUp, overshoot, settle, meanError, std,
                            maxExcursion, crossings, gateDetail));
                }
                return results;
            } finally {
                stopMotors();
            }
        }
    }
}
