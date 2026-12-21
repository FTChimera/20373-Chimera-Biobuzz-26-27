package org.firstinspires.ftc.teamcode.robotDev.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.autotune.FlywheelPidDesign;
import org.firstinspires.ftc.teamcode.util.autotune.NominalVoltageTracker;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.AbortReason;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.FitResult;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.MotorSelection;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.RunningStats;
import org.firstinspires.ftc.teamcode.util.autotune.ShooterCharacterization.StepSample;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Stepped open-loop characterization of ONE shooter motor at a time:
 * hold a fixed power, wait for the wheel to settle, record mean
 * velocity + mean battery voltage over the last 0.5 s, step up.
 * Fits {@code appliedVolts = kS + kV * velocity} from the steady
 * steps (quasistatic SysId-style), plus an approximate kA from a
 * from-rest spin-up step (time to 63% of steady velocity = tau,
 * kA &asymp; kV * tau).
 *
 * <p>Why separate motors: the dual-motor tuner runs both wheels
 * together, so each fit can absorb the other wheel's air/bearing
 * interaction and battery sag. Here the other motor is stopped the
 * whole time, even in BOTH_SEQUENTIAL mode.
 *
 * <p><b>NO BALLS in the robot.</b> A ball through the wheels is a
 * load step that ruins the steady samples (and shoots). Dashboard
 * values are read once at Start; edit them during Init. Gamepad1 B
 * aborts the sweep at any time (motors zeroed) and later dismisses
 * the results screen. Full procedure, battery conditions, and
 * acceptance criteria: {@code shooter-sva-procedure.md}.
 *
 * <p>Nominal voltage is the voltage while tuning: measured at the
 * start of each motor's run, sampled throughout, averaged at the
 * end, and pasted as that motor's NOMINAL_VOLTAGE (the PI design is
 * scaled by the same average). Start/end/min/max are reported so
 * sag during the sweep is visible.
 *
 * <p>Directions match production {@code Shooter.java} (main FORWARD,
 * counter REVERSE). {@code getVelocity()} is direction-adjusted, so
 * positive velocity = shoot direction for both motors; a clearly
 * negative velocity under positive power aborts as a sign/wiring
 * fault instead of fitting nonsense.
 */
@Config
@Utility(name = "Shooter Characterization",
        description = "Stepped open-loop kS/kV (+approx kA) fit, one shooter motor at a time. NO BALLS. B aborts.")
public class ShooterCharacterizationOpMode extends LinearOpMode {
    /** Highest sweep power. Default 0.85; hard-capped at 1.0 in code. */
    public static double MAX_POWER = 0.85;
    /** Lowest sweep power (first step). Low steps pin down kS; steps that don't break static friction are excluded from the fit. */
    public static double MIN_POWER = 0.15;
    /** Number of sweep steps, evenly spaced MIN_POWER..MAX_POWER (clamped 3..16). */
    public static int STEP_COUNT = 8;
    /** Seconds held at each step; mean/std are recorded over the last 0.5 s (clamped 1..10). */
    public static double SETTLE_SECONDS = 2.5;
    /** 0 = main only, 1 = counter only, 2 = both, one at a time (default). */
    public static int MOTOR_SELECT = 2;
    /** Run the from-rest spin-up step (approx kA) before each motor's sweep. */
    public static boolean RUN_SPINUP = true;
    /** Spin-up step power, also capped by MAX_POWER. */
    public static double SPINUP_POWER = 0.6;
    /** Overall sweep timeout in seconds, both motors included. */
    public static double OVERALL_TIMEOUT_SECONDS = 180.0;
    /** Closed-loop design bandwidth for model-based PI gains (rad/s). See FlywheelPidDesign. */
    public static double DESIGN_OMEGA_RAD_PER_SEC = FlywheelPidDesign.DEFAULT_OMEGA_N_RAD_PER_SEC;
    /** Closed-loop design damping (1.0 = critically damped). */
    public static double DESIGN_ZETA = FlywheelPidDesign.DEFAULT_ZETA;

    private static final String TAG = "ShooterChar";
    private static final double RECORD_WINDOW_SECONDS = 0.5;
    private static final double SPINUP_HOLD_SECONDS = 3.0;
    private static final double REST_TICKS_PER_SEC = 30.0;
    private static final double REST_WAIT_SECONDS = 6.0;

    private DcMotorEx mainMotor;
    private DcMotorEx counterMotor;
    private final List<MotorResult> results = new ArrayList<>();
    private AbortReason abortReason = AbortReason.NONE;
    /** Tracker of the motor currently being characterized (sampled in every loop). */
    private NominalVoltageTracker activeNominalTracker;
    private long sweepStartNanos;
    private double timeoutSeconds;

    // Config snapshot taken at Start, so dashboard edits mid-sweep
    // cannot change a run halfway through.
    private double maxPower;
    private double[] powers;
    private double settleSeconds;
    private MotorSelection selection;
    private boolean runSpinup;
    private double spinupPower;

    private static final class MotorResult {
        final String name;
        final List<StepSample> steps = new ArrayList<>();
        FitResult fit;
        /** Voltage while tuning this motor; its average becomes NOMINAL_VOLTAGE. */
        final NominalVoltageTracker nominalVoltage = new NominalVoltageTracker();
        double tauSeconds = Double.NaN;
        double spinupSteadyTicksPerSec = Double.NaN;
        String spinupNote = "not run";

        MotorResult(String name) { this.name = name; }

        double approxKa() {
            return fit == null ? Double.NaN
                    : ShooterCharacterization.approxKaFromTau(
                            fit.kVVoltsPerTicksPerSec, tauSeconds);
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        mainMotor = hardwareMap.get(DcMotorEx.class, Constants.Hardware.MAIN_SHOOTER_NAME);
        mainMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        counterMotor = hardwareMap.get(DcMotorEx.class, Constants.Hardware.COUNTER_SHOOTER_NAME);
        counterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx motor : new DcMotorEx[]{mainMotor, counterMotor}) {
            motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            motor.setPower(0);
        }

        // Init: show the (clamped) config live so dashboard edits are
        // visible before Start commits to them.
        while (!isStarted() && !isStopRequested()) {
            showInit();
            sleep(50);
        }
        if (isStopRequested()) return;

        snapshotConfig();
        sweepStartNanos = System.nanoTime();
        RobotLog.ii(TAG, String.format(Locale.US,
                "start selection=%s powers=%s settle=%.2fs spinup=%s@%.2f battery=%.2fV",
                selection, powersToString(), settleSeconds,
                runSpinup, spinupPower, batteryVolts()));
        try {
            if (selection == MotorSelection.MAIN || selection == MotorSelection.BOTH_SEQUENTIAL) {
                characterize("main", mainMotor, counterMotor);
            }
            if (abortReason == AbortReason.NONE
                    && (selection == MotorSelection.COUNTER
                            || selection == MotorSelection.BOTH_SEQUENTIAL)) {
                characterize("counter", counterMotor, mainMotor);
            }
        } finally {
            // Whatever happened — finish, abort, exception — no wheel
            // keeps power after this OpMode lets go of it.
            zeroMotors();
        }
        logSummary();

        if (!isStopRequested()) {
            showResultsUntilDismissed();
        }
    }

    private void snapshotConfig() {
        maxPower = ShooterCharacterization.clampMaxPower(MAX_POWER);
        powers = ShooterCharacterization.stepPowers(MIN_POWER, MAX_POWER, STEP_COUNT);
        settleSeconds = ShooterCharacterization.clampSettleSeconds(SETTLE_SECONDS);
        selection = MotorSelection.fromDashboard(MOTOR_SELECT);
        runSpinup = RUN_SPINUP;
        spinupPower = Math.min(ShooterCharacterization.clampMaxPower(SPINUP_POWER), maxPower);
        timeoutSeconds = Double.isFinite(OVERALL_TIMEOUT_SECONDS) && OVERALL_TIMEOUT_SECONDS > 0
                ? OVERALL_TIMEOUT_SECONDS : 180.0;
    }

    /** One motor: spin-up (approx kA) first from rest, then the ascending power sweep. The other motor stays at 0 throughout. */
    private void characterize(String name, DcMotorEx motor, DcMotorEx other)
            throws InterruptedException {
        MotorResult result = new MotorResult(name);
        results.add(result);
        activeNominalTracker = result.nominalVoltage;
        activeNominalTracker.sample(batteryVolts()); // measured at the start of tuning
        other.setPower(0);
        motor.setPower(0);
        RobotLog.ii(TAG, "motor,start," + name);

        if (runSpinup && spinupPower > 0.05) {
            runSpinup(result, motor);
        }
        if (abortReason != AbortReason.NONE) return;

        for (double power : powers) {
            RunningStats velocity = new RunningStats();
            RunningStats voltage = new RunningStats();
            holdPower(name, motor, power, settleSeconds, velocity, voltage, null, null,
                    "sweep");
            motor.setPower(0);
            if (abortReason != AbortReason.NONE) return;
            StepSample sample = new StepSample(power, velocity.mean(), velocity.stddev(),
                    voltage.mean(), velocity.count());
            result.steps.add(sample);
            RobotLog.ii(TAG, csvLine(name, sample));
        }

        result.fit = ShooterCharacterization.fitKsKv(result.steps);
        RobotLog.ii(TAG, fitLine(result));
        // Let the wheel coast down before the other motor's turn (or
        // the results screen) so nothing is still spinning unpowered.
        waitForRest(name, motor);
    }

    /** From-rest step to a fixed power; tau = time to 63% of the steady velocity. */
    private void runSpinup(MotorResult result, DcMotorEx motor) throws InterruptedException {
        if (!waitForRest(result.name, motor)) {
            result.spinupNote = abortReason != AbortReason.NONE
                    ? "aborted before spin-up"
                    : "skipped: wheel did not come to rest";
            return;
        }
        RunningStats velocity = new RunningStats();
        RunningStats voltage = new RunningStats();
        List<Double> times = new ArrayList<>();
        List<Double> velocities = new ArrayList<>();
        holdPower(result.name, motor, spinupPower, SPINUP_HOLD_SECONDS,
                velocity, voltage, times, velocities, "spinup");
        motor.setPower(0);
        if (abortReason != AbortReason.NONE) {
            result.spinupNote = "aborted during spin-up";
            return;
        }
        result.spinupSteadyTicksPerSec = velocity.mean();
        double threshold = ShooterCharacterization.TAU_FRACTION * velocity.mean();
        result.tauSeconds = ShooterCharacterization.firstCrossingTime(
                toArray(times), toArray(velocities), threshold);
        result.spinupNote = Double.isFinite(result.tauSeconds)
                ? String.format(Locale.US, "tau=%.3fs steady=%.0f ticks/sec @ power %.2f",
                        result.tauSeconds, velocity.mean(), spinupPower)
                : "no 63% crossing recorded (steady="
                        + String.format(Locale.US, "%.0f", velocity.mean()) + " ticks/sec)";
        RobotLog.ii(TAG, "spinup," + result.name + "," + result.spinupNote);
        waitForRest(result.name, motor);
    }

    /**
     * Holds {@code power} for {@code durationSeconds}, sampling every
     * loop. Stats (if given) collect only the last
     * {@link #RECORD_WINDOW_SECONDS}; the spin-up series (if given)
     * collects every sample with its time since the step. Sets
     * {@link #abortReason} and zeroes the motor on any safety trip.
     */
    private void holdPower(String name, DcMotorEx motor, double power, double durationSeconds,
                           RunningStats velocityStats, RunningStats voltageStats,
                           List<Double> seriesTimes, List<Double> seriesVelocities,
                           String phase) throws InterruptedException {
        motor.setPower(power);
        ElapsedTime timer = new ElapsedTime();
        double lastTelemetry = -1;
        while (true) {
            double elapsed = timer.seconds();
            double velocity = motor.getVelocity();
            if (activeNominalTracker != null) activeNominalTracker.sample(batteryVolts());
            AbortReason reason = ShooterCharacterization.checkSafety(
                    velocity, power, overallElapsed(), timeoutSeconds,
                    gamepad1.b, isStopRequested());
            if (reason != AbortReason.NONE) {
                abortReason = reason;
                motor.setPower(0);
                RobotLog.ii(TAG, "abort," + name + "," + phase + "," + reason
                        + String.format(Locale.US, ",velocity=%.0f,power=%.2f", velocity, power));
                return;
            }
            if (seriesTimes != null) {
                seriesTimes.add(elapsed);
                seriesVelocities.add(velocity);
            }
            if (velocityStats != null && elapsed >= durationSeconds - RECORD_WINDOW_SECONDS) {
                velocityStats.add(velocity);
                voltageStats.add(batteryVolts());
            }
            if (elapsed >= durationSeconds) return;
            if (elapsed - lastTelemetry >= 0.1) {
                lastTelemetry = elapsed;
                telemetry.addLine("NO BALLS — characterization running. B aborts.");
                telemetry.addData("Motor / phase", name + " / " + phase);
                telemetry.addData("Power", "%.2f (%.1f / %.1f s)", power, elapsed, durationSeconds);
                telemetry.addData("Velocity (ticks/sec)", "%.0f", velocity);
                telemetry.addData("Battery (V)", "%.2f", batteryVolts());
                telemetry.addData("Other motor", "stopped (single-motor run)");
                telemetry.update();
            }
            sleep(5);
        }
    }

    /** Zeroes the motor and waits for it to coast to rest. False if it never rests or safety trips. */
    private boolean waitForRest(String name, DcMotorEx motor) throws InterruptedException {
        motor.setPower(0);
        ElapsedTime timer = new ElapsedTime();
        while (true) {
            double velocity = motor.getVelocity();
            if (activeNominalTracker != null) activeNominalTracker.sample(batteryVolts());
            AbortReason reason = ShooterCharacterization.checkSafety(
                    velocity, 0.0, overallElapsed(), timeoutSeconds,
                    gamepad1.b, isStopRequested());
            if (reason != AbortReason.NONE) {
                abortReason = reason;
                RobotLog.ii(TAG, "abort," + name + ",waitForRest," + reason);
                return false;
            }
            if (Math.abs(velocity) <= REST_TICKS_PER_SEC) return true;
            if (timer.seconds() >= REST_WAIT_SECONDS) return false;
            telemetry.addLine("NO BALLS — waiting for wheel to stop. B aborts.");
            telemetry.addData("Motor", name);
            telemetry.addData("Velocity (ticks/sec)", "%.0f (rest <= %.0f)", velocity, REST_TICKS_PER_SEC);
            telemetry.update();
            sleep(20);
        }
    }

    private void showInit() {
        double clampedMax = ShooterCharacterization.clampMaxPower(MAX_POWER);
        telemetry.addLine("SHOOTER CHARACTERIZATION — NO BALLS IN THE ROBOT");
        telemetry.addLine("One motor at a time (other stopped). Set values on FTC Dashboard, then Start.");
        telemetry.addLine("Gamepad1 B aborts the sweep and zeroes both motors.");
        telemetry.addData("MOTOR_SELECT", "%d -> %s (0 main, 1 counter, 2 both one-at-a-time)",
                MOTOR_SELECT, MotorSelection.fromDashboard(MOTOR_SELECT));
        telemetry.addData("Powers", powersToString(
                ShooterCharacterization.stepPowers(MIN_POWER, MAX_POWER, STEP_COUNT)));
        telemetry.addData("MAX_POWER", "%.2f (hard cap %.2f)", clampedMax,
                ShooterCharacterization.HARD_MAX_POWER);
        telemetry.addData("SETTLE_SECONDS", "%.2f (record last %.1f s)",
                ShooterCharacterization.clampSettleSeconds(SETTLE_SECONDS), RECORD_WINDOW_SECONDS);
        telemetry.addData("RUN_SPINUP / SPINUP_POWER", RUN_SPINUP + " / "
                + String.format(Locale.US, "%.2f", Math.min(
                        ShooterCharacterization.clampMaxPower(SPINUP_POWER), clampedMax)));
        telemetry.addData("OVERALL_TIMEOUT_SECONDS", OVERALL_TIMEOUT_SECONDS);
        double volts = batteryVolts();
        telemetry.addData("Battery (V)", Double.isFinite(volts)
                ? String.format(Locale.US, "%.2f", volts)
                : "NO VOLTAGE SENSOR READING — fit will have no usable steps");
        telemetry.addData("Current constants main kS/kV/kA", "%.5f / %.8f / %.8f",
                Constants.Shooter.SmartFlywheel.Main.KS,
                Constants.Shooter.SmartFlywheel.Main.KV,
                Constants.Shooter.SmartFlywheel.Main.KA);
        telemetry.addData("Current constants counter kS/kV/kA", "%.5f / %.8f / %.8f",
                Constants.Shooter.SmartFlywheel.Counter.KS,
                Constants.Shooter.SmartFlywheel.Counter.KV,
                Constants.Shooter.SmartFlywheel.Counter.KA);
        telemetry.update();
    }

    private void showResultsUntilDismissed() throws InterruptedException {
        // If B caused the abort it may still be held; wait for release
        // so the results are not dismissed before they are read.
        while (gamepad1.b && opModeIsActive()) sleep(20);
        while (opModeIsActive() && !gamepad1.b) {
            showResults();
            sleep(100);
        }
    }

    private void showResults() {
        telemetry.addLine(abortReason == AbortReason.NONE
                ? "Done. Press B to dismiss. Full CSV in logcat tag " + TAG + "."
                : "ABORTED: " + abortReason + ". Press B to dismiss. Partial CSV in logcat tag " + TAG + ".");
        for (MotorResult result : results) {
            telemetry.addLine("---- " + result.name + " ----");
            for (StepSample s : result.steps) {
                telemetry.addData(String.format(Locale.US, "p=%.2f", s.power),
                        "v=%.0f std=%.0f batt=%.2fV applied=%.2fV %s",
                        s.meanVelocityTicksPerSec, s.stdVelocityTicksPerSec,
                        s.meanVoltage, s.appliedVolts(),
                        s.usableForFit() ? "in fit" : (s.settled ? "excluded (slow/no volts)" : "UNSETTLED excluded"));
            }
            if (result.fit == null) {
                telemetry.addData(result.name + " fit", "not computed (aborted)");
            } else if (result.fit.valid) {
                telemetry.addData(result.name + " kS (V)", "%.5f", result.fit.kSVolts);
                telemetry.addData(result.name + " kV (V per ticks/sec)", "%.8f",
                        result.fit.kVVoltsPerTicksPerSec);
                telemetry.addData(result.name + " R2 / RMSE (V) / points", "%.4f / %.3f / %d of %d",
                        result.fit.r2, result.fit.rmseVolts,
                        result.fit.pointsUsed, result.fit.pointsTotal);
            } else {
                telemetry.addData(result.name + " fit INVALID", result.fit.reason);
            }
            telemetry.addData(result.name + " spin-up", result.spinupNote);
            telemetry.addData(result.name + " nominal voltage (avg while tuning)",
                    result.nominalVoltage.summary()
                            + (result.nominalVoltage.usedFallback()
                                    ? " WARNING: no valid voltage measured" : ""));
            double ka = result.approxKa();
            telemetry.addData(result.name + " approx kA (kV*tau, APPROXIMATE)",
                    Double.isFinite(ka) ? String.format(Locale.US, "%.8f", ka)
                            : "n/a (needs valid fit + tau)");
            FlywheelPidDesign.Design design = designFor(result);
            telemetry.addData(result.name + " designed kP/kI/kD (sysid, validate before paste)",
                    design.valid ? String.format(Locale.US, "%.8f / %.8f / %.8f  tau=%.3fs settle~%.2fs",
                            design.kP, design.kI, design.kD,
                            design.plantTauSeconds, design.predictedSettlingSeconds)
                            : "n/a (" + design.reason + ")");
            for (String warning : design.warnings) {
                telemetry.addData(result.name + " design warning", warning);
            }
        }
        telemetry.update();
    }

    private void logSummary() {
        RobotLog.ii(TAG, "csv_header,motor,power,mean_velocity_tps,std_tps,mean_voltage_v,applied_volts,settled,used_in_fit");
        for (MotorResult result : results) {
            for (StepSample s : result.steps) {
                RobotLog.ii(TAG, csvLine(result.name, s));
            }
            if (result.fit != null) RobotLog.ii(TAG, fitLine(result));
            FlywheelPidDesign.Design design = designFor(result);
            if (design.valid && result.fit != null && result.fit.valid) {
                RobotLog.ii(TAG, design.pasteBlock(result.name,
                        result.fit.kSVolts, result.fit.kVVoltsPerTicksPerSec, result.approxKa(),
                        result.nominalVoltage.summary()));
            }
            RobotLog.ii(TAG, String.format(Locale.US,
                    "summary,%s,abort=%s,spinup=%s,approx_kA=%s",
                    result.name, abortReason, result.spinupNote,
                    Double.isFinite(result.approxKa())
                            ? String.format(Locale.US, "%.8f", result.approxKa()) : "n/a"));
        }
    }

    private FlywheelPidDesign.Design designFor(MotorResult result) {
        // Nominal = averaged voltage while tuning this motor (per-motor:
        // main and counter runs happen minutes apart on a draining pack).
        double nominalVolts = result.nominalVoltage.nominalVolts();
        if (result.fit == null || !result.fit.valid) {
            return FlywheelPidDesign.design(Double.NaN, Double.NaN, nominalVolts,
                    DESIGN_OMEGA_RAD_PER_SEC, DESIGN_ZETA, 0.25, 0.0);
        }
        return FlywheelPidDesign.design(result.fit.kVVoltsPerTicksPerSec, result.approxKa(),
                nominalVolts,
                DESIGN_OMEGA_RAD_PER_SEC, DESIGN_ZETA, 0.25, 0.0);
    }

    private String csvLine(String name, StepSample s) {
        return String.format(Locale.US,
                "step,%s,%.3f,%.1f,%.1f,%.3f,%.3f,%s,%s",
                name, s.power, s.meanVelocityTicksPerSec, s.stdVelocityTicksPerSec,
                s.meanVoltage, s.appliedVolts(), s.settled, s.usableForFit());
    }

    private String fitLine(MotorResult result) {
        FitResult fit = result.fit;
        if (fit == null) return "fit," + result.name + ",not_computed";
        if (!fit.valid) return "fit," + result.name + ",INVALID," + fit.reason;
        return String.format(Locale.US,
                "fit,%s,kS_V=%.6f,kV_V_per_tps=%.8f,R2=%.4f,RMSE_V=%.3f,points=%d/%d,tau_s=%s,approx_kA=%s",
                result.name, fit.kSVolts, fit.kVVoltsPerTicksPerSec, fit.r2, fit.rmseVolts,
                fit.pointsUsed, fit.pointsTotal,
                Double.isFinite(result.tauSeconds)
                        ? String.format(Locale.US, "%.3f", result.tauSeconds) : "n/a",
                Double.isFinite(result.approxKa())
                        ? String.format(Locale.US, "%.8f", result.approxKa()) : "n/a");
    }

    /** Lowest positive voltage-sensor reading (same choice as Preflight), NaN if none. */
    private double batteryVolts() {
        double result = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            if (sensor == null) continue;
            double voltage = sensor.getVoltage();
            if (Double.isFinite(voltage) && voltage > 0
                    && (Double.isNaN(result) || voltage < result)) {
                result = voltage;
            }
        }
        return result;
    }

    private double overallElapsed() {
        return (System.nanoTime() - sweepStartNanos) / 1e9;
    }

    private void zeroMotors() {
        try {
            if (mainMotor != null) mainMotor.setPower(0);
        } finally {
            if (counterMotor != null) counterMotor.setPower(0);
        }
    }

    private String powersToString() {
        return powersToString(powers);
    }

    private static String powersToString(double[] values) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < values.length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(String.format(Locale.US, "%.2f", values[i]));
        }
        return sb.toString();
    }

    private static double[] toArray(List<Double> values) {
        double[] array = new double[values.size()];
        for (int i = 0; i < values.size(); i++) array[i] = values.get(i);
        return array;
    }
}
