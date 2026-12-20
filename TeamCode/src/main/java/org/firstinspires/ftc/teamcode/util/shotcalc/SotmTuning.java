package org.firstinspires.ftc.teamcode.util.shotcalc;

import com.rmsftc.utils.config.vars.Var;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.dashboard.DashboardVars;

/**
 * Live shoot-on-the-move tuning values, on the FTC Dashboard.
 *
 * <p>Defaults and rationale live in {@code Constants.Shooter.Sotm}
 * (Common.kt); these Vars are the live copies, following the
 * {@code MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES} pattern. Sweep
 * them in the SOTM Tuning OpMode (or any OpMode — Robot uploads them on
 * construction), then bake the winners back into Common.kt. Values are
 * process-lifetime statics: they survive OpMode restarts, not app
 * restarts.
 */
public final class SotmTuning {
    private SotmTuning() {
    }

    /** Fraction of robot velocity the ball effectively inherits (drag). */
    public static final Var<Double> INHERITANCE_GAIN = DashboardVars.doubleVar(
            "SOTM inheritance gain", Constants.Shooter.Sotm.INHERITANCE_GAIN, 0.0, 1.5);
    /** Feed command to ball exit (s); release-pose prediction horizon. */
    public static final Var<Double> RELEASE_DELAY_SEC = DashboardVars.doubleVar(
            "SOTM release delay (s)", Constants.Shooter.Sotm.RELEASE_DELAY_SEC, 0.0, 1.0);
    /** EMA weight on the newest velocity sample; 1.0 is raw velocity. */
    public static final Var<Double> VELOCITY_FILTER_ALPHA = DashboardVars.doubleVar(
            "SOTM velocity filter alpha", Constants.Shooter.Sotm.VELOCITY_FILTER_ALPHA, 0.01, 1.0);
    /** Filtered speed below this (in/s) counts as stationary for SOTM. */
    public static final Var<Double> VELOCITY_DEADBAND_IN_PER_SEC = DashboardVars.doubleVar(
            "SOTM velocity deadband (in/s)", Constants.Shooter.Sotm.VELOCITY_DEADBAND_IN_PER_SEC, 0.0, 20.0);
    /** Drive scale while auto-align/auto-fire is held in teleop. */
    public static final Var<Double> DRIVE_SPEED_CAP_WHILE_ALIGNING = DashboardVars.doubleVar(
            "SOTM drive cap while aligning", Constants.Shooter.Sotm.DRIVE_SPEED_CAP_WHILE_ALIGNING, 0.1, 1.0);
    /** Auto-fire feed gate: maximum absolute heading rate (deg/s). */
    public static final Var<Double> HEADING_RATE_GATE_DEG_PER_SEC = DashboardVars.doubleVar(
            "SOTM heading rate gate (deg/s)", Constants.Shooter.Sotm.HEADING_RATE_GATE_DEG_PER_SEC, 1.0, 360.0);
    /** Shooter exit offset from robot center, robot-forward (in). */
    public static final Var<Double> SHOOTER_OFFSET_FORWARD_IN = DashboardVars.doubleVar(
            "SOTM shooter offset forward (in)", Constants.Shooter.Sotm.SHOOTER_OFFSET_FORWARD_IN, -17.0, 17.0);
    /** Shooter exit offset from robot center, robot-left (in). */
    public static final Var<Double> SHOOTER_OFFSET_LEFT_IN = DashboardVars.doubleVar(
            "SOTM shooter offset left (in)", Constants.Shooter.Sotm.SHOOTER_OFFSET_LEFT_IN, -17.0, 17.0);
    /**
     * Turn-power feedforward per rad/s of aim-heading rate (non-hold
     * align path). 0 = off until swept; see the tuning procedure.
     */
    public static final Var<Double> HEADING_RATE_FEEDFORWARD = DashboardVars.doubleVar(
            "SOTM heading rate feedforward", Constants.Shooter.Sotm.HEADING_RATE_FEEDFORWARD, -1.0, 1.0);
    /** Moving shot needing more than this wheel-speed multiple: no shot. */
    public static final Var<Double> MAX_LAUNCH_SPEED_RATIO = DashboardVars.doubleVar(
            "SOTM max launch speed ratio", Constants.Shooter.Sotm.MAX_LAUNCH_SPEED_RATIO, 1.0, 2.0);

    /** Uploads every tuning Var to the Dashboard (idempotent). */
    public static void uploadAll() {
        DashboardVars.upload(INHERITANCE_GAIN);
        DashboardVars.upload(RELEASE_DELAY_SEC);
        DashboardVars.upload(VELOCITY_FILTER_ALPHA);
        DashboardVars.upload(VELOCITY_DEADBAND_IN_PER_SEC);
        DashboardVars.upload(DRIVE_SPEED_CAP_WHILE_ALIGNING);
        DashboardVars.upload(HEADING_RATE_GATE_DEG_PER_SEC);
        DashboardVars.upload(SHOOTER_OFFSET_FORWARD_IN);
        DashboardVars.upload(SHOOTER_OFFSET_LEFT_IN);
        DashboardVars.upload(HEADING_RATE_FEEDFORWARD);
        DashboardVars.upload(MAX_LAUNCH_SPEED_RATIO);
    }
}
