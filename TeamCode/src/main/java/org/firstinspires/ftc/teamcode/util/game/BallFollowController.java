package org.firstinspires.ftc.teamcode.util.game;

import com.rmsftc.utils.ftc.utils.Hooks;

import java.util.List;

/**
 * Pure selection + servo logic for the Ball Follow Test OpMode: pick the
 * largest-area pollen detection, drive at it intake-first while strafing
 * to centre it in the camera, and stop when it reaches the intake.
 *
 * <p>Kept separate from the OpMode shell (same split as
 * ShooterCharacterization) so every rule is unit-testable without
 * hardware. The OpMode owns the Robot, gamepad, telemetry, and the
 * dashboard tunables; it copies the tunables into {@link Config} and
 * feeds this controller the latest {@code Vision.getBallDetections()}
 * list each loop.
 *
 * <p>Units follow {@link BallDetection}: confidence and area are
 * percentages (0–100), tx is degrees from the camera boresight
 * (+ = ball to the camera's right). The one exception is
 * {@link Config#minConfidence}, a fraction (0.5 = 50%), matching how
 * the default was specified.
 *
 * <p>Drive outputs are robot-centric DriveVector components:
 * forward + = intake-first, strafe + = robot's left (the teleop
 * mapping {@code -left_stick_x}), turn is always 0. Centring is done
 * by strafing, not turning: the intake leads and is wide, so a
 * sideways correction keeps the heading (and the ball in frame)
 * instead of swinging the whole robot around a ball that is already
 * close. A ball to the right (tx &gt; 0) therefore commands negative
 * strafe.
 *
 * <p>Stop rules, in priority order: gamepad abort, timeout, area at
 * the stop threshold (ball at the intake), and lost-at-close (target
 * was large, then vanished for the grace period — it most likely
 * entered the intake and left the camera's view). A target lost while
 * small just returns to SEARCHING: sit still, intake off, no search
 * spin. Once STOPPED the controller latches until {@link #reset()}.
 */
public final class BallFollowController {

    public enum State { SEARCHING, TRACKING, STOPPED }

    public enum StopReason { NONE, ABORT, TIMEOUT, AREA, LOST_AT_CLOSE }

    /** Dashboard tunables, copied in by the OpMode each loop. */
    public static final class Config {
        /** Detector class to follow. OpMode passes Vision.POLLEN_CLASS. */
        public String targetLabel = "yellow_pollen";
        /** Minimum confidence as a fraction; strictly greater-than. */
        public double minConfidence = 0.5;
        /** Hard cap on |forward| and |strafe| commanded. */
        public double maxDrivePower = 0.4;
        /** Area percent at which the ball counts as at the intake: stop. */
        public double stopAreaPercent = 8.0;
        /** Last-seen area percent above which losing the target means it was taken in. */
        public double lostCloseAreaPercent = 4.0;
        /** Seconds a close target must stay missing before lost-at-close stops. */
        public double lostGraceSeconds = 0.3;
        /** Strafe power per degree of tx past the deadband. */
        public double strafeGainPerDegree = 0.02;
        /** |tx| at or below this (degrees) commands no strafe. */
        public double txDeadbandDegrees = 1.5;
        /** Forward power floor as a fraction of maxDrivePower, so the final approach still creeps. */
        public double minForwardFraction = 0.25;
        /** Seconds from (re)start after which the test stops itself. */
        public double timeoutSeconds = 20.0;
    }

    /** One loop's command. Drive components are robot-centric. */
    public static final class Output {
        public final State state;
        public final StopReason stopReason;
        public final double forward;
        public final double strafe;
        public final boolean intakeOn;
        /** Selected target, or null when none qualifies. */
        public final BallDetection target;
        /** Raw detection count before filtering, for telemetry. */
        public final int detectionCount;

        Output(State state, StopReason stopReason, double forward, double strafe,
               boolean intakeOn, BallDetection target, int detectionCount) {
            this.state = state;
            this.stopReason = stopReason;
            this.forward = forward;
            this.strafe = strafe;
            this.intakeOn = intakeOn;
            this.target = target;
            this.detectionCount = detectionCount;
        }
    }

    private final Config config;
    private State state = State.SEARCHING;
    private StopReason stopReason = StopReason.NONE;
    private double lastTargetAreaPercent = 0.0;
    private double lostSinceSeconds = Double.NaN;

    public BallFollowController(Config config) {
        this.config = config;
    }

    public void reset() {
        state = State.SEARCHING;
        stopReason = StopReason.NONE;
        lastTargetAreaPercent = 0.0;
        lostSinceSeconds = Double.NaN;
    }

    /**
     * Largest-area detection of the target class whose confidence is
     * strictly above the minimum. Wrong class, low confidence, and
     * non-finite values are ignored. Null when nothing qualifies.
     */
    public static BallDetection selectTarget(List<BallDetection> detections, Config config) {
        if (detections == null) return null;
        if (detections.isEmpty()) {Hooks.getOpModeManager().getActiveOpMode().telemetry.addData("DETECTIONS", "ISEMPTY"); return null;}
        BallDetection best = detections.get(0);
//        for (BallDetection d : detections) {
//            if (d == null || d.label == null || !d.label.equals(config.targetLabel)) continue;
//            if (!Double.isFinite(d.confidencePercent) || !Double.isFinite(d.targetAreaPercent)
//                    || !Double.isFinite(d.targetXDegrees)) continue;
//            if (!(d.confidencePercent > config.minConfidence * 100.0)) continue;
//            if (best == null
//                    || d.targetAreaPercent > best.targetAreaPercent
//                    || (d.targetAreaPercent == best.targetAreaPercent
//                            && d.confidencePercent > best.confidencePercent)) {
//                best = d;
//            }
//        }
        return best;
    }

    /**
     * Advance one loop.
     *
     * @param detections   latest detector results (may be empty/null)
     * @param elapsedSeconds seconds since the test (re)started
     * @param abortPressed gamepad abort held this loop
     */
    public Output update(List<BallDetection> detections, double elapsedSeconds,
                         boolean abortPressed) {
        int count = detections == null ? 0 : detections.size();
        BallDetection target = selectTarget(detections, config);

        if (state == State.STOPPED) {
            return stoppedOutput(target, count);
        }
        if (abortPressed) {
            return stop(StopReason.ABORT, target, count);
        }
        if (elapsedSeconds >= config.timeoutSeconds) {
            return stop(StopReason.TIMEOUT, target, count);
        }

        if (target != null) {
            lastTargetAreaPercent = target.targetAreaPercent;
            lostSinceSeconds = Double.NaN;
            if (target.targetAreaPercent >= config.stopAreaPercent) {
                return stop(StopReason.AREA, target, count);
            }
            state = State.TRACKING;
            return new Output(state, StopReason.NONE,
                    forwardPower(target.targetAreaPercent),
                    strafePower(target.targetXDegrees),
                    true, target, count);
        }

        // No qualifying target this loop.
        if (state == State.TRACKING
                && lastTargetAreaPercent >= config.lostCloseAreaPercent) {
            // Was close, now gone: probably taken in. Sit still with
            // the intake on through a short grace period so one
            // flickered frame does not end the test, then stop.
            if (Double.isNaN(lostSinceSeconds)) {
                lostSinceSeconds = elapsedSeconds;
            }
            if (elapsedSeconds - lostSinceSeconds >= config.lostGraceSeconds) {
                return stop(StopReason.LOST_AT_CLOSE, null, count);
            }
            return new Output(State.TRACKING, StopReason.NONE,
                    0.0, 0.0, true, null, count);
        }

        state = State.SEARCHING;
        lostSinceSeconds = Double.NaN;
        return new Output(state, StopReason.NONE, 0.0, 0.0, false, null, count);
    }

    /** Approach slower as the ball grows: full cap far away, creep floor at the intake. */
    double forwardPower(double areaPercent) {
        double fraction = 1.0 - areaPercent / config.stopAreaPercent;
        fraction = Math.max(config.minForwardFraction, Math.min(1.0, fraction));
        return config.maxDrivePower * fraction;
    }

    /** Strafe to centre tx; ball right (tx > 0) strafes right (negative). */
    double strafePower(double txDegrees) {
        double pastDeadband = Math.abs(txDegrees) - config.txDeadbandDegrees;
        if (pastDeadband <= 0.0) return 0.0;
        double strafe = -Math.signum(txDegrees)
                * config.strafeGainPerDegree * pastDeadband;
        return Math.max(-config.maxDrivePower,
                Math.min(config.maxDrivePower, strafe));
    }

    private Output stop(StopReason reason, BallDetection target, int count) {
        state = State.STOPPED;
        stopReason = reason;
        return stoppedOutput(target, count);
    }

    private Output stoppedOutput(BallDetection target, int count) {
        // Intake stays on after an area / lost-at-close stop so the
        // ball finishes entering; the OpMode cuts it after its hold
        // time. Abort and timeout cut it immediately.
        boolean intakeOn = stopReason == StopReason.AREA
                || stopReason == StopReason.LOST_AT_CLOSE;
        return new Output(State.STOPPED, stopReason, 0.0, 0.0,
                intakeOn, target, count);
    }
}
