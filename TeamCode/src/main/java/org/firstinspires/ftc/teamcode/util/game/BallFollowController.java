package org.firstinspires.ftc.teamcode.util.game;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.List;

/**
 * Ball-follow logic for the Ball Follow Test OpMode, rebuilt
 * 2026-12-23 per Shlok's robot test: no strafing, no manual turn
 * servo (follower handles heading). The following is
 * {@link IntakeBallPath} (ported from the old branch): plan one path
 * through the most balls, hand it to the Pedro follower, stop when
 * the follower reaches the end pose.
 *
 * <p>States:
 * <ul>
 *   <li>SEARCHING — no path yet (no pollen, or none survives
 *   IntakeBallPath's gates): sit still, intake off. No manual tx
 *   servo; heading is the follower's job once a path exists.</li>
 *   <li>FOLLOWING — path handed to the follower (Output.startPath is
 *   non-null exactly once, on the transition). Intake on, deployer
 *   up. No manual drive output; the follower owns the drivetrain and
 *   turns along the path tangent.</li>
 *   <li>STOPPED — latched until {@link #reset()}: abort, timeout,
 *   reached the end pose, or the follower ended far from it.</li>
 * </ul>
 *

 * <p>Deployer is always up ({@code deployerUp=true} in every output):
 * deployer down pushes balls away and is only for flower intake.
 */
public final class BallFollowController {

    public enum State { SEARCHING, FOLLOWING, STOPPED }

    public enum StopReason { NONE, ABORT, TIMEOUT, REACHED_POSE, PATH_ENDED, CALIBRATION_REQUIRED }

    /** Dashboard tunables, copied in by the OpMode each loop. */
    public static final class Config {
        public String targetLabel = "yellow_pollen";
        /** Distance to end pose (in) that counts as reached. */
        public double reachedToleranceInches = 1.0;
        public double timeoutSeconds = 5.0;
        public final IntakeBallPath.Config path = new IntakeBallPath.Config();
    }

    public static final class Output {
        public final State state;
        public final StopReason stopReason;
        public final boolean intakeOn;
        /** Always true: deployer up, down pushes balls away. */
        public final boolean deployerUp;
        /** Path to hand to the follower this loop, else null. */
        public final Path startPath;
        /** Balls in the planned path (0 until planned). */
        public final int plannedBalls;
        public final Pose endPose;
        public final int detectionCount;
        public final String planningStatus;

        Output(State state, StopReason stopReason,
               boolean intakeOn, Path startPath, int plannedBalls,
               Pose endPose, int detectionCount, String planningStatus) {
            this.state = state;
            this.stopReason = stopReason;
            this.intakeOn = intakeOn;
            this.deployerUp = true;
            this.startPath = startPath;
            this.plannedBalls = plannedBalls;
            this.endPose = endPose;
            this.detectionCount = detectionCount;
            this.planningStatus = planningStatus;
        }
    }

    private final Config config;
    private State state = State.SEARCHING;
    private StopReason stopReason = StopReason.NONE;
    private Pose endPose = null;
    private int plannedBalls = 0;
    private boolean followerSeenBusy = false;
    private final IntakeBallPath.Diagnostics diagnostics = new IntakeBallPath.Diagnostics();

    public BallFollowController(Config config) {
        this.config = config;
    }

    public void reset() {
        state = State.SEARCHING;
        stopReason = StopReason.NONE;
        endPose = null;
        plannedBalls = 0;
        followerSeenBusy = false;
        diagnostics.status = "Waiting for detections";
        diagnostics.candidateCount = 0;
    }

    /**
     * @param detections latest detector results (may be empty/null)
     * @param robotPose current Pedro pose, for path planning
     * @param elapsedSeconds seconds since (re)start
     * @param abortPressed gamepad abort held
     * @param followerBusy follower is following/holding a path
     * @param distanceToEndInches follower distance to path end, NaN if none
     */
    public Output update(List<BallDetection> detections, Pose robotPose,
                         double elapsedSeconds, boolean abortPressed,
                         boolean followerBusy, double distanceToEndInches) {
        int count = detections == null ? 0 : detections.size();
        if (state == State.STOPPED) return stoppedOutput(count);
        if (abortPressed) return stop(StopReason.ABORT, count);
        if (!config.path.distanceCalibrated) {
            diagnostics.status = "Driving locked: calibrate distance, confirm, then press A";
            return stop(StopReason.CALIBRATION_REQUIRED, count);
        }
        if (!Double.isFinite(config.timeoutSeconds) || config.timeoutSeconds <= 0
                || !Double.isFinite(config.reachedToleranceInches)
                || config.reachedToleranceInches <= 0) {
            throw new IllegalArgumentException("Timeout and reached tolerance must be finite and positive");
        }
        if (elapsedSeconds >= config.timeoutSeconds) {
            return stop(StopReason.TIMEOUT, count);
        }

        if (state == State.FOLLOWING) {
            if (followerBusy) followerSeenBusy = true;
            boolean reached = Double.isFinite(distanceToEndInches)
                    && distanceToEndInches <= config.reachedToleranceInches;
            if (reached && (followerSeenBusy || !followerBusy)) {
                return stop(StopReason.REACHED_POSE, count);
            }
            if (followerSeenBusy && !followerBusy) {
                // Follower finished but not at the pose (blocked,
                // overshot, path aborted): stop rather than replan
                // blindly; A resets for another run.
                return stop(StopReason.PATH_ENDED, count);
            }
            return new Output(state, StopReason.NONE,
                    true, null, plannedBalls, endPose, count, diagnostics.status);
        }

        // SEARCHING: plan the most-balls path as soon as gates pass.
        List<BallDetection> pollen = filterTarget(detections);
        IntakeBallPath.Result result =
                IntakeBallPath.generate(robotPose, pollen, config.path, diagnostics);
        if (result != null) {
            state = State.FOLLOWING;
            endPose = result.endPose;
            plannedBalls = result.ballPoses.size();
            followerSeenBusy = false;
            return new Output(state, StopReason.NONE,
                    true, result.path, plannedBalls, endPose, count, diagnostics.status);
        }

        return new Output(state, StopReason.NONE,
                false, null, 0, null, count, diagnostics.status);
    }

    private List<BallDetection> filterTarget(List<BallDetection> detections) {
        List<BallDetection> out = new ArrayList<>();
        if (detections == null) return out;
        for (BallDetection d : detections) {
            if (d != null && config.targetLabel.equals(d.label)) out.add(d);
        }
        return out;
    }

    private Output stop(StopReason reason, int count) {
        state = State.STOPPED;
        stopReason = reason;
        return stoppedOutput(count);
    }

    private Output stoppedOutput(int count) {
        // Intake keeps running after reaching the pose so the last
        // ball finishes entering; OpMode cuts it after its hold time.
        boolean intakeOn = config.path.distanceCalibrated
                && stopReason == StopReason.REACHED_POSE;
        return new Output(State.STOPPED, stopReason,
                intakeOn, null, plannedBalls, endPose, count, diagnostics.status);
    }
}
