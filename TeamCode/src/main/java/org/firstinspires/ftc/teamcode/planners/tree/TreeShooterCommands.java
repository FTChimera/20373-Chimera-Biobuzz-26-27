package org.firstinspires.ftc.teamcode.planners.tree;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.CompoundCurve;
import com.pedropathing.paths.curves.Curve;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;
import com.rmsftc.utils.Clock;

/**
 * Bounded measured settling, then the plain tag rule on the latest camera
 * result: any alliance tag seen means shoot from this side; no tag within
 * the bounded wait means one measured side switch; still no tag after the
 * switch means a blind feed from the switched side. Missing
 * readiness/tag confirmation degrades a planned batch attempt, not a score.
 * Garden preloads stay at garden even without a tag. Later shots attempt at
 * most one side switch and must physically arrive before feeding or
 * advertising the destination as the next leg's start.
 */
public final class TreeShooterCommands {

    private TreeShooterCommands() {}

    /** A continuous measured dwell, never an instantaneous parametric/busy check. */
    static final class SettleWindow {
        private final long started;
        private final double timeoutMs;
        private long readySince;
        private boolean dwelling;

        SettleWindow(long now, double timeoutMs) {
            started = now;
            this.timeoutMs = timeoutMs;
        }

        boolean settled(boolean measuredReady, long now) {
            if (!measuredReady) {
                dwelling = false;
                return false;
            }
            if (!dwelling) {
                dwelling = true;
                readySince = now;
            }
            return elapsedMs(now, readySince) >= Constants.Tree.Shoot.SETTLE_DWELL_MS;
        }

        boolean timedOut(long now) {
            return elapsedMs(now, started) >= timeoutMs;
        }
    }

    private static double elapsedMs(long now, long since) {
        return (now - since) / 1e6;
    }

    private static boolean settledAt(Robot robot, Pose pose, double positionTolerance) {
        return settledAt(robot.follower, pose, positionTolerance);
    }

    private static Pose pedroPose(Pose pose) {
        // FTCUtils Pose overrides accessors, but Pedro's distance/hold math reads base fields.
        return new Pose(pose.x(), pose.y(), pose.heading());
    }

    /**
     * Hold target for the settle phase. Within the larger of the
     * follow early-end distance (6 in: the garden return stops its
     * follow that far short on purpose, expecting settle to close
     * the gap) and the side-switch tolerance (7 in), hold the
     * INTENDED shoot pose so settle actually drives the last few
     * inches in. Holding the actual pose there (the old 2 in
     * threshold) stranded the robot ~5 in short after an early end,
     * the arrival never verified, and the control path aborted
     * with every later leg built from the wrong side (auto review
     * e9d0485, finding 1). Farther out than that, a timed-out
     * curved approach must not become a straight-line shortcut
     * across whatever the curve was avoiding, so the actual
     * position is held for the degraded attempt. NaN error holds
     * actual (the comparison is false only for a finite error
     * within tolerance).
     */
    static Pose shootingHoldPose(Pose actual, Pose intended) {
        double holdIntendedWithinIn = Math.max(
                Constants.Values.followEarlyEndDistanceIn,
                Constants.Tree.SideSwitch.SWITCH_POSITION_TOLERANCE_IN);
        if (Math.hypot(actual.x() - intended.x(), actual.y() - intended.y())
                <= holdIntendedWithinIn) {
            return pedroPose(intended);
        }
        return new Pose(actual.x(), actual.y(), intended.heading());
    }

    /**
     * True while the VISION decision should wait for the ArduCam's
     * first post-resume frame: the camera is "warming" (resumed, no
     * frame processed yet, so the latest result is empty and would
     * read as no tag) and the bounded grace has not run out. Any
     * other state (streaming, stopped, closed/absent) decides now.
     * Pure.
     */
    static boolean awaitFirstCameraFrame(String cameraState, double visionElapsedMs) {
        return "warming".equals(cameraState)
                && visionElapsedMs < Constants.Tree.Shoot.VISION_WARMING_GRACE_MS;
    }

    /**
     * Arrival is verified when the pose was within tolerance of the
     * shot side at the VISION decision OR at feed end. The decision
     * check is the one that matters: the robot was measured at the
     * side it then fed from, and drift during auto-align/feed (ftcsim
     * plant, 2026-12-27: decision error 0.0009 in, feed-end past the
     * 2 in tolerance) must not leave TreeState.position stranded at
     * the start position, where the next leg's delegate selection
     * throws unsupported-pair and the plan degrades to park. A shot
     * verified at neither moment still aborts the control path.
     * NaN errors never verify. Pure.
     */
    static boolean positionVerified(double decisionErrorIn, double feedEndErrorIn) {
        return decisionErrorIn <= Constants.Tree.Shoot.POSITION_TOLERANCE_IN
                || feedEndErrorIn <= Constants.Tree.Shoot.POSITION_TOLERANCE_IN;
    }

    static boolean canSwitchSides(boolean alreadySwitched, double positionError) {
        return !alreadySwitched && positionError <= Constants.Tree.SideSwitch.SWITCH_POSITION_TOLERANCE_IN;
    }

    private static boolean settledAt(Follower follower, Pose pose, double positionTolerance) {
        return follower.holding() && follower.hasControlUpdate()
                && follower.isPoseSettled(pedroPose(pose), positionTolerance,
                Math.toRadians(Constants.Tree.Shoot.HEADING_TOLERANCE_DEG), Constants.Tree.Shoot.LINEAR_SPEED_TOLERANCE_IN_PER_SEC, Math.toRadians(Constants.Tree.Shoot.ANGULAR_SPEED_TOLERANCE_DEG_PER_SEC));
    }

    public static ShootCommand shoot(Robot robot, TreeState state, Position intendedSide,
                                     TreeState.IntakeArea intakeArea) {
        return new ShootCommand(robot, state, intendedSide, intakeArea, true);
    }

    public static ShootCommand shootPreloads(Robot robot, TreeState state) {
        return new ShootCommand(robot, state, Position.GARDEN_SHOOT, null, false);
    }

    /** What the VISION phase does with the latest camera result. Pure. */
    enum VisionDecision { SHOOT, SWITCH, RECOVER, BLIND_FEED }

    /**
     * The plain tag rule, as a pure decision, made immediately on
     * the first VISION tick (2026-12-28, Shlok: switch immediately,
     * no lineup wait -- the plain legs' 10 s waitForHiveLineup is
     * not in this path, and the tree's own bounded wait is now
     * zero): a tag in the latest result shoots from this side; no
     * tag switches sides once when it is safe, recovers when the
     * approach fell short, and otherwise feeds blind.
     * {@code visionElapsedMs} is kept for signature stability and
     * no longer gates the decision.
     */
    static VisionDecision decideVisionAction(boolean tagSeen, double visionElapsedMs,
                                             boolean switched,
                                             double positionError) {
        return decideVisionAction(tagSeen, visionElapsedMs, switched, positionError, true);
    }

    static VisionDecision decideVisionAction(boolean tagSeen, double visionElapsedMs,
                                             boolean switched,
                                             double positionError, boolean allowSideSwitch) {
        // No recovery attempt left: the original blind-feed fallback.
        return decideVisionAction(tagSeen, visionElapsedMs, switched, positionError,
                allowSideSwitch, true);
    }

    static VisionDecision decideVisionAction(boolean tagSeen, double visionElapsedMs,
                                             boolean switched,
                                             double positionError, boolean allowSideSwitch,
                                             boolean recovered) {
        if (tagSeen) return VisionDecision.SHOOT;
        // Immediate decision: no vision wait. VISION_WAIT_MS is 0
        // and only feeds the switch/recovery budgets.
        if (allowSideSwitch && canSwitchSides(switched, positionError)) return VisionDecision.SWITCH;
        // No tag, switch allowed, but the approach leg timed out short
        // of the shoot pose (ftcsim plant, 2026-12-20: ~24 in short at
        // the loading decision, pose error past the 7 in switch
        // tolerance). Blind-feeding from there wastes the batch at a
        // clamped table distance, and starting the corridor anyway
        // aborts the whole control path in SideSwitchCommand.start.
        // One bounded recovery drive back to the intended pose, then
        // settle/vision again, is strictly better when the time
        // budget fits; the caller checks that budget. A non-finite
        // pose never recovers: there is no trustworthy start point
        // for a transit path.
        if (allowSideSwitch && !switched && !recovered
                && Double.isFinite(positionError)
                && positionError > Constants.Tree.SideSwitch.SWITCH_POSITION_TOLERANCE_IN) {
            return VisionDecision.RECOVER;
        }
        return VisionDecision.BLIND_FEED;
    }

    /**
     * Seconds one recovery drive still needs before the switch
     * decision can be retried: travel at a conservative approach
     * speed, then the settle and vision waits again. Pure.
     */
    static double recoveryBudgetSeconds(double positionError) {
        return positionError / Constants.Tree.Shoot.RECOVERY_SPEED_IN_PER_SEC
                + (Constants.Tree.Shoot.SHOOT_SETTLE_MS
                + Constants.Tree.Shoot.VISION_WAIT_MS) / 1000.0;
    }

    /**
     * Recovery only starts when recovery + switch + feed + park all
     * fit, the same protection switchFitsInTime gives the corridor.
     * In the TEST harness the remaining time is effectively infinite,
     * so the harness always recovers and switches; in a match a late
     * short approach still blind-feeds rather than getting park-
     * cancelled mid-recovery. Pure.
     */
    static boolean recoveryFitsInTime(double timeRemainingSec, double positionError,
                                      double parkEstimateFromOtherSideSec) {
        return timeRemainingSec > recoveryBudgetSeconds(positionError)
                + switchBudgetSeconds() + parkEstimateFromOtherSideSec;
    }

    /**
     * Seconds a side switch still needs after the decision: corridor
     * travel, the post-switch vision wait, and the feed. Pure.
     */
    static double switchBudgetSeconds() {
        return (Constants.Tree.SideSwitch.CORRIDOR_BUDGET_MS
                + Constants.Tree.Shoot.VISION_WAIT_MS
                + Constants.Timings.shootingTimeMs) / 1000.0;
    }

    /**
     * A switch only starts when it, the feed after it, and the park
     * drive from the other side all fit in the time remaining.
     * Otherwise the park interrupt cancels the switch mid-corridor
     * and the loaded batch never feeds (Garden Solo sim,
     * 2026-12-20: turn toward the switch at ~9 s remaining, park
     * instead; switch+vision+feed+park needs ~11 s). Feeding blind
     * from the current side at least attempts the batch and still
     * parks. Pure.
     */
    static boolean switchFitsInTime(double timeRemainingSec, double parkEstimateFromOtherSideSec) {
        return timeRemainingSec > switchBudgetSeconds() + parkEstimateFromOtherSideSec;
    }

    /** TEST-harness recovery cap per shot; see the VISION decision override. */
    static final int TEST_MAX_RECOVERY_ATTEMPTS = 5;

    public static final class ShootCommand extends Command {
        private enum Phase { SETTLE, VISION, SWITCH, RECOVER, FEED, DONE }

        private final Robot robot;
        private final TreeState state;
        private final Position intendedSide;
        private final TreeState.IntakeArea intakeArea;
        private final boolean allowSideSwitch;
        private Phase phase;
        private Position shotSide;
        private SettleWindow settle;
        private long visionStart;
        private boolean poseSettled;
        private boolean tagSeen;
        private boolean switched;
        private boolean recovered;
        private int recoveryAttempts;
        private SideSwitchCommand sideSwitch;
        private Command recovery;
        private ShooterCommands.ShotCommand feed;
        // Last VISION decision and its inputs, kept for telemetry:
        // the decision lines used to be added only on the deciding
        // tick, so a FEED-phase snapshot showed no decision, pose
        // error, or budget at all (2026-12-20 ftcsim report).
        private long phaseStarted;
        private VisionDecision lastDecision;
        private double lastPositionError = Double.NaN;
        private double lastSwitchBudgetSec = Double.NaN;

        private ShootCommand(Robot robot, TreeState state, Position intendedSide,
                             TreeState.IntakeArea intakeArea, boolean allowSideSwitch) {
            TreeState.otherShootPosition(intendedSide);
            this.robot = robot;
            this.state = state;
            this.intendedSide = intendedSide;
            this.intakeArea = intakeArea;
            this.allowSideSwitch = allowSideSwitch;
            addRequirements(robot.follower, robot.shooter, robot.transfer, robot.intake);
        }

        public ShooterCommands.ShotOutcome outcome() {
            return feed == null ? ShooterCommands.ShotOutcome.NOT_STARTED : feed.outcome();
        }

        public boolean poseSettled() { return poseSettled; }
        public boolean tagSeen() { return tagSeen; }
        public boolean switchedSides() { return switched; }

        @Override public void start() {
            // Demand ArduCam streaming for the VISION phase. The settle
            // phase (and warmUpArducam on the approach leg, where the leg
            // runs it) is the warm-up lead; released at beginFeed/end.
            if (robot.vision != null) {
                robot.vision.setArducamStreamingNeeded(true);
            }
            shotSide = intendedSide;
            poseSettled = false;
            tagSeen = false;
            switched = false;
            recovered = false;
            recoveryAttempts = 0;
            feed = null;
            sideSwitch = null;
            recovery = null;
            lastDecision = null;
            lastPositionError = Double.NaN;
            lastSwitchBudgetSec = Double.NaN;
            if (state.controlPathAborted()) {
                state.clearPostSwitchShotPending();
                phase = Phase.DONE;
                return;
            }
            Pose target = pedroPose(TreeState.poseFor(shotSide));
            Pose actual = Pose.fromPedro(robot.follower.localizer.pose());
            Pose hold = shootingHoldPose(actual, target);
            if (hold.x() != target.x() || hold.y() != target.y()) {
                // A timed-out curved approach must not become a straight-line shortcut.
                warn("Approach endpoint unverified; holding actual position for degraded planned attempt");
            }
            robot.follower.hold(hold);
            settle = new SettleWindow(robot.clock.nowNanos(), Constants.Tree.Shoot.SHOOT_SETTLE_MS);
            phaseStarted = robot.clock.nowNanos();
            phase = Phase.SETTLE;
        }

        @Override public void loop() {
            long now = robot.clock.nowNanos();
            robot.telemetry.addData("Tree shooting phase", phase);
            robot.telemetry.addData("Tree shooting side", shotSide);
            robot.telemetry.addData("Tree shooting tag seen", tagSeen);
            robot.telemetry.addData("Tree shooting side switch allowed", allowSideSwitch);
            if (lastDecision != null) {
                robot.telemetry.addData("Tree shooting decision", lastDecision);
                robot.telemetry.addData("Tree shooting position error (in)", lastPositionError);
                robot.telemetry.addData("Tree shooting time remaining (sec)",
                        robot.opModeTimeRemaining());
                robot.telemetry.addData("Tree shooting switch budget (sec)", lastSwitchBudgetSec);
            }
            switch (phase) {
                case SETTLE:
                    poseSettled = settle.settled(
                            settledAt(robot, TreeState.poseFor(shotSide), Constants.Tree.Shoot.POSITION_TOLERANCE_IN), now);
                    if (!poseSettled && !settle.timedOut(now)) return;
                    if (!poseSettled) warn("Pose/heading/velocity settle timeout; planned batch will still be attempted");
                    robot.recordLegTiming(String.format(
                            "Tree shoot %s settle: %.0f ms settled=%s",
                            intendedSide, elapsedMs(now, phaseStarted), poseSettled));
                    phaseStarted = now;
                    // The wait window starts here, after the approach/turn,
                    // so the camera gets the bounded lineup wait from this side.
                    visionStart = now;
                    phase = Phase.VISION;
                    break;
                case VISION:
                    // Overlap auto-align with the vision wait
                    // (2026-12-28): heading moves to the aim heading
                    // while tags are read, instead of serially in
                    // ShotCommand after the decision. Aim faces the
                    // hive, so tags stay in view; ShotCommand still
                    // re-gates align dwell + up-to-speed before feed.
                    if (robot.shooter.hasNonzeroVelocityTarget()) robot.setAutoAlign();
                    // Camera warm-up grace (review finding 13): the
                    // latest result is empty until the first
                    // post-resume frame lands, so deciding on a late
                    // resume always reads no tag and switches sides.
                    // Wait for that first frame, at most
                    // VISION_WARMING_GRACE_MS; a streaming (or absent)
                    // camera decides on this tick as before.
                    String cameraState = robot.vision.getArducamStreamingState();
                    if (awaitFirstCameraFrame(cameraState, elapsedMs(now, visionStart))) {
                        return;
                    }
                    // Plain rule on the latest result: any alliance tag
                    // shoots from this side. The result may be a stale
                    // pre-arrival frame; that is the accepted risk of the
                    // plain rule (no freshness/boundary gate).
                    tagSeen = robot.vision.anyAllianceFiducialLatest();
                    if (tagSeen && !robot.vision.anyAllianceFiducial()) {
                        warn("Using a cached alliance tag; current hive visibility is unconfirmed");
                    }
                    robot.telemetry.addData("Tree shooting tag seen", tagSeen);
                    double positionError = robot.getPose().distance(TreeState.poseFor(shotSide));
                    VisionDecision decision = decideVisionAction(tagSeen, elapsedMs(now, visionStart),
                            switched, positionError, allowSideSwitch, recovered);
                    // TEST harness (PathPlannerTestSim, 2026-12-29):
                    // the ftcsim plant is slower than the match-tuned
                    // follow timeouts, so approaches end short of the
                    // shoot pose. Feeding from there records an
                    // unverified arrival and aborts the control path,
                    // no-oping every remaining planner variant into
                    // an early park. In TEST, drive the bounded
                    // recovery transit to the shoot pose first --
                    // repeatedly, tag or not -- so arrival verifies
                    // and every variant actually simulates. Match
                    // behavior is unchanged: one recovery, no-tag
                    // short approach only, budget-gated below (TEST
                    // remaining time is effectively infinite, so the
                    // budget always fits there).
                    if (robot.robotMode == RobotMode.TEST
                            && recoveryAttempts < TEST_MAX_RECOVERY_ATTEMPTS
                            && Double.isFinite(positionError)
                            && positionError > Constants.Tree.Shoot.POSITION_TOLERANCE_IN) {
                        decision = VisionDecision.RECOVER;
                    }
                    robot.recordLegTiming(String.format(
                            "Tree shoot %s vision: %.0f ms decision=%s tag=%s camera=%s",
                            intendedSide, elapsedMs(now, phaseStarted), decision, tagSeen,
                            cameraState));
                    phaseStarted = now;
                    // Decision inputs on telemetry, kept in fields so
                    // they survive into later phases: a blind feed here
                    // has three different causes (tag rule, pose,
                    // budget) and the warning alone does not show the
                    // margin.
                    double parkFromOtherSide = robot.parkTimeEstimateSecondsFrom(
                            TreeState.poseFor(TreeState.otherShootPosition(shotSide)), false);
                    lastDecision = decision;
                    lastPositionError = positionError;
                    lastSwitchBudgetSec = switchBudgetSeconds() + parkFromOtherSide;
                    robot.telemetry.addData("Tree shooting decision", decision);
                    robot.telemetry.addData("Tree shooting position error (in)", positionError);
                    robot.telemetry.addData("Tree shooting time remaining (sec)",
                            robot.opModeTimeRemaining());
                    robot.telemetry.addData("Tree shooting switch budget (sec)",
                            lastSwitchBudgetSec);
                    if (decision == VisionDecision.SWITCH
                            && switchFitsInTime(robot.opModeTimeRemaining(),
                                    parkFromOtherSide)) {
                        sideSwitch = switchSides(robot, shotSide);
                        phase = Phase.SWITCH;
                        return;
                    }
                    if (decision == VisionDecision.SWITCH) {
                        warn("No time to side switch, feed and park; blind batch from current side");
                    }
                    if (decision == VisionDecision.RECOVER) {
                        if (!recoveryFitsInTime(robot.opModeTimeRemaining(),
                                positionError, parkFromOtherSide)) {
                            warn("No time to recover, side switch, feed and park; blind batch from current side");
                        } else if (beginRecovery()) {
                            return;
                        }
                        // Route failure already warned in beginRecovery.
                    }
                    if (decision == VisionDecision.BLIND_FEED) {
                        warn(!allowSideSwitch
                                ? "No alliance tag for garden preloads; attempting planned garden batch"
                                : switched
                                ? "No alliance tag after side switch; attempting blind batch"
                                : "No alliance tag; unconfirmed pose prevents safe side switch; attempting planned batch");
                    }
                    beginFeed();
                    break;
                case SWITCH:
                    if (sideSwitch.execute()) return;
                    if (!sideSwitch.reachedDestination()) {
                        state.abortControlPath(sideSwitch.failureReason());
                        state.clearPostSwitchShotPending();
                        warn("CONTROL PATH ABORTED: " + sideSwitch.failureReason());
                        phase = Phase.DONE;
                        return;
                    }
                    shotSide = TreeState.otherShootPosition(shotSide);
                    switched = true;
                    // Loaded batch at the other shoot pose, not fed
                    // yet: if the park clock fires during align/
                    // spin-up, the OpMode parks while auto-aligning
                    // and feeding instead of cancelling this shot
                    // (2027-01-01). Cleared at feed end below.
                    state.markPostSwitchShotPending();
                    poseSettled = true;
                    // Recheck the latest result after the final measured turn,
                    // with a fresh bounded wait from the new side.
                    visionStart = now;
                    phase = Phase.VISION;
                    break;
                case RECOVER:
                    if (recovery.execute()) return;
                    // Arrived or timed out again: settle and re-decide
                    // from wherever the robot actually is. recovered
                    // stays true, so a second short arrival blind-
                    // feeds instead of looping.
                    Pose recoverTarget = pedroPose(TreeState.poseFor(shotSide));
                    Pose recoverActual = Pose.fromPedro(robot.follower.localizer.pose());
                    robot.follower.hold(shootingHoldPose(recoverActual, recoverTarget));
                    settle = new SettleWindow(now, Constants.Tree.Shoot.SHOOT_SETTLE_MS);
                    phase = Phase.SETTLE;
                    break;
                case FEED:
                    if (feed.execute()) return;
                    robot.recordLegTiming(String.format(
                            "Tree shoot %s feed: %.0f ms outcome=%s",
                            intendedSide, elapsedMs(now, phaseStarted), feed.outcome()));
                    // Decision error was captured at the VISION decision
                    // (lastPositionError, for this shot side: a switch or
                    // recovery re-decides and overwrites it). Arrival
                    // verified then counts even if align/feed drifted
                    // the pose past tolerance by feed end.
                    double feedEndError = robot.getPose().distance(TreeState.poseFor(shotSide));
                    boolean positionVerified = positionVerified(lastPositionError, feedEndError);
                    state.recordShotPositionErrors(lastPositionError, feedEndError);
                    if (positionVerified && feedEndError > Constants.Tree.Shoot.POSITION_TOLERANCE_IN) {
                        warn("Pose drifted past tolerance during feed (decision "
                                + lastPositionError + " in, feed end " + feedEndError
                                + " in); arrival was verified at decision");
                    }
                    if (feed.attempted()) {
                        state.recordAttempt(shotSide, feed.outcome(), poseSettled, tagSeen, positionVerified);
                        // Publish selection inputs together, so the reactive tree cannot
                        // preempt this leg between its batch and intake bookkeeping.
                        state.markIntakeDone(intakeArea);
                        robot.telemetry.addData("Tree batch result",
                                "%s; settled=%s tagSeen=%s decisionErr=%.3f in feedEndErr=%.3f in; scores UNCONFIRMED",
                                feed.outcome(), poseSettled, tagSeen, lastPositionError, feedEndError);
                    } else if (feed.outcome() == ShooterCommands.ShotOutcome.SKIPPED) {
                        // Zero-target shot: nothing was fed, so no batch was
                        // attempted and the tip model must not advance — but
                        // the leg is still consumed (its intake area is
                        // marked done) so selection moves on instead of
                        // re-selecting the skipped leg.
                        state.recordSkippedShot(shotSide, poseSettled, tagSeen, positionVerified);
                        state.markIntakeDone(intakeArea);
                        robot.telemetry.addData("Tree batch skipped",
                                "zero shooter target; pollen still loaded, moving on");
                    } else {
                        state.abortControlPath("Feed ended without a completed batch attempt: " + feed.outcome());
                    }
                    state.clearPostSwitchShotPending();
                    phase = Phase.DONE;
                    break;
                case DONE:
                    break;
            }
        }

        /**
         * One bounded, collision-checked transit drive back to the
         * intended shoot pose after a short approach. Returns false
         * (caller blind-feeds) when no route exists from the measured
         * pose.
         */
        private boolean beginRecovery() {
            Path path;
            try {
                path = robot.field.generateTransitPath(
                        robot.getPose(), TreeState.poseFor(shotSide));
            } catch (RuntimeException e) {
                warn("Recovery route failed (" + e.getMessage()
                        + "); blind batch from current side");
                return false;
            }
            recovered = true;
            recoveryAttempts++;
            recovery = DrivetrainCommands.followWithTimeout(robot, "Tree recovery", () -> path,
                    Constants.Tree.Shoot.SHOOT_APPROACH_TIMEOUT_MS, robot.clock);
            warn("Approach short of shoot pose; recovering to intended side before deciding");
            phase = Phase.RECOVER;
            return true;
        }

        private void beginFeed() {
            // Lineup decided: tags are not read during the feed.
            ShooterCommands.releaseArducam(robot);
            poseSettled = poseSettled
                    && settledAt(robot, TreeState.poseFor(shotSide), Constants.Tree.Shoot.POSITION_TOLERANCE_IN);
            if (!poseSettled) warn("Feeding a planned attempt without measured pose readiness");
            feed = ShooterCommands.shootAllPollen(robot);
            phase = Phase.FEED;
        }

        private void warn(String reason) {
            robot.telemetry.addData("Tree shooting WARNING", reason);
        }

        @Override public boolean isRunning() { return phase != Phase.DONE; }

        @Override public void end(EndCondition condition) {
            // Every exit path releases streaming demand (idempotent;
            // beginFeed already released on the natural path).
            ShooterCommands.releaseArducam(robot);
            if (condition == EndCondition.INTERRUPTED) {
                if (phase == Phase.SWITCH && sideSwitch != null) {
                    sideSwitch.invalidate();
                    state.abortControlPath("Side switch interrupted before verified destination");
                }
                if (phase == Phase.RECOVER && recovery != null) recovery.invalidate();
                if (feed != null) feed.invalidate();
                robot.follower.stop();
            }
            if (condition == EndCondition.INTERRUPTED || state.controlPathAborted()) {
                robot.follower.stop();
                try {
                    robot.transfer.stopImmediately();
                } finally {
                    robot.intake.stopImmediately();
                }
            }
        }
    }

    public enum SwitchOutcome { NOT_STARTED, RUNNING, REACHED, ABORTED, INTERRUPTED }

    /**
     * Owns follower control through turn-in, bounded corridor travel and turn-out.
     * No strict drivetrain command exceptions are caught or converted into success.
     */
    public static SideSwitchCommand switchSides(Robot robot, Position fromSide) {
        // TEST harness: stage caps are match-tuned (sum 5.2 s); the
        // slow ftcsim plant expires them mid-corridor, aborting the
        // control path and parking the all-variants sim early
        // (2026-12-29). Scale caps in TEST only.
        double timeoutScale = robot.robotMode == RobotMode.TEST ? 4.0 : 1.0;
        return new SideSwitchCommand(robot.follower, fromSide,
                reason -> robot.telemetry.addData("Tree side switch ABORTED", reason),
                robot.clock, timeoutScale);
    }

    // Stage timeout caps for the side switch. Measured in the sim
    // plant (both directions, 2026-12-28): turn-in 1.68 s, corridor
    // traverse 1.98-2.08 s, arrival settle 0.58-0.78 s, total
    // 4.54-4.64 s against the 4.7 s CORRIDOR_BUDGET_MS the start
    // gate budgets with. The old stage timeouts summed to 16.5 s
    // (2.5 + 10 + 1.5 + 2.5 re-hold), so a slow switch could run
    // far past its budget and meet the park trigger inside the
    // corridor (auto review e9d0485, finding 8). These caps give
    // each stage headroom over its measured time and sum to
    // 5.2 s, near the budget; the stage-3 re-hold of the same
    // pose is removed (arrival settle already dwells on it). Each
    // cap is also min-ed with its Common.kt leaf at the use site,
    // so lowering a leaf there still tightens the switch.
    static final double SWITCH_TURN_IN_TIMEOUT_MS = 1850.0;
    static final double SWITCH_TRAVERSE_CAP_MS = 2250.0;
    // 1100, not 850: integrated with the garden aim-heading change
    // (69.4 deg) the Partner sim arrival settle exceeded 850 ms and
    // aborted the switch; 1100 keeps the cap sum at budget + 500.
    static final double SWITCH_ARRIVAL_SETTLE_TIMEOUT_MS = 1100.0;

    public static final class SideSwitchCommand extends Command {
        private final Follower follower;
        private final Consumer<String> warning;
        private final Clock clock;
        private final double timeoutScale;
        private final Pose fromPose;
        private final Pose toPose;
        private final Path path;
        private SwitchOutcome outcome = SwitchOutcome.NOT_STARTED;
        private String failure = "";
        private int stage;
        private Pose turnPose;
        private SettleWindow settle;
        private long pathRunId;

        SideSwitchCommand(Follower follower, Position fromSide, Consumer<String> warning, Clock clock) {
            this(follower, fromSide, warning, clock, 1.0);
        }

        SideSwitchCommand(Follower follower, Position fromSide, Consumer<String> warning,
                          Clock clock, double timeoutScale) {
            this.follower = follower;
            this.warning = warning;
            this.clock = clock;
            this.timeoutScale = timeoutScale;
            fromPose = pedroPose(TreeState.poseFor(fromSide));
            toPose = pedroPose(TreeState.poseFor(TreeState.otherShootPosition(fromSide)));
            Pose wpFrom = fromSide == Position.GARDEN_SHOOT ? Constants.PathPoses.underHiveSouth : Constants.PathPoses.underHiveNorth;
            Pose wpTo = fromSide == Position.GARDEN_SHOOT ? Constants.PathPoses.underHiveNorth : Constants.PathPoses.underHiveSouth;
            // Reverse tangential: the robot turns to face the destination
            // shoot heading, then backs up the corridor (nose opposite the
            // direction of travel). The interpolator latches reversed from
            // the initial tangent, so it follows the reversed tangent along
            // the corridor and ends facing the destination heading.
            //
            // Polyline of straight legs, not Paths.through: the single
            // Bezier fitted through these four points overshoots 13.6 in
            // past the loading shoot pose (y 133.6 red / 7.9 blue) with a
            // heading-flip cusp at t~0.12, because the first waypoint is
            // only 8 in from the start while the corridor leg is 80 in.
            // From loading, that cusp is at the START of the switch: the
            // follower oscillates around it and the traverse times out
            // (Garden Solo sim, 2026-12-20). From garden the same
            // overshoot sits at the end, where endpoint hold masks it.
            // The CompoundCurve of lines is the verified polyline with
            // zero deviation, the same construction Field.transitPath
            // uses for exactly this Bezier-overshoot reason.
            List<Curve> legs = Arrays.asList(
                    Paths.line(fromPose, wpFrom).curve,
                    Paths.line(wpFrom, wpTo).curve,
                    Paths.line(wpTo, toPose).curve);
            path = Paths.path(new CompoundCurve(legs))
                    .heading(CommonKt.reversingTangent(toPose.heading(), toPose.heading(),
                            Constants.Values.fastInterpolationStartTValue,
                            Constants.Values.fastInterpolationEndTValue));
            addRequirements(follower);
        }

        public SwitchOutcome outcome() { return outcome; }
        public boolean reachedDestination() { return outcome == SwitchOutcome.REACHED; }
        public String failureReason() { return failure; }

        @Override public void start() {
            outcome = SwitchOutcome.RUNNING;
            failure = "";
            stage = 0;
            if (!(follower.localizer.pose().distance(fromPose) <= Constants.Tree.SideSwitch.SWITCH_POSITION_TOLERANCE_IN)) {
                abort("Side switch start pose not reached");
                return;
            }
            turnPose = fromPose.withHeading(toPose.heading());
            follower.hold(turnPose);
            settle = new SettleWindow(clock.nowNanos(), timeoutScale * Math.min(
                    Constants.Timings.flowerTurnTimeoutMs, SWITCH_TURN_IN_TIMEOUT_MS));
        }

        @Override public void loop() {
            if (outcome != SwitchOutcome.RUNNING) return;
            long now = clock.nowNanos();
            if (stage == 1) {
                // No follower.idle() check here: the follower goes IDLE on
                // natural path completion (update() calls stop() when the
                // path tracker finishes with holdEnd=false), so an idle
                // check would abort the whole auto on the corridor leg's
                // normal arrival. A genuinely replaced control still aborts
                // via pathRunId/manual; a mid-corridor stop aborts via the
                // "parametric end without measured destination arrival"
                // check below.
                if (follower.pathRunId() != pathRunId || follower.manual()) {
                    abort("Side switch corridor control replaced");
                    return;
                }
                // Parametric end only changes control to endpoint hold; it never authorizes shooting.
                // The closest point can reach t=1 while the robot is
                // still a few inches short and moving (measured 2.8 in
                // in the sim plant), so arrival is verified by the
                // hold/settle stages below, not at this instant; only a
                // parametric end far from the destination (control lost
                // or replaced) aborts here.
                if (follower.hasPathProgress() && follower.atParametricEnd()) {
                    if (!(follower.localizer.pose().distance(toPose) <= Constants.Tree.SideSwitch.SWITCH_POSITION_TOLERANCE_IN)) {
                        abort("Side switch parametric end without measured destination arrival");
                        return;
                    }
                    follower.hold(toPose);
                    stage = 2;
                    settle = new SettleWindow(now, timeoutScale * Math.min(
                            Constants.Tree.Shoot.SHOOT_SETTLE_MS,
                            SWITCH_ARRIVAL_SETTLE_TIMEOUT_MS));
                } else if (settle.timedOut(now)) {
                    abort("Side switch corridor traversal timed out");
                }
                return;
            }
            Pose target = stage == 0 ? turnPose : toPose;
            if (settle.settled(settledAt(follower, target, Constants.Tree.SideSwitch.SWITCH_POSITION_TOLERANCE_IN), now)) {
                if (stage == 0) {
                    follower.follow(path);
                    pathRunId = follower.pathRunId();
                    stage = 1;
                    settle = new SettleWindow(now, timeoutScale * Math.min(
                            Constants.Tree.SideSwitch.SWITCH_TRAVERSE_TIMEOUT_MS,
                            SWITCH_TRAVERSE_CAP_MS));
                } else {
                    // Stage 2 arrival settle dwelled on toPose with
                    // the destination heading; the old stage 3
                    // re-held the identical pose for up to another
                    // flowerTurnTimeoutMs and verified nothing new.
                    outcome = SwitchOutcome.REACHED;
                }
            } else if (settle.timedOut(now)) {
                abort("Side switch did not physically settle at stage " + stage);
            }
        }

        private void abort(String reason) {
            failure = reason;
            outcome = SwitchOutcome.ABORTED;
            follower.stop();
            warning.accept(reason);
        }

        @Override public boolean isRunning() { return outcome == SwitchOutcome.RUNNING; }

        @Override public void end(EndCondition condition) {
            if (condition == EndCondition.INTERRUPTED) {
                failure = "Side switch interrupted";
                outcome = SwitchOutcome.INTERRUPTED;
                follower.stop();
            }
        }
    }

    /** Reposition only commits the new tree position after measured arrival. */
    public static Command reposition(Robot robot, TreeState state) {
        return new Command() {
            private SideSwitchCommand inner;
            private boolean done;
            private Position target;

            { addRequirements(robot.follower); }

            @Override public void start() {
                done = state.controlPathAborted();
                inner = null;
                if (done) return;
                target = TreeState.otherShootPosition(state.position());
                inner = switchSides(robot, state.position());
            }

            @Override public void loop() {
                if (done || inner.execute()) return;
                if (inner.reachedDestination()) state.setPosition(target);
                else state.abortControlPath(inner.failureReason());
                done = true;
            }

            @Override public boolean isRunning() { return !done; }

            @Override public void end(EndCondition condition) {
                if (condition == EndCondition.INTERRUPTED && inner != null && !done) {
                    inner.invalidate();
                    state.abortControlPath("Reposition interrupted before verified destination");
                }
            }
        };
    }
}
