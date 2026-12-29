package org.firstinspires.ftc.teamcode.planners.commands;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Follower;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import com.rmsftc.utils.Clock;
import java.util.function.Consumer;
import java.util.function.Supplier;

/** Drive commands own the follower until completion; cancellation stops it immediately. */
public class DrivetrainCommands {

    static class FollowCommand extends Command {
        private final Follower follower;
        private final Supplier<Path> pathSupplier;
        private final double timeoutMs;
        private final double dwellMs;
        private final boolean stopOnCompletion;
        private final boolean strict;
        private final double[] tolerances;
        private final Clock clock;
        private final String label;
        private final Consumer<String> onTimeout;
        private final Consumer<String> onTiming;
        private final double earlyEndCompletion;
        private final double earlyEndDistanceIn;
        private final double dwellHeadingToleranceRad;
        private double dwellHeadingErrorDeg = Double.NaN;
        private boolean earlyEnded;
        private boolean timingRecorded;
        private boolean timeoutLatched;
        private Pose target;
        private long runId;
        private long started;
        private long dwellStarted;
        private boolean dwelling;
        private boolean done;
        private boolean degraded; // timed out or control replaced: end() must stop, not hold the target

        FollowCommand(Follower follower, Supplier<Path> pathSupplier, double timeoutMs,
                      double dwellMs, boolean stopOnCompletion, boolean strict,
                      double[] tolerances, Clock clock) {
            this(follower, pathSupplier, timeoutMs, dwellMs, stopOnCompletion, strict,
                    tolerances, clock, null, null, null, 1.0, 0, Double.NaN);
        }

        FollowCommand(Follower follower, Supplier<Path> pathSupplier, double timeoutMs,
                      double dwellMs, boolean stopOnCompletion, boolean strict,
                      double[] tolerances, Clock clock, String label,
                      Consumer<String> onTimeout) {
            this(follower, pathSupplier, timeoutMs, dwellMs, stopOnCompletion, strict,
                    tolerances, clock, label, onTimeout, null, 1.0, 0, Double.NaN);
        }

        FollowCommand(Follower follower, Supplier<Path> pathSupplier, double timeoutMs,
                      double dwellMs, boolean stopOnCompletion, boolean strict,
                      double[] tolerances, Clock clock, String label,
                      Consumer<String> onTimeout, Consumer<String> onTiming,
                      double earlyEndCompletion, double earlyEndDistanceIn) {
            this(follower, pathSupplier, timeoutMs, dwellMs, stopOnCompletion, strict,
                    tolerances, clock, label, onTimeout, onTiming,
                    earlyEndCompletion, earlyEndDistanceIn, Double.NaN);
        }

        FollowCommand(Follower follower, Supplier<Path> pathSupplier, double timeoutMs,
                      double dwellMs, boolean stopOnCompletion, boolean strict,
                      double[] tolerances, Clock clock, String label,
                      Consumer<String> onTimeout, Consumer<String> onTiming,
                      double earlyEndCompletion, double earlyEndDistanceIn,
                      double dwellHeadingToleranceRad) {
            this.follower = Objects.requireNonNull(follower);
            this.pathSupplier = Objects.requireNonNull(pathSupplier);
            this.timeoutMs = timeoutMs;
            this.dwellMs = dwellMs;
            this.stopOnCompletion = stopOnCompletion;
            this.strict = strict;
            this.tolerances = tolerances;
            this.clock = Objects.requireNonNull(clock);
            this.label = label;
            this.onTimeout = onTimeout;
            this.onTiming = onTiming;
            this.earlyEndCompletion = earlyEndCompletion;
            this.earlyEndDistanceIn = earlyEndDistanceIn;
            this.dwellHeadingToleranceRad = dwellHeadingToleranceRad;
            addRequirements(follower);
        }

        @Override public void start() {
            done = false;
            dwelling = false;
            degraded = false;
            timeoutLatched = false;
            earlyEnded = false;
            timingRecorded = false;
            started = clock.nowNanos();
            boolean initialized = false;
            try {
                Path path = Objects.requireNonNull(pathSupplier.get(), "Path supplier returned null");
                target = path.endPose();
                follower.follow(path);
                runId = follower.pathRunId();
                initialized = true;
            } finally {
                if (!initialized) follower.stop();
            }
        }

        @Override public void loop() {
            if (done) return;
            boolean pathCompleted = follower.hasPathProgress() && follower.completion() >= 1;
            if (follower.pathRunId() != runId || follower.manual() || (follower.idle() && !pathCompleted)) {
                // Control was taken over (or the path ended early): stop and
                // degrade — complete the command so the sequence continues
                // from wherever the robot actually is, instead of killing
                // the whole OpMode with an exception.
                follower.stop();
                degraded = true;
                done = true;
                return;
            }
            if (strict && follower.idle() && pathCompleted) follower.hold(target);
            long now = clock.nowNanos();
            if (!dwelling) {
                // Completion-threshold end (2026-12-28): at/after the
                // early-end completion AND within the early-end
                // distance of the target, the tail crawl is skipped
                // and settle absorbs the rest. Both gates required;
                // strict settled follows never early-end.
                boolean earlyEnd = !strict && earlyEndCompletion < 1.0
                        && follower.hasPathProgress()
                        && target != null
                        && earlyEndReady(follower.completion(),
                                follower.localizer.pose().distance(target),
                                earlyEndCompletion, earlyEndDistanceIn);
                if (earlyEnd) earlyEnded = true;
                // Dwell heading gate (flower intake, 2026-12-28): at
                // parametric end with heading still lagging the flower
                // heading (north flower 180), keep following -- the
                // follower holds the end pose and finishes the turn --
                // instead of starting the collection dwell sideways.
                // Bounded by the same timeout: on timeout the dwell
                // starts anyway, as before. NaN tolerance = no gate.
                boolean headingReady = !Double.isFinite(dwellHeadingToleranceRad)
                        || target == null
                        || headingGateReady(
                                follower.localizer.pose().heading() - target.heading(),
                                dwellHeadingToleranceRad);
                boolean ready = (earlyEnd
                        || (follower.hasPathProgress() && follower.atParametricEnd()
                                && headingReady))
                        && (!strict || follower.isPoseSettled(target,
                        tolerances[0], tolerances[1], tolerances[2], tolerances[3]));
                if (!ready && elapsedMs(now, started) < timeoutMs) return;
                if (!ready && strict) {
                    latchTimeout();
                    // Timeout: stop and degrade — complete the command so the
                    // sequence continues from the actual pose, instead of
                    // killing the whole OpMode with an exception.
                    follower.stop();
                    degraded = true;
                    done = true;
                    return;
                }
                if (!ready) latchTimeout();
                if (target != null) {
                    double err = follower.localizer.pose().heading() - target.heading();
                    dwellHeadingErrorDeg = Math.toDegrees(
                            Math.atan2(Math.sin(err), Math.cos(err)));
                }
                dwelling = true;
                dwellStarted = now;
            }
            done = elapsedMs(now, dwellStarted) >= dwellMs;
        }

        @Override public boolean isRunning() { return !done; }

        // First timeout per run is reported with leg label, pose and
        // completion so a silently-degraded leg is identifiable after
        // the fact; the consumer (Robot) latches it for telemetry.
        private void latchTimeout() {
            if (timeoutLatched || onTimeout == null) return;
            timeoutLatched = true;
            Pose pose = follower.localizer.pose();
            onTimeout.accept(String.format(
                    "%s: follow timed out after %.0f ms at (%.1f, %.1f, %.0f deg), "
                            + "completion %.2f, target (%.1f, %.1f, %.0f deg)",
                    label == null ? "follow" : label, timeoutMs,
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                    follower.completion(),
                    target == null ? Double.NaN : target.x(),
                    target == null ? Double.NaN : target.y(),
                    target == null ? Double.NaN : Math.toDegrees(target.heading())));
        }

        @Override public void end(EndCondition condition) {
            if (!timingRecorded && onTiming != null) {
                timingRecorded = true;
                onTiming.accept(String.format(
                        "%s: %.0f ms, completion %.2f%s%s%s%s",
                        label == null ? "follow" : label,
                        elapsedMs(clock.nowNanos(), started),
                        follower.completion(),
                        dwellMs > 0 ? String.format(" (dwell %.0f ms)", dwellMs) : "",
                        earlyEnded ? " early-end" : "",
                        timeoutLatched ? " TIMEOUT" : "",
                        Double.isFinite(dwellHeadingToleranceRad)
                                && Double.isFinite(dwellHeadingErrorDeg)
                                ? String.format(" dwellHeadingErr %.0f deg",
                                        dwellHeadingErrorDeg)
                                : ""));
            }
            follower.finishPathCommand(runId);
            if (degraded || condition == EndCondition.INTERRUPTED || stopOnCompletion
                    || !follower.atParametricEnd()) {
                follower.stop();
            } else if (strict) {
                follower.hold(target);
            }
        }
    }

    /** Pure dwell heading gate: wrap-safe error within tolerance. */
    public static boolean headingGateReady(double headingErrorRad, double toleranceRad) {
        return Double.isFinite(headingErrorRad) && Double.isFinite(toleranceRad)
                && Math.abs(Math.atan2(Math.sin(headingErrorRad),
                        Math.cos(headingErrorRad))) <= toleranceRad;
    }

    /** Pure early-end gate: both completion and distance must pass. */
    public static boolean earlyEndReady(double completion, double distanceIn,
                                 double earlyEndCompletion, double earlyEndDistanceIn) {
        return Double.isFinite(completion) && Double.isFinite(distanceIn)
                && completion >= earlyEndCompletion
                && distanceIn <= earlyEndDistanceIn;
    }

    static class TurnCommand extends Command {
        private final Follower follower;
        private final double heading;
        private final double timeoutMs;
        private final double[] tolerances;
        private final Clock clock;
        private final String label;
        private final Consumer<String> onTiming;
        private long started;
        private boolean ready;
        private boolean timedOut;

        TurnCommand(Follower follower, double heading, double timeoutMs,
                    double[] tolerances, Clock clock) {
            this(follower, heading, timeoutMs, tolerances, clock, null, null);
        }

        TurnCommand(Follower follower, double heading, double timeoutMs,
                    double[] tolerances, Clock clock, String label,
                    Consumer<String> onTiming) {
            this.follower = Objects.requireNonNull(follower);
            if (!Double.isFinite(heading)) throw new IllegalArgumentException("Heading must be finite");
            this.heading = heading;
            this.timeoutMs = timeoutMs;
            this.tolerances = tolerances;
            this.clock = Objects.requireNonNull(clock);
            this.label = label;
            this.onTiming = onTiming;
            addRequirements(follower);
        }

        @Override public void start() {
            ready = false;
            timedOut = false;
            started = clock.nowNanos();
            Pose current = follower.localizer.pose();
            follower.hold(new Pose(current.x(), current.y(), heading));
        }

        @Override public void loop() {
            ready = follower.holding() && follower.hasControlUpdate()
                    && follower.isHeadingSettled(heading, tolerances[0], tolerances[1], tolerances[2]);
            if (!ready && elapsedMs(clock.nowNanos(), started) >= timeoutMs) {
                // Timeout: stop and degrade — complete the turn so the
                // sequence continues from the actual heading, instead of
                // killing the whole OpMode with an exception.
                follower.stop();
                timedOut = true;
                ready = true;
            }
        }

        @Override public boolean isRunning() { return !ready; }

        @Override public void end(EndCondition condition) {
            if (onTiming != null) {
                onTiming.accept(String.format(
                        "%s: heading-finish %.0f ms%s, heading err %.1f deg",
                        label == null ? "turn" : label,
                        elapsedMs(clock.nowNanos(), started),
                        timedOut ? " TIMEOUT" : "",
                        Math.toDegrees(wrapAngle(
                                follower.localizer.pose().heading() - heading))));
            }
            if (condition == EndCondition.INTERRUPTED) follower.stop();
        }
    }

    /**
     * Turn in place for most of the way to the flower heading
     * (2026-12-28, Shlok): hold the intermediate heading that leaves
     * Constants.Values.flowerTurnMostRemainingRad to finish while
     * driving in, and end as soon as the heading error is inside
     * the wider exit gate (Constants.Values
     * .flowerTurnMostExitGateRad, 38 deg vs the 30 deg remainder;
     * review finding 5) -- no settle wait, so the drive-in starts
     * while the robot is still turning and the motion is one
     * smooth arc. Gating exit at exactly the remainder meant the
     * turn only ended on overshoot or the 2.5 s timeout.
     * Timeout degrades to driving in anyway (the outbound blend +
     * arrival heading gate finish the turn).
     */
    static class TurnMostCommand extends Command {
        private final Follower follower;
        private final double flowerHeading;
        private final double remainingRad;
        private final double exitGateRad;
        private final double timeoutMs;
        private final Clock clock;
        private final String label;
        private final Consumer<String> onTiming;
        private long started;
        private boolean done;
        private boolean timedOut;

        TurnMostCommand(Follower follower, double flowerHeading, double remainingRad,
                        double exitGateRad,
                        double timeoutMs, Clock clock, String label,
                        Consumer<String> onTiming) {
            this.follower = Objects.requireNonNull(follower);
            if (!Double.isFinite(flowerHeading) || !Double.isFinite(remainingRad)
                    || remainingRad < 0 || !Double.isFinite(exitGateRad)
                    || exitGateRad < remainingRad) {
                throw new IllegalArgumentException(
                        "Flower heading/remaining/exit gate must be finite, exit >= remaining");
            }
            this.flowerHeading = flowerHeading;
            this.remainingRad = remainingRad;
            this.exitGateRad = exitGateRad;
            this.timeoutMs = timeoutMs;
            this.clock = Objects.requireNonNull(clock);
            this.label = label;
            this.onTiming = onTiming;
            addRequirements(follower);
        }

        @Override public void start() {
            done = false;
            timedOut = false;
            started = clock.nowNanos();
            Pose current = follower.localizer.pose();
            double intermediate = turnMostHeading(
                    current.heading(), flowerHeading, remainingRad);
            follower.hold(new Pose(current.x(), current.y(), intermediate));
        }

        @Override public void loop() {
            if (done) return;
            double error = follower.localizer.pose().heading() - flowerHeading;
            if (headingGateReady(error, exitGateRad)) {
                done = true;
                return;
            }
            if (elapsedMs(clock.nowNanos(), started) >= timeoutMs) {
                timedOut = true;
                done = true;
            }
        }

        @Override public boolean isRunning() { return !done; }

        @Override public void end(EndCondition condition) {
            if (onTiming != null) {
                onTiming.accept(String.format(
                        "%s: turn-most %.0f ms%s, heading err %.0f deg",
                        label == null ? "flower" : label,
                        elapsedMs(clock.nowNanos(), started),
                        timedOut ? " TIMEOUT" : "",
                        Math.toDegrees(wrapAngle(
                                follower.localizer.pose().heading() - flowerHeading))));
            }
            if (condition == EndCondition.INTERRUPTED) follower.stop();
        }
    }

    /**
     * Jiggle at the flower (2026-12-28, Shlok): right after driving
     * in finishes, oscillate the heading +/- amplitude for count
     * full cycles, then back to the flower heading, holding position
     * at the flower. Intake stays on and the deployer stays down
     * (the leg sequence owns both). Each swing advances as soon as
     * the heading is within tolerance of its target -- no settle
     * pause -- or after the per-swing timeout, so a wedged robot
     * gives up and returns instead of hanging. The whole jiggle is
     * bounded by maxMs (2026-12-28, Shlok: 1.2 s total): each
     * swing's timeout is scaled by its heading distance so every
     * swing target fits inside the bound with the long
     * extreme-to-extreme swings getting proportionally more time
     * than the short first/last/center swings (review finding 9:
     * equal 171 ms slices starved the 60 deg swings), and a hard
     * deadline ends the jiggle at maxMs even mid-swing.
     */
    static class JiggleCommand extends Command {
        private final Follower follower;
        private final List<Double> targets;
        private final double toleranceRad;
        private final List<Double> swingTimeoutsMs;
        private final double maxMs;
        private boolean deadlineHit;
        private final Clock clock;
        private final String label;
        private final Consumer<String> onTiming;
        private int index;
        private long swingStarted;
        private long started;
        private boolean done;
        private int swingsTimedOut;

        JiggleCommand(Follower follower, double centerHeading, double amplitudeRad,
                      int count, double toleranceRad, double swingTimeoutMs,
                      double maxMs,
                      Clock clock, String label, Consumer<String> onTiming) {
            this.follower = Objects.requireNonNull(follower);
            this.targets = jiggleTargets(centerHeading, amplitudeRad, count);
            this.toleranceRad = toleranceRad;
            this.maxMs = maxMs;
            // Scale each swing's timeout by its heading distance
            // from the previous target (center for the first) so
            // all swings fit inside the total bound and the long
            // swings get the time they need; no swing exceeds the
            // caller's per-swing cap. The deadline in loop() is
            // the hard backstop either way.
            this.swingTimeoutsMs = jiggleSwingTimeoutsMs(
                    centerHeading, targets, swingTimeoutMs, maxMs);
            this.clock = Objects.requireNonNull(clock);
            this.label = label;
            this.onTiming = onTiming;
            addRequirements(follower);
        }

        @Override public void start() {
            index = 0;
            swingsTimedOut = 0;
            deadlineHit = false;
            done = targets.isEmpty();
            started = clock.nowNanos();
            swingStarted = started;
            if (!done) holdTarget();
        }

        private void holdTarget() {
            Pose current = follower.localizer.pose();
            follower.hold(new Pose(current.x(), current.y(), targets.get(index)));
        }

        @Override public void loop() {
            if (done) return;
            if (elapsedMs(clock.nowNanos(), started) >= maxMs) {
                deadlineHit = true;
                done = true;
                return;
            }
            double error = follower.localizer.pose().heading() - targets.get(index);
            boolean reached = headingGateReady(error, toleranceRad);
            boolean timedOut = elapsedMs(clock.nowNanos(), swingStarted)
                    >= swingTimeoutsMs.get(index);
            if (!reached && !timedOut) return;
            if (timedOut && !reached) swingsTimedOut++;
            index++;
            if (index >= targets.size()) {
                done = true;
                return;
            }
            swingStarted = clock.nowNanos();
            holdTarget();
        }

        @Override public boolean isRunning() { return !done; }

        @Override public void end(EndCondition condition) {
            if (onTiming != null) {
                onTiming.accept(String.format(
                        "%s: jiggle %.0f ms, %d swings%s",
                        label == null ? "flower" : label,
                        elapsedMs(clock.nowNanos(), started),
                        targets.size(),
                        (swingsTimedOut > 0
                                ? " (" + swingsTimedOut + " swing timeouts)" : "")
                                + (deadlineHit ? " DEADLINE" : "")));
            }
            if (condition == EndCondition.INTERRUPTED) follower.stop();
        }
    }

    /** Wrap an angle to [-pi, pi]. Pure. */
    public static double wrapAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    /**
     * Intermediate heading after turning in place for most of the
     * way from start to flower: leaves exactly remainingRad of the
     * shortest-arc turn, or start itself when the whole turn is
     * already within the remainder. Pure; mirrors
     * CommonKt.flowerTurnMostHeading (path blend start).
     */
    public static double turnMostHeading(double startHeading, double flowerHeading,
                                         double remainingRad) {
        double delta = wrapAngle(flowerHeading - startHeading);
        if (Math.abs(delta) <= remainingRad) return startHeading;
        return flowerHeading - Math.signum(delta) * remainingRad;
    }

    /**
     * Jiggle swing targets: count full +/- cycles around the center
     * heading, then back to center. Pure.
     */
    public static List<Double> jiggleTargets(double centerHeading, double amplitudeRad,
                                             int count) {
        if (!Double.isFinite(centerHeading) || !Double.isFinite(amplitudeRad)
                || amplitudeRad < 0 || count < 0) {
            throw new IllegalArgumentException("Jiggle inputs must be finite/nonnegative");
        }
        List<Double> targets = new ArrayList<>();
        for (int i = 0; i < count; i++) {
            targets.add(centerHeading + amplitudeRad);
            targets.add(centerHeading - amplitudeRad);
        }
        if (count > 0) targets.add(centerHeading);
        return targets;
    }

    /**
     * Per-swing jiggle timeouts (ms), scaled by each swing's heading
     * distance from the previous target (center heading for the
     * first) so they sum to at most maxMs and no swing exceeds
     * swingTimeoutCapMs. For the production +/-30 deg x3 jiggle in
     * 1200 ms: distances are 30/60/60/60/60/60/30 deg, giving
     * 100/200/200/200/200/200/100 ms instead of seven equal
     * ~171 ms slices. Pure; tested.
     */
    public static List<Double> jiggleSwingTimeoutsMs(double centerHeading,
                                                     List<Double> targets,
                                                     double swingTimeoutCapMs,
                                                     double maxMs) {
        if (!Double.isFinite(centerHeading) || targets == null
                || !Double.isFinite(swingTimeoutCapMs) || swingTimeoutCapMs < 0
                || !Double.isFinite(maxMs) || maxMs < 0) {
            throw new IllegalArgumentException("Jiggle timeout inputs must be finite/nonnegative");
        }
        List<Double> distances = new ArrayList<>();
        double totalDistance = 0;
        double previous = centerHeading;
        for (double target : targets) {
            if (!Double.isFinite(target)) {
                throw new IllegalArgumentException("Jiggle targets must be finite");
            }
            double distance = Math.abs(wrapAngle(target - previous));
            distances.add(distance);
            totalDistance += distance;
            previous = target;
        }
        List<Double> timeouts = new ArrayList<>();
        for (double distance : distances) {
            double scaled = totalDistance > 0
                    ? maxMs * distance / totalDistance
                    : maxMs / Math.max(1, targets.size());
            timeouts.add(Math.min(swingTimeoutCapMs, scaled));
        }
        return timeouts;
    }

    /** Turn in place most of the way to the flower heading; see TurnMostCommand. */
    public static Command turnMostToFlowerHeading(Robot robot, String label,
                                                  double flowerHeading, Clock clock) {
        return new TurnMostCommand(robot.follower, flowerHeading,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerTurnMostRemainingRad,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerTurnMostExitGateRad,
                org.firstinspires.ftc.teamcode.planners.Constants.Timings
                        .flowerTurnTimeoutMs,
                clock, label, robot::recordLegTiming);
    }

    /** Jiggle at the flower; see JiggleCommand. */
    public static Command jiggleAtFlower(Robot robot, String label,
                                         double flowerHeading, Clock clock) {
        return new JiggleCommand(robot.follower, flowerHeading,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerJiggleAmplitudeRad,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerJiggleCount,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerJiggleAdvanceToleranceRad,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerJiggleSwingTimeoutMs,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerJiggleMaxMs,
                clock, label, robot::recordLegTiming);
    }

    public static Command follow(Follower follower, Path path) {
        return follow(follower, () -> path);
    }

    public static Command follow(Follower follower, Path path, Clock clock) {
        return follow(follower, () -> path, clock);
    }

    /** Parametric completion only, not a safety-critical settled-pose gate. */
    public static Command follow(Follower follower, Supplier<Path> pathSupplier) {
        return follow(follower, pathSupplier, Clock.SYSTEM);
    }

    public static Command follow(Follower follower, Supplier<Path> pathSupplier, Clock clock) {
        return new FollowCommand(follower, pathSupplier, Double.POSITIVE_INFINITY,
                0, false, false, null, clock);
    }

    /** Best-effort path: stops on timeout. For continued pushing use {@link #followForIntake}. */
    public static Command followWithTimeout(Follower follower, Supplier<Path> pathSupplier, double timeoutMs) {
        return followWithTimeout(follower, pathSupplier, timeoutMs, Clock.SYSTEM);
    }

    public static Command followWithTimeout(Follower follower, Supplier<Path> pathSupplier, double timeoutMs, Clock clock) {
        requireDuration(timeoutMs);
        return new FollowCommand(follower, pathSupplier, timeoutMs, 0, false, false, null, clock);
    }

    /** As above, but a timeout is latched on the robot for persistent telemetry. */
    public static Command followWithTimeout(Robot robot, String label,
                                            Supplier<Path> pathSupplier, double timeoutMs, Clock clock) {
        requireDuration(timeoutMs);
        return new FollowCommand(robot.follower, pathSupplier, timeoutMs, 0, false, false,
                null, clock, label, robot::latchFollowTimeout, robot::recordLegTiming,
                1.0, 0);
    }

    /**
     * As {@link #followWithTimeout(Robot, String, Supplier, double, Clock)}
     * but the follow may end at the early-end completion threshold
     * when also close to the end pose (Constants.Values
     * followEarlyEnd*), skipping the brake-at-end tail crawl.
     */
    public static Command followWithTimeoutEarlyEnd(Robot robot, String label,
                                                    Supplier<Path> pathSupplier,
                                                    double timeoutMs, Clock clock) {
        requireDuration(timeoutMs);
        return new FollowCommand(robot.follower, pathSupplier, timeoutMs, 0, false, false,
                null, clock, label, robot::latchFollowTimeout, robot::recordLegTiming,
                org.firstinspires.ftc.teamcode.planners.Constants.Values.followEarlyEndCompletion,
                org.firstinspires.ftc.teamcode.planners.Constants.Values.followEarlyEndDistanceIn);
    }

    /**
     * Keeps path control during a bounded approach and subsequent intake dwell.
     * The dwell begins on parametric completion or approach timeout. Owns the
     * follower throughout; both cancellation and dwell completion stop motion.
     */
    public static Command followForIntake(Follower follower, Supplier<Path> pathSupplier,
                                         double timeoutMs, double dwellMs) {
        return followForIntake(follower, pathSupplier, timeoutMs, dwellMs, Clock.SYSTEM);
    }

    public static Command followForIntake(Follower follower, Supplier<Path> pathSupplier,
                                  double timeoutMs, double dwellMs, Clock clock) {
        requireDuration(timeoutMs);
        requireDuration(dwellMs);
        return new FollowCommand(follower, pathSupplier, timeoutMs, dwellMs, true, false, null, clock);
    }

    /** As above, but an approach timeout is latched on the robot for persistent telemetry. */
    public static Command followForIntake(Robot robot, String label,
                                          Supplier<Path> pathSupplier,
                                          double timeoutMs, double dwellMs, Clock clock) {
        requireDuration(timeoutMs);
        requireDuration(dwellMs);
        return new FollowCommand(robot.follower, pathSupplier, timeoutMs, dwellMs, true,
                false, null, clock, label, robot::latchFollowTimeout,
                robot::recordLegTiming, 1.0, 0);
    }

    /**
     * Flower intake follow: as {@link #followForIntake(Robot, String,
     * Supplier, double, double, Clock)} but the collection dwell
     * waits for the heading to reach the flower heading within
     * Constants.Values.flowerHeadingGateToleranceRad (timeout still
     * bounds it), so a lagging 180-degree blend finishes turning
     * before collection instead of dwelling sideways.
     */
    public static Command followForFlowerIntake(Robot robot, String label,
                                                Supplier<Path> pathSupplier,
                                                double timeoutMs, double dwellMs, Clock clock) {
        requireDuration(timeoutMs);
        requireDuration(dwellMs);
        return new FollowCommand(robot.follower, pathSupplier, timeoutMs, dwellMs, true,
                false, null, clock, label, robot::latchFollowTimeout,
                robot::recordLegTiming, 1.0, 0,
                org.firstinspires.ftc.teamcode.planners.Constants.Values
                        .flowerHeadingGateToleranceRad);
    }

    /** Fails explicitly and stops on timeout; never authorizes a side switch on timeout alone. */
    public static Command followSettledWithTimeout(Follower follower, Supplier<Path> pathSupplier,
                                                   double timeoutMs) {
        return followSettledWithTimeout(follower, pathSupplier, timeoutMs, Clock.SYSTEM);
    }

    public static Command followSettledWithTimeout(Follower follower, Supplier<Path> pathSupplier,
                                                   double timeoutMs, Clock clock) {
        return followSettledWithTimeout(follower, pathSupplier, timeoutMs, org.firstinspires.ftc.teamcode.planners.Constants.Drivetrain.POSITION_TOLERANCE_IN,
                org.firstinspires.ftc.teamcode.planners.Constants.Drivetrain.HEADING_TOLERANCE_RAD, org.firstinspires.ftc.teamcode.planners.Constants.Drivetrain.LINEAR_VELOCITY_TOLERANCE_IN_PER_SEC, org.firstinspires.ftc.teamcode.planners.Constants.Drivetrain.ANGULAR_VELOCITY_TOLERANCE_RAD_PER_SEC, clock);
    }

    public static Command followSettledWithTimeout(Follower follower, Supplier<Path> pathSupplier,
                                                   double timeoutMs, double positionTolerance,
                                                   double headingTolerance, double linearVelocityTolerance,
                                                   double angularVelocityTolerance) {
        return followSettledWithTimeout(follower, pathSupplier, timeoutMs, positionTolerance,
                headingTolerance, linearVelocityTolerance, angularVelocityTolerance, Clock.SYSTEM);
    }

    public static Command followSettledWithTimeout(Follower follower, Supplier<Path> pathSupplier,
                                                   double timeoutMs, double positionTolerance,
                                                   double headingTolerance, double linearVelocityTolerance,
                                                   double angularVelocityTolerance, Clock clock) {
        requireDuration(timeoutMs);
        double[] tolerances = tolerances(positionTolerance, headingTolerance,
                linearVelocityTolerance, angularVelocityTolerance);
        return new FollowCommand(follower, pathSupplier, timeoutMs, 0, false, true, tolerances, clock);
    }

    public static Command turnToHeading(Follower follower, double targetHeadingRadians) {
        return turnToHeading(follower, targetHeadingRadians, Clock.SYSTEM);
    }

    public static Command turnToHeading(Follower follower, double targetHeadingRadians, Clock clock) {
        return new TurnCommand(follower, targetHeadingRadians, Double.POSITIVE_INFINITY,
                tolerances(org.firstinspires.ftc.teamcode.planners.Constants.Drivetrain.HEADING_TOLERANCE_RAD, org.firstinspires.ftc.teamcode.planners.Constants.Drivetrain.LINEAR_VELOCITY_TOLERANCE_IN_PER_SEC, org.firstinspires.ftc.teamcode.planners.Constants.Drivetrain.ANGULAR_VELOCITY_TOLERANCE_RAD_PER_SEC),
                clock);
    }

    /**
     * Heading-finish gate after a flower/garden return (review
     * finding 6, 2026-12-28): tree settle tolerances (3 deg heading,
     * 2 in/s linear, 5 deg/s angular -- Constants.Tree.Shoot)
     * instead of the strict Drivetrain tolerances (0.4 deg,
     * 0.1 in/s, 0.1 rad/s), which could burn the full turn timeout
     * on the robot after every flower leg. The shot that follows
     * re-gates heading itself, so this gate only needs settle-level
     * accuracy. Records a leg-timing line. Timeout degrades to
     * continuing from the actual heading.
     */
    public static Command headingFinish(Robot robot, String label,
                                        double targetHeadingRadians,
                                        double timeoutMs, Clock clock) {
        requireDuration(timeoutMs);
        return new TurnCommand(robot.follower, targetHeadingRadians, timeoutMs,
                treeSettleTolerances(), clock, label, robot::recordLegTiming);
    }

    /** Tree settle tolerances as [headingRad, linearInPerSec, angularRadPerSec]. */
    static double[] treeSettleTolerances() {
        return tolerances(
                Math.toRadians(org.firstinspires.ftc.teamcode.planners.Constants.Tree.Shoot.HEADING_TOLERANCE_DEG),
                org.firstinspires.ftc.teamcode.planners.Constants.Tree.Shoot.LINEAR_SPEED_TOLERANCE_IN_PER_SEC,
                Math.toRadians(org.firstinspires.ftc.teamcode.planners.Constants.Tree.Shoot.ANGULAR_SPEED_TOLERANCE_DEG_PER_SEC));
    }

    /**
     * Bounded heading turn at tree settle tolerances (see
     * {@link #headingFinish}); timeout degrades to continuing from
     * the actual heading. Kept for callers without a leg label.
     */
    public static Command turnToHeadingWithTimeout(Follower follower, double targetHeadingRadians,
                                                   double timeoutMs) {
        return turnToHeadingWithTimeout(follower, targetHeadingRadians, timeoutMs, Clock.SYSTEM);
    }

    public static Command turnToHeadingWithTimeout(Follower follower, double targetHeadingRadians,
                                                   double timeoutMs, Clock clock) {
        requireDuration(timeoutMs);
        return new TurnCommand(follower, targetHeadingRadians, timeoutMs,
                treeSettleTolerances(), clock);
    }

    public static Command turnToHeadingWithTimeout(Follower follower, double targetHeadingRadians,
                                                   double timeoutMs, double headingTolerance,
                                                   double linearVelocityTolerance, double angularVelocityTolerance) {
        return turnToHeadingWithTimeout(follower, targetHeadingRadians, timeoutMs, headingTolerance,
                linearVelocityTolerance, angularVelocityTolerance, Clock.SYSTEM);
    }

    public static Command turnToHeadingWithTimeout(Follower follower, double targetHeadingRadians,
                                                   double timeoutMs, double headingTolerance,
                                                   double linearVelocityTolerance, double angularVelocityTolerance,
                                                   Clock clock) {
        requireDuration(timeoutMs);
        return new TurnCommand(follower, targetHeadingRadians, timeoutMs,
                tolerances(headingTolerance, linearVelocityTolerance, angularVelocityTolerance), clock);
    }

    /**
     * List follow first in a parallel group. A missed threshold is skipped when
     * that path command ends (including timeout), rather than blocking the group.
     */
    public static Command runAtCompletion(Robot robot, double tValue, Runnable action) {
        return runAtCompletion(robot.follower, tValue, action);
    }

    public static Command runAtCompletion(Follower follower, double tValue, Runnable action) {
        Objects.requireNonNull(follower);
        Objects.requireNonNull(action);
        if (!Double.isFinite(tValue) || tValue < 0 || tValue > 1) {
            throw new IllegalArgumentException("Path completion threshold must be in [0, 1]");
        }
        return new Command() {
            private boolean done;
            private long runId;

            @Override public void start() {
                done = false;
                runId = follower.pathRunId();
            }

            @Override public void loop() {
                if (done) return;
                if (runId != follower.pathRunId()) {
                    done = true;
                    return;
                }
                if (follower.hasPathProgress() && follower.completion() >= tValue) {
                    done = true;
                    boolean completed = false;
                    try {
                        action.run();
                        completed = true;
                    } finally {
                        if (!completed) follower.stop();
                    }
                } else if (follower.pathRunFinished()) {
                    done = true;
                }
            }

            @Override public boolean isRunning() { return !done; }
            @Override public void end(EndCondition condition) { }
        };
    }

    public static Command setMaxPowerOnFly(Robot robot, double tValue, double newPower) {
        if (!Double.isFinite(newPower) || newPower < 0 || newPower > 1) {
            throw new IllegalArgumentException("Path power must be in [0, 1]");
        }
        return new Command() {
            private Double previousPower;
            private Command trigger;

            @Override public void start() {
                previousPower = Constants.FOLLOWER_MAX_PATH_SPEED.get();
                trigger = runAtCompletion(robot.follower, tValue,
                        () -> Constants.FOLLOWER_MAX_PATH_SPEED.set(newPower));
            }

            @Override public void loop() {
                if (trigger != null && !trigger.execute()) trigger = null;
            }

            @Override public boolean isRunning() {
                return trigger != null || !robot.follower.pathRunFinished();
            }

            @Override public void end(EndCondition condition) {
                if (trigger != null) trigger.invalidate();
                if (previousPower != null) Constants.FOLLOWER_MAX_PATH_SPEED.set(previousPower);
            }
        };
    }

    private static double elapsedMs(long now, long then) { return (now - then) / 1_000_000.0; }

    private static void requireDuration(double duration) {
        if (!Double.isFinite(duration) || duration < 0) {
            throw new IllegalArgumentException("Duration must be finite and nonnegative");
        }
    }

    private static double[] tolerances(double... values) {
        for (double value : values) requireDuration(value);
        return values;
    }
}
