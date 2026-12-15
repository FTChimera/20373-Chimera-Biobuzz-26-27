package org.firstinspires.ftc.teamcode.planners.commands;

import com.pedropathing.paths.Path;
import com.rmsftc.cmdlib.EndCondition;
import com.rmsftc.cmdlib.Status;
import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.game.Field;

import java.util.function.Consumer;

/** Owns parking through a measured wall-clearance move, turn, and final approach. */
public final class ParkingCommand extends Command {
    private enum Phase { CLEARANCE, ALIGN, APPROACH, DONE }

    private final Follower follower;
    private final Field field;
    private final Pose target;
    private final Clock clock;
    private final Consumer<String> warning;
    private Phase phase;
    private Pose hold;
    private long phaseStarted;
    private long readySince;
    private boolean dwelling;
    private long pathRunId = -1;
    private boolean failed;

    public ParkingCommand(Follower follower, Field field, Pose target,
                          Clock clock, Consumer<String> warning) {
        this.follower = java.util.Objects.requireNonNull(follower);
        this.field = java.util.Objects.requireNonNull(field);
        this.target = Pose.fromPedro(java.util.Objects.requireNonNull(target));
        this.clock = java.util.Objects.requireNonNull(clock);
        this.warning = java.util.Objects.requireNonNull(warning);
        addRequirements(follower);
    }

    public boolean failed() {
        return failed;
    }

    public static boolean settledAt(Follower follower, Pose target) {
        return follower.hasControlUpdate() && follower.isPoseSettled(target,
                Constants.Robot.Park.ARRIVAL_POSITION_TOLERANCE_IN,
                Math.toRadians(Constants.Robot.Park.ARRIVAL_HEADING_TOLERANCE_DEG),
                Constants.Robot.Park.LINEAR_SPEED_TOLERANCE_IN_PER_SEC,
                Math.toRadians(Constants.Robot.Park.ANGULAR_SPEED_TOLERANCE_DEG_PER_SEC));
    }

    @Override public void start() {
        failed = false;
        dwelling = false;
        hold = null;
        pathRunId = -1;
        try {
            Pose current = Pose.fromPedro(follower.localizer.pose());
            if (atTarget(current)) {
                hold = target;
                follower.hold(target);
                phase = Phase.DONE;
                return;
            }
            Pose staging = field.parkingStagingPose(current, target);
            if (staging != null) {
                hold = staging;
                follower.hold(hold);
                phase = Phase.CLEARANCE;
                phaseStarted = clock.nowNanos();
            } else {
                beginApproach();
            }
        } catch (RuntimeException failure) {
            failed = true;
            phase = Phase.DONE;
            // Failure before parking took ownership leaves existing control
            // alone; failure after it started a hold/path stops that
            // control so a partial staging maneuver cannot keep running.
            if (ownsControl()) follower.stop();
            warning.accept("Park unavailable: " + failure.getMessage());
        }
    }

    private void beginApproach() {
        Pose current = Pose.fromPedro(follower.localizer.pose());
        if (atTarget(current)) {
            hold = target;
            follower.hold(target);
            phase = Phase.DONE;
            return;
        }
        Path path = field.generateParkingPath(current, target);
        try {
            follower.follow(path);
        } catch (RuntimeException failure) {
            follower.stop();
            throw failure;
        }
        pathRunId = follower.pathRunId();
        phase = Phase.APPROACH;
    }

    @Override public void loop() {
        if (phase == Phase.DONE) return;
        if (phase == Phase.APPROACH) {
            if (follower.pathRunId() != pathRunId || follower.manual()
                    || (follower.idle() && !atTarget(Pose.fromPedro(follower.localizer.pose())))) {
                abort("Park approach control ended before arrival");
            } else if (settledAt(follower, target)) {
                phase = Phase.DONE;
            }
            return;
        }
        if (!follower.holding() || follower.holdPose != hold) {
            abort("Park staging control replaced");
            return;
        }
        long now = clock.nowNanos();
        boolean ready = settledAt(follower, hold);
        if (!ready) dwelling = false;
        else if (!dwelling) {
            dwelling = true;
            readySince = now;
        }
        if (ready && dwelling && (now - readySince) / 1e6 >= Constants.Robot.Park.SETTLE_DWELL_MS) {
            dwelling = false;
            if (phase == Phase.CLEARANCE) {
                hold = new Pose(hold.x(), hold.y(), target.heading());
                follower.hold(hold);
                phase = Phase.ALIGN;
                phaseStarted = now;
            } else {
                try {
                    beginApproach();
                } catch (RuntimeException failure) {
                    abort("Park approach unavailable: " + failure.getMessage());
                }
            }
        } else if ((now - phaseStarted) / 1e6 >= (phase == Phase.CLEARANCE
                ? Constants.Robot.Park.CLEARANCE_TIMEOUT_MS : Constants.Robot.Park.ALIGN_TIMEOUT_MS)) {
            abort("Park " + phase + " did not physically settle");
        }
    }

    private boolean atTarget(Pose current) {
        double error = target.heading() - current.heading();
        return current.distance(target) <= Constants.Robot.Park.ARRIVAL_POSITION_TOLERANCE_IN
                && Math.abs(Math.atan2(Math.sin(error), Math.cos(error)))
                <= Math.toRadians(Constants.Robot.Park.ARRIVAL_HEADING_TOLERANCE_DEG);
    }

    /**
     * True only while the follower is still running control this command
     * started: our exact staging/align/target hold pose, or our exact
     * approach path run. Manual drive, another owner's hold or path, and
     * idle (already stopped) are not ours to stop.
     */
    private boolean ownsControl() {
        if (follower.holding()) return follower.holdPose == hold;
        if (follower.following()) return follower.pathRunId() == pathRunId;
        return false;
    }

    private void abort(String reason) {
        failed = true;
        phase = Phase.DONE;
        try {
            // A replacement owner that took the follower mid-park (the
            // usual reason for aborting) must survive the abort.
            if (ownsControl()) follower.stop();
        } finally {
            warning.accept(reason);
        }
    }

    @Override public Status status() {
        return Status.of(phase != Phase.DONE);
    }

    @Override public void end(EndCondition condition) {
        if (condition == EndCondition.INTERRUPTED && ownsControl()) follower.stop();
    }
}
