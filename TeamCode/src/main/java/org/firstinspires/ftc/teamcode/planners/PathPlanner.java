package org.firstinspires.ftc.teamcode.planners;

import androidx.annotation.NonNull;

import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import com.rmsftc.utils.math.Pose;

import java.util.Objects;

/**
 * One leg of an autonomous plan, as a BehaviorArchitectures
 * {@link Command}. A planner knows where it starts ({@link #from()}),
 * where it ends ({@link #to()} and {@link #getEndPose()}), how to build
 * its paths from the start pose ({@link #buildPaths()}), and the command
 * sequence that drives the leg ({@link #buildCommand()}).
 *
 * <p>Lifecycle: {@link Plan} sets {@link #startPose} (the previous leg's
 * end pose) before scheduling. On the first tick, {@link #start()} calls
 * {@code buildPaths()} then {@code buildCommand()}; {@code loop()},
 * {@code status()} and {@code end()} forward to that inner command.
 * The inner command is executed inline (never scheduled), so this
 * planner declares the union of the inner command's requirement tokens
 * in its constructor — the scheduler enforces conflicts at the planner
 * level.
 */
public abstract class PathPlanner extends Command {
    protected final Robot robot;
    protected Pose startPose;

    private Command inner;
    private boolean innerRunning = true;
    private String pathFailure = "";

    protected PathPlanner(Robot robot, Object... tokens) {
        this.robot = robot;
        addRequirements(tokens);
    }

    /** The pose this leg ends at (the next leg's start pose). */
    public abstract Pose getEndPose();

    /** The position this leg starts from. */
    public abstract Position from();

    /** The position this leg ends at. */
    public abstract Position to();

    /** Builds this leg's paths from {@link #startPose}. Called in {@link #start()}. */
    protected abstract void buildPaths();

    /** The leg's command sequence. Called in {@link #start()}, after {@link #buildPaths()}. */
    protected abstract Command buildCommand();

    /** Sets the pose this leg starts from. Called by {@link Plan} before scheduling. */
    public final void setStartPose(Pose newPose) {
        this.startPose = Objects.requireNonNull(newPose, "Start pose cannot be null");
    }

    /**
     * Builds this leg's paths from {@code startPose} without running the
     * leg. Exists for delegating legs (SideSwitchShoot): a leg that reuses
     * another leg's geometry by composition cannot call the delegate's
     * protected {@link #buildPaths()} across packages, so it forwards its
     * own start pose through here instead. The delegate is never
     * scheduled; only its path fields are read afterwards.
     */
    public final void preparePaths(Pose startPose) {
        setStartPose(startPose);
        buildPaths();
    }

    /**
     * Builds this leg's command without running the leg. Exists for
     * delegating legs (FromShootAnyPosition) that reuse another leg's
     * command by composition: the delegate is never scheduled, and its
     * paths must already have been built through
     * {@link #preparePaths(Pose)}.
     */
    public final Command prepareCommand() {
        return buildCommand();
    }

    @Override
    public final void start() {
        try {
            buildPaths();
            inner = buildCommand();
        } catch (RuntimeException pathFailure) {
            // A leg that cannot build its paths must degrade, not kill the
            // OpMode: BA does not catch exceptions from start(), so a throw
            // here would skip onStop (and stopEverything). End the leg at
            // once; the sequence continues from the declared pose chain.
            // (NullPlanner tests pass a null Robot, so the telemetry is guarded.)
            this.pathFailure = toString() + ": " + pathFailure.getMessage();
            if (robot != null) {
                robot.telemetry.addData("Leg path failed", "%s", this.pathFailure);
                // Latch it: this line is one tick, the OpMode re-adds
                // the latched failure every loop.
                robot.latchLegPathFailure(this.pathFailure);
            }
            inner = Commands.waitMs(0);
        }
        innerRunning = true;
    }

    /** Why this leg degraded to a no-op, or "" if it built fine. */
    public final String pathFailure() {
        return pathFailure;
    }

    @Override
    public final void loop() {
        innerRunning = inner.execute();
    }

    @Override
    public final boolean isRunning() {
        return innerRunning;
    }

    @Override
    public final void end(EndCondition endCondition) {
        // On a natural finish the inner command already ended itself in
        // its last execute(); only an interrupt needs forwarding.
        if (endCondition == EndCondition.INTERRUPTED && inner != null) {
            inner.invalidate();
        }
    }

    @NonNull
    @Override
    public abstract String toString();
}
