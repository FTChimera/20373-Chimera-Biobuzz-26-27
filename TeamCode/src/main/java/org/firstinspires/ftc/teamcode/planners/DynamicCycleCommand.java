package org.firstinspires.ftc.teamcode.planners;

import com.rmsftc.cmdlib.EndCondition;
import com.rmsftc.cmdlib.Status;
import com.rmsftc.cmdlib.cmd.Command;

import java.util.function.BooleanSupplier;

/**
 * Generic dynamic cycle: run one leg at a time, and only between legs
 * decide what runs next. A {@link Plan#sequence} is a static list
 * validated at build time, but a cycle's next leg can depend on
 * runtime state (which side the robot actually shot from, which
 * intakes are done), so the choice is delegated to a
 * {@link LegSelector} the caller supplies. This class owns only the
 * loop mechanics; what the legs are and when the cycle is complete or
 * has failed is the selector's policy (GardenSolo's is
 * {@code GardenSoloLegSelector}).
 *
 * <p>Stop conditions are checked only <i>between</i> legs, never
 * mid-leg: the park/time check and the selector's completion check run
 * before picking the next leg, and the selector's failure check runs
 * right after a leg finishes, before either of those. The only
 * mid-leg interruption is external (the auto's onLoop park block
 * cancelling the plan at park time).
 */
public final class DynamicCycleCommand extends Command {

    /**
     * The caller's leg-selection policy. {@link #nextLeg()} is called
     * only between legs, after the park/completion checks pass, and
     * returns the next leg to run or {@code null} when there is none.
     * {@link #legFailed()} is called only right after a leg finishes;
     * returning true stops the cycle as failed (see
     * {@link DynamicCycleCommand#failed()}). {@link #complete()} is
     * checked alongside the park supplier before picking a leg.
     */
    public interface LegSelector {
        Command nextLeg();

        boolean complete();

        boolean legFailed();

        /** Called from start(), e.g. to clear last-selection telemetry. */
        default void reset() {
        }
    }

    private final LegSelector selector;
    private final BooleanSupplier shouldPark;
    private Command current;
    private boolean done;
    private boolean failed;

    public DynamicCycleCommand(LegSelector selector, BooleanSupplier shouldPark,
                               Object... requirements) {
        this.selector = selector;
        this.shouldPark = shouldPark;
        addRequirements(requirements);
    }

    /** True when the cycle stopped because a leg failed, not because it finished. */
    public boolean failed() {
        return failed;
    }

    @Override
    public void start() {
        current = null;
        selector.reset();
        done = false;
        failed = false;
    }

    @Override
    public void loop() {
        if (done) return;
        if (current != null) {
            if (current.execute().isRunning()) return;
            current = null;
            // A leg failed. Stop the cycle explicitly; the auto's park
            // block takes over from here.
            if (selector.legFailed()) {
                failed = true;
                done = true;
                return;
            }
        }
        // Pick the next leg only between legs. The park/time check never
        // preempts a running leg from inside this command.
        if (shouldPark.getAsBoolean() || selector.complete()) {
            done = true;
            return;
        }
        current = selector.nextLeg();
        if (current == null) {
            done = true;
            return;
        }
        if (!current.execute().isRunning()) {
            current = null;
            if (selector.legFailed()) {
                failed = true;
                done = true;
            }
        }
    }

    @Override
    public Status status() {
        return Status.of(!done);
    }

    @Override
    public void end(EndCondition condition) {
        if (condition == EndCondition.INTERRUPTED && current != null) {
            current.invalidate();
            current = null;
        }
    }
}
