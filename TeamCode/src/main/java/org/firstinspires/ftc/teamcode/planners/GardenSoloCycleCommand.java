package org.firstinspires.ftc.teamcode.planners;

import com.rmsftc.cmdlib.EndCondition;
import com.rmsftc.cmdlib.Status;
import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.cmdlib.cmd.Commands;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;
import org.firstinspires.ftc.teamcode.planners.tree.TreeShooterCommands;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;

import java.util.function.BooleanSupplier;

/**
 * Runs the GardenSolo shoot/intake cycle as one Plan leg: pick the next
 * leg from the tip model, run it, repeat — until the sequence is
 * complete, park time arrives, or a leg fails. This is the Plan
 * expression of the cycle the tree auto runs with a ReactiveSelector,
 * and it exists because {@link Plan#sequence} cannot express it: a
 * sequence is a static list validated at build time, but the next leg
 * here depends on runtime state (the tip model, which side the robot
 * actually shot from, which intakes are done). The two BA loop shapes
 * do not fit either: {@code repeatingSequence} runs until interrupted
 * and can never finish on its own when the sequence is complete, and a
 * {@code deadline(waitUntil(done), ...)} would reintroduce the tree's
 * flaw — it ends the group the moment the condition turns true, even
 * mid-leg. So the loop is a small command of its own, and it checks
 * its stop conditions only <i>between</i> legs.
 *
 * <p>What it reuses, unchanged: the tip model and the leg-selection
 * policy ({@link TreeState#selectLeg}, the pure static form — the
 * instance form returns NONE once the control path aborts, which would
 * reintroduce the latch through the back door), the leg factory
 * ({@link SideSwitchShoot}), and the shoot/reposition commands. Each leg is
 * wrapped exactly as the tree wraps it — a {@code runOnce} that sets
 * the leg's start pose from the verified current position before the
 * leg builds its paths — so a leg that follows a side switch starts
 * from where the robot actually is, not from the planned chain.
 *
 * <p>Failure safety net, explicit: after each leg, if the tree state
 * recorded a control-path abort (side-switch failure, unverified
 * arrival, feed without an attempt), the cycle stops here and the
 * auto's shared onLoop park block takes over. That flag is read once,
 * at a leg boundary, to decide whether to continue — it is not a latch
 * the auto consults every tick, and it never preempts a running leg.
 * The only mid-leg interruption is the auto's onLoop park block
 * cancelling the plan at park time, shared with every other plan auto.
 */
public final class GardenSoloCycleCommand extends Command {
    private final Robot robot;
    private final TreeState state;
    private final BooleanSupplier shouldPark;
    private Command current;
    private TreeState.Selection lastSelection;
    private boolean done;
    private boolean failed;

    public GardenSoloCycleCommand(Robot robot, TreeState state, BooleanSupplier shouldPark) {
        this.robot = robot;
        this.state = state;
        this.shouldPark = shouldPark;
        addRequirements(robot.follower, robot.shooter, robot.transfer, robot.intake);
    }

    /** True when the cycle stopped because a leg failed, not because it finished. */
    public boolean failed() {
        return failed;
    }

    /** The last leg selection made (NONE/REPOSITION included), for telemetry and tests. */
    public TreeState.Selection lastSelection() {
        return lastSelection;
    }

    @Override
    public void start() {
        current = null;
        lastSelection = null;
        done = false;
        failed = false;
    }

    @Override
    public void loop() {
        if (done) return;
        if (current != null) {
            if (current.execute().isRunning()) return;
            current = null;
            // A leg aborted the control path. Stop the cycle explicitly;
            // the auto's park block takes over from here.
            if (state.controlPathAborted()) {
                failed = true;
                done = true;
                return;
            }
        }
        // Pick the next leg only between legs. The park/time check never
        // preempts a running leg from inside this command.
        if (shouldPark.getAsBoolean() || state.sequenceComplete()) {
            done = true;
            return;
        }
        lastSelection = TreeState.selectLeg(
                state.position(), state.attemptedBatches(), state.intakesDone());
        if (lastSelection == TreeState.Selection.NONE) {
            done = true;
            return;
        }
        if (lastSelection == TreeState.Selection.REPOSITION) {
            current = TreeShooterCommands.reposition(robot, state);
        } else {
            PathPlanner leg = SideSwitchShoot.create(lastSelection.leg(), robot, state);
            current = Commands.sequence(
                    Commands.runOnce(() -> leg.setStartPose(TreeState.poseFor(state.position()))),
                    leg);
        }
        current.execute();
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
