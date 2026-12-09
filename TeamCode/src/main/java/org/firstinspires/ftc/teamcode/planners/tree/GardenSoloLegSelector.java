package org.firstinspires.ftc.teamcode.planners.tree;

import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.cmdlib.cmd.Commands;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.DynamicCycleCommand;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;

/**
 * GardenSolo's leg-selection policy for {@link DynamicCycleCommand}:
 * the tip model and selection order ({@link TreeState#selectLeg}, the
 * pure static form — the instance form returns NONE once the control
 * path aborts, which would reintroduce the latch through the back
 * door), the leg factory ({@link SideSwitchShoot}), and the
 * shoot/reposition commands. Each leg is wrapped exactly as the tree
 * wraps it — a {@code runOnce} that sets the leg's start pose from the
 * verified current position before the leg builds its paths — so a leg
 * that follows a side switch starts from where the robot actually is,
 * not from the planned chain.
 *
 * <p>Failure safety net, explicit: {@link #legFailed()} reports the
 * tree state's control-path abort (side-switch failure, unverified
 * arrival, feed without an attempt) after a leg finishes, which stops
 * the cycle so the auto's shared onLoop park block takes over. That
 * flag is read once, at a leg boundary — it is not a latch the auto
 * consults every tick, and it never preempts a running leg.
 */
public final class GardenSoloLegSelector implements DynamicCycleCommand.LegSelector {
    private final Robot robot;
    private final TreeState state;
    private TreeState.Selection lastSelection;

    public GardenSoloLegSelector(Robot robot, TreeState state) {
        this.robot = robot;
        this.state = state;
    }

    /** The last leg selection made (NONE/REPOSITION included), for telemetry and tests. */
    public TreeState.Selection lastSelection() {
        return lastSelection;
    }

    @Override
    public Command nextLeg() {
        lastSelection = TreeState.selectLeg(
                state.position(), state.attemptedBatches(), state.intakesDone());
        if (lastSelection == TreeState.Selection.NONE) {
            return null;
        }
        if (lastSelection == TreeState.Selection.REPOSITION) {
            return TreeShooterCommands.reposition(robot, state);
        }
        PathPlanner leg = SideSwitchShoot.create(lastSelection.leg(), robot, state);
        return Commands.sequence(
                Commands.runOnce(() -> leg.setStartPose(TreeState.poseFor(state.position()))),
                leg);
    }

    @Override
    public boolean complete() {
        return state.sequenceComplete();
    }

    @Override
    public boolean legFailed() {
        return state.controlPathAborted();
    }

    @Override
    public void reset() {
        lastSelection = null;
    }
}
