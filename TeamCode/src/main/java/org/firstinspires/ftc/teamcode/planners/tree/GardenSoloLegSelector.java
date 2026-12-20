package org.firstinspires.ftc.teamcode.planners.tree;

import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.cmdlib.cmd.Commands;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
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
    private boolean budgetBlocked;

    public GardenSoloLegSelector(Robot robot, TreeState state) {
        this.robot = robot;
        this.state = state;
    }

    /** The last leg selection made (NONE/REPOSITION included), for telemetry and tests. */
    public TreeState.Selection lastSelection() {
        return lastSelection;
    }

    /** True when the last selection was not started for time (see nextLeg). */
    public boolean budgetBlocked() {
        return budgetBlocked;
    }

    /**
     * Conservative seconds a selection needs before the park drive:
     * the leg budget from {@link Constants.Tree.LegBudgetSec}, and for
     * REPOSITION the reposition plus the leg it exists to enable
     * (repositioning alone scores nothing, so it is never worth
     * starting when the leg after it cannot finish). Pure given the
     * state inputs, for tests.
     */
    static double budgetSeconds(TreeState.Selection selection, Position position,
                                int attemptedBatches, java.util.Set<TreeState.IntakeArea> intakesDone) {
        switch (selection) {
            case SHOOT_PRELOADS: return Constants.Tree.LegBudgetSec.SHOOT_PRELOADS;
            case GARDEN_TO_LOADING: return Constants.Tree.LegBudgetSec.GARDEN_TO_LOADING;
            case NORTH_FLOWER: return Constants.Tree.LegBudgetSec.NORTH_FLOWER;
            case LOADING_TO_GARDEN: return Constants.Tree.LegBudgetSec.LOADING_TO_GARDEN;
            case WEST_FLOWER: return Constants.Tree.LegBudgetSec.WEST_FLOWER;
            case GARDEN: return Constants.Tree.LegBudgetSec.GARDEN;
            case WEST_FLOWER_TO_GARDEN: return Constants.Tree.LegBudgetSec.WEST_FLOWER_TO_GARDEN;
            case REPOSITION: {
                TreeState.Selection next = TreeState.selectLeg(
                        TreeState.otherShootPosition(position), attemptedBatches, intakesDone);
                double nextBudget = (next == TreeState.Selection.NONE
                        || next == TreeState.Selection.REPOSITION)
                        ? 0.0
                        : budgetSeconds(next, TreeState.otherShootPosition(position),
                                attemptedBatches, intakesDone);
                return Constants.Tree.LegBudgetSec.REPOSITION + nextBudget;
            }
            default: return 0.0;
        }
    }

    /** A leg starts only when its budget plus the park drive fits. Pure. */
    static boolean fitsInTime(double budgetSec, double parkEstimateSec, double timeRemainingSec) {
        return timeRemainingSec > budgetSec + parkEstimateSec;
    }

    @Override
    public Command nextLeg() {
        lastSelection = TreeState.selectLeg(
                state.position(), state.attemptedBatches(), state.intakesDone());
        if (lastSelection == TreeState.Selection.NONE) {
            return null;
        }
        // Time budget: never start a leg (or a reposition toward one)
        // that cannot finish and still park. Without this the cycle
        // repositioned at 8.7 s remaining toward a north-flower leg
        // and the park interrupt cancelled it seconds later -- turn,
        // drive the corridor, park, no shot. Ending the cycle here
        // lets the auto's park block park directly instead.
        budgetBlocked = !fitsInTime(
                budgetSeconds(lastSelection, state.position(),
                        state.attemptedBatches(), state.intakesDone()),
                robot.parkTimeEstimateSecondsFrom(robot.getPose(), false),
                robot.opModeTimeRemaining());
        if (budgetBlocked) {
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
        budgetBlocked = false;
    }
}
