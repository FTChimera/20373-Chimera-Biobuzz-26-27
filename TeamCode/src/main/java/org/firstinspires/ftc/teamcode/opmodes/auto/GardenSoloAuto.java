package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.bttree.BehaviorNode;
import com.rmsftc.bttree.NodeStatus;
import com.rmsftc.bttree.nodes.ConditionNode;
import com.rmsftc.bttree.nodes.ReactiveSelectorNode;
import com.rmsftc.bttree.nodes.SequenceNode;
import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.cmdlib.cmd.Commands;
import com.rmsftc.ftc.ArchitectureConverter;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.utils.blackboard.Blackboard;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.modules.TreeLegs;
import org.firstinspires.ftc.teamcode.planners.tree.TreeShooterCommands;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import com.rmsftc.utils.RobotMode;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Garden solo auto, behavior-tree version: garden start, shoot preloads,
 * then repeatedly pick the next intake leg from the tree state
 * (verified position, attempted batches, hypothetical hive state, intakes done) and
 * park when time runs low or everything is done.
 *
 * <p>Tree shape: a reactive selector root with two branches. The park
 * branch (highest priority) fires when {@code robot.shouldPark()} or the
 * sequence is complete or a control path aborts, preempting whatever leg is running. The main
 * branch is a reactive selector with one branch per leg plus a
 * reposition branch; each leg branch is a sequence of [selection
 * condition, leg command as a node]. Selection and the hive tip model
 * live in {@link TreeState}: under perfect prediction (every shot tips
 * on schedule) the tree reproduces the old fixed order — ShootPreloads,
 * ToIntakeGardenToLoading, ToIntakeFromNorthFlower,
 * ToIntakeLoadingToGarden, ToIntakeFromWestFlower, park. Each leg's
 * shoot step waits boundedly for physical settling, then applies the
 * plain tag rule on the latest camera result (see {@link TreeShooterCommands}).
 * A verified switch gets another bounded wait. Missing confirmation
 * still permits an explicitly degraded attempt, never a confirmed score.
 * Unsafe traversal latches a control-path failure and disables further
 * legs and immediately selects parking from the measured robot pose.
 * The tree state never commits an unverified destination.
 *
 * <p>Node semantics that matter here: {@code SequenceNode} has memory —
 * once a leg branch passes its condition it stays on the leg node until
 * the leg finishes, so a running leg is never restarted by re-ticking.
 * {@code ReactiveSelectorNode} re-evaluates from the top every tick, so
 * the park branch preempts mid-leg, and finished leg branches re-check
 * their conditions against the updated tree state.
 */

@Autonomous(name = "Garden Solo Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenSoloAuto extends ArchitecturalOpMode {
    Robot robot;
    boolean isStopped = false;
    private boolean started;
    private TreeState state;

    @Override
    protected void onInit() {
        OpModeStorage.beginAuto(org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea);
        robot = createRobot();
        robot.matchMode = OpModeStorage.matchMode.get();
        robot.debug = true;
        robot.setSmartShooterControl(true);
    }

    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
    }

    @Override
    protected void build(ArchitectureManager manager) {
        Blackboard board = manager.blackboard();
        state = new TreeState();
        state.initialize();

        // Park branch: highest priority. The started guard keeps the
        // condition safe on the very first tick, which runs before
        // onLoop() calls robot.start() (shouldPark reads the match timer).
        BehaviorNode parkBranch = new SequenceNode("Park", board, Arrays.asList(
                new ConditionNode("ShouldPark", board,
                        () -> started && (robot.shouldPark() || state.sequenceComplete()
                                || state.controlPathAborted())),
                new ParkNode("Park", board, robot)));

        List<BehaviorNode> legBranches = new ArrayList<>();
        for (TreeState.LegId legId : TreeState.LegId.values()) {
            legBranches.add(legBranch(legId, board));
        }
        legBranches.add(new SequenceNode("Reposition", board, Arrays.asList(
                new ConditionNode("Select:REPOSITION", board,
                        () -> state.selectLeg() == TreeState.Selection.REPOSITION),
                ArchitectureConverter.toNode(TreeShooterCommands.reposition(robot, state), board, "Reposition"))));
        BehaviorNode legsSelector = new ReactiveSelectorNode("Legs", board, legBranches);

        manager.jTree(b -> b.node(parkBranch).node(legsSelector));
    }

    private BehaviorNode legBranch(TreeState.LegId legId, Blackboard board) {
        PathPlanner leg = TreeLegs.create(legId, robot, state);
        // The leg's start pose comes from the tree state position (the
        // selection condition guarantees it matches leg.from()). The intake
        // is marked done inside the leg's TreeShooterCommands.shoot, only
        // when a batch was actually attempted — marking here too would
        // double-count (and would mark even a failed feed as done).
        Command legCmd = Commands.sequence(
                Commands.runOnce(() -> leg.setStartPose(TreeState.poseFor(state.position()))),
                leg);
        return new SequenceNode("Leg:" + legId.name(), board, Arrays.asList(
                new ConditionNode("Select:" + legId.name(), board,
                        () -> state.selectLeg() == TreeState.Selection.of(legId)),
                ArchitectureConverter.toNode(legCmd, board, legId.name())));
    }

    @Override
    protected void onLoop() {
        // ArchitecturalOpMode has no start() hook: robot.start() (match
        // timer, lights, vision) runs on the first loop tick, before the
        // first robot.update() that reads the timer.
        if (!started) {
            robot.start();
            started = true;
        }
        if (robot.opModeTimeRemaining() <= 0 || (manager.trees().isEmpty()&&robot.inParkZone()&&robot.getVelocity().toVector2D().magnitude()<=2)) {
            stopAutonomous();
            return;
        }

        robot.update();
        robot.telemetry.addData("GardenSolo smart shooter enabled", robot.smartShooterControl);
        robot.telemetry.addData("GardenSolo shooter panicking", robot.shooter.panicking());
        robot.telemetry.addData("GardenSolo shooter reversing", robot.shooter.reversing());
        robot.telemetry.addData("GardenSolo shooter SOTM", Shooter.useSotm.get());
        robot.telemetry.addData("GardenSolo tree position", state.position());
        robot.telemetry.addData("GardenSolo tree hypothetical hive", state.predictedHiveState());
        robot.telemetry.addData("GardenSolo tree attempted batches", state.attemptedBatches());
        robot.telemetry.addData("GardenSolo tree score confirmation", "UNAVAILABLE (timed feeds only)");
        robot.telemetry.addData("GardenSolo tree prediction uncertain", state.predictionUncertain());
        robot.telemetry.addData("GardenSolo tree last batch outcome", state.lastShotOutcome());
        robot.telemetry.addData("GardenSolo tree last pose settled", state.lastShotSettled());
        robot.telemetry.addData("GardenSolo tree last tag seen", state.lastShotTagConfirmed());
        robot.telemetry.addData("GardenSolo tree control-path failure", state.controlPathFailure());
        robot.telemetry.addData("GardenSolo tree intakes done", state.intakesDone());
        robot.telemetry.addData("GardenSolo tree next", state.selectLeg());
        robot.telemetry.addData("GardenSolo follower mode", robot.follower.mode());
        robot.telemetry.addData("GardenSolo follower path", robot.follower.pathIndex());
        robot.telemetry.update();
    }

    @Override
    public void onStop() {
        if (!isStopped) {
            OpModeStorage.setEndVals(robot.getPoseCompensatedForVelocity());
            robot.stopEverything();
            isStopped = true;
        }
        super.onStop();
    }

    private void stopAutonomous() {
        if (isStopped) {
            return;
        }
        OpModeStorage.setEndVals(robot.getPoseCompensatedForVelocity());
        robot.stopEverything();
        isStopped = true;
        interrupt();
    }

    /**
     * The tree auto's park action: calls {@code robot.moveToParkZone()} with
     * the same 0.5 s retry semantics the plan-based autos use in onLoop (retry
     * while it returns false; once it returns true the park path is being
     * followed and it is not called again). RUNNING until
     * {@code robot.inParkZone()}, then SUCCESS. The follower still owns its
     * route and endpoint hold; zone overlap does not stop the autonomous.
     *
     * <p>Public (not private) so the node behavior stays unit-tested from
     * {@code ParkNodeTest}.
     */
    public static final class ParkNode extends BehaviorNode {

        private final BooleanSupplier inParkZone;
        private final BooleanSupplier moveToParkZone;
        private final DoubleSupplier timeSeconds;
        private final BooleanSupplier moveToLeaveZone;
        private final BooleanSupplier shouldPark;
        private final BooleanSupplier isClearOfWalls;
        private boolean handoffPending;
        private boolean parkStarted;
        private boolean leaveStarted;
        private double lastAttemptTimeSec;

        public ParkNode(String name, Blackboard board, Robot robot) {
            this(name, board, robot::inParkZone, robot::moveToParkZone, robot::getOpModeTimeSeconds,
                    robot::moveToLeaveZone, robot::shouldPark, robot::isClearOfWalls);
        }

        // Test-only constructor: public so ParkNodeTest (another package)
        // can drive the node with fake suppliers.
        public ParkNode(String name, Blackboard board, BooleanSupplier inParkZone,
                        BooleanSupplier moveToParkZone, DoubleSupplier timeSeconds,
                        BooleanSupplier moveToLeaveZone, BooleanSupplier shouldPark,
                        BooleanSupplier isClearOfWalls) {
            super(name, board);
            this.inParkZone = inParkZone;
            this.moveToParkZone = moveToParkZone;
            this.timeSeconds = timeSeconds;
            this.moveToLeaveZone = moveToLeaveZone;
            this.shouldPark = shouldPark;
            this.isClearOfWalls = isClearOfWalls;
        }

        @Override
        protected void onStart() {
            handoffPending = true;
            parkStarted = false;
            leaveStarted = false;
            lastAttemptTimeSec = Double.NEGATIVE_INFINITY;
        }

        @Override
        protected NodeStatus onTick() {
            // ReactiveSelector invalidates the outgoing leg after ticking this branch.
            // Let that cleanup finish before granting parking follower ownership.
            if (handoffPending) {
                handoffPending = false;
                return NodeStatus.RUNNING;
            }
            if (inParkZone.getAsBoolean()) {
                return NodeStatus.SUCCESS;
            }
            if (leaveStarted && isClearOfWalls.getAsBoolean()) {
                return NodeStatus.SUCCESS;
            }
            if (!parkStarted && !leaveStarted) {
                double now = timeSeconds.getAsDouble();
                if (now - lastAttemptTimeSec >= org.firstinspires.ftc.teamcode.planners.Constants.Robot.Park.RETRY_INTERVAL_SEC) {
                    lastAttemptTimeSec = now;
                    parkStarted = moveToParkZone.getAsBoolean();
                    // Leave is the fallback when the park path never starts,
                    // only in the low-time window: the park keeps its retry
                    // chances until then.
                    if (!parkStarted && shouldPark.getAsBoolean()) {
                        leaveStarted = moveToLeaveZone.getAsBoolean();
                    }
                }
            }
            return NodeStatus.RUNNING;
        }
    }
}
