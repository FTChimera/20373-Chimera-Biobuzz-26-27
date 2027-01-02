package org.firstinspires.ftc.teamcode.planners.tree;

import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands.ShotOutcome;
import com.rmsftc.utils.math.Pose;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.game.Field;

import java.util.EnumSet;
import java.util.Set;

/**
 * The GardenSolo cycle's state as plain fields, plus the pure logic the
 * cycle is built on: the hive tip model and the leg-selection policy.
 * One instance owns the sequence; there is no shared blackboard behind
 * it.
 *
 * <p>State:
 * <ul>
 *   <li>{@code position} — {@link Position}: last verified route position
 *       (starts GARDEN_START; updated by the shoot step to the side actually
 *       shot from, and by the reposition command).</li>
 *   <li>{@code cyclesCompleted} — timed batch attempts completed,
 *       not confirmed scores.</li>
 *   <li>{@code predictedHiveState} — {@link Field.HiveState} from the tip
 *       model (stored so telemetry can show it; recomputed on every shot).</li>
 *   <li>{@code intakesDone} — {@code EnumSet<IntakeArea>}: intake areas
 *       already collected from.</li>
 * </ul>
 *
 * <p>Tip model (an unverified all-shots-score hypothesis): the preload attempt is cycle 1. The
 * hive tips after cycles 1, 3, 5, ... (first cycle, then every 2), and tips
 * alternate direction starting from UNTIPPED (garden side). So
 * tips = (cyclesCompleted + 1) / 2 and the predicted state is TIPPED when
 * tips is odd, UNTIPPED when even. The optimal side for the next shoot is
 * the side matching the predicted state.
 *
 * <p>Selection policy ({@link #selectLeg(Position, int, Set)}), in order:
 * <ol>
 *   <li>A leg from the current position whose intake is still available and
 *       whose shoot side is the optimal side for the next cycle.</li>
 *   <li>REPOSITION, if such a leg exists from the other shoot position.</li>
 *   <li>Any leg from the current position with an available intake (the
 *       camera check at shoot time will switch sides if needed).</li>
 *   <li>REPOSITION, if any leg with an available intake exists from the
 *       other shoot position.</li>
 *   <li>NONE — only when every intake is done (the park branch wins then).</li>
 * </ol>
 * REPOSITION is only returned when a leg exists on the other side, so the
 * robot can never ping-pong. Under perfect prediction this reproduces
 * GardenSolo's order exactly: ShootPreloads, ToIntakeGardenToLoading,
 * ToIntakeFromNorthFlower, ToIntakePartnerPreloadsToGarden, ToIntakeFromWestFlower,
 * then NONE (park).
 */
public final class TreeState {

    /**
     * The four intake areas the tree auto tracks. A leg's intake area is
     * marked done when the leg completes; the tree never picks the same
     * area twice.
     */
    public enum IntakeArea {
        GARDEN,
        NORTH_FLOWER,
        LOADING_PRELOADS,
        WEST_FLOWER
    }

    /**
     * The legs the tree can pick, in selection priority order (GardenSolo's
     * order first, then the alternates). Each leg knows where it starts
     * ({@link #from()}), where it ends/shoots ({@link #to()}), and which
     * intake area it collects ({@link #intakeArea()}, null for the preload
     * leg). REPOSITION and NONE are selection outcomes, not legs.
     */
    public enum LegId {
        SHOOT_PRELOADS(Position.GARDEN_START, Position.GARDEN_SHOOT, null),
        GARDEN_TO_LOADING(Position.GARDEN_SHOOT, Position.LOADING_SHOOT, IntakeArea.GARDEN),
        NORTH_FLOWER(Position.LOADING_SHOOT, Position.LOADING_SHOOT, IntakeArea.NORTH_FLOWER),
        LOADING_TO_GARDEN(Position.LOADING_SHOOT, Position.GARDEN_SHOOT, IntakeArea.LOADING_PRELOADS),
        WEST_FLOWER(Position.GARDEN_SHOOT, Position.GARDEN_SHOOT, IntakeArea.WEST_FLOWER),
        GARDEN(Position.GARDEN_SHOOT, Position.GARDEN_SHOOT, IntakeArea.GARDEN),
        WEST_FLOWER_TO_GARDEN(Position.LOADING_SHOOT, Position.GARDEN_SHOOT, IntakeArea.WEST_FLOWER);

        private final Position from;
        private final Position to;
        private final IntakeArea intakeArea;

        LegId(Position from, Position to, IntakeArea intakeArea) {
            this.from = from;
            this.to = to;
            this.intakeArea = intakeArea;
        }

        public Position from() {
            return from;
        }

        /** The shoot position this leg shoots from (its end position). */
        public Position to() {
            return to;
        }

        /** The intake area this leg collects, or null for the preload leg. */
        public IntakeArea intakeArea() {
            return intakeArea;
        }
    }

    /** Outcome of {@link #selectLeg(Position, int, Set)}. */
    public enum Selection {
        SHOOT_PRELOADS,
        GARDEN_TO_LOADING,
        NORTH_FLOWER,
        LOADING_TO_GARDEN,
        WEST_FLOWER,
        GARDEN,
        WEST_FLOWER_TO_GARDEN,
        /** Drive the under-hive path to the other shoot position. */
        REPOSITION,
        /** Nothing left to do (park branch takes over). */
        NONE;

        /** The leg this selection names, or null for REPOSITION/NONE. */
        public LegId leg() {
            switch (this) {
                case SHOOT_PRELOADS: return LegId.SHOOT_PRELOADS;
                case GARDEN_TO_LOADING: return LegId.GARDEN_TO_LOADING;
                case NORTH_FLOWER: return LegId.NORTH_FLOWER;
                case LOADING_TO_GARDEN: return LegId.LOADING_TO_GARDEN;
                case WEST_FLOWER: return LegId.WEST_FLOWER;
                case GARDEN: return LegId.GARDEN;
                case WEST_FLOWER_TO_GARDEN: return LegId.WEST_FLOWER_TO_GARDEN;
                default: return null;
            }
        }

        public static Selection of(LegId leg) {
            switch (leg) {
                case SHOOT_PRELOADS: return SHOOT_PRELOADS;
                case GARDEN_TO_LOADING: return GARDEN_TO_LOADING;
                case NORTH_FLOWER: return NORTH_FLOWER;
                case LOADING_TO_GARDEN: return LOADING_TO_GARDEN;
                case WEST_FLOWER: return WEST_FLOWER;
                case GARDEN: return GARDEN;
                case WEST_FLOWER_TO_GARDEN: return WEST_FLOWER_TO_GARDEN;
                default: throw new IllegalArgumentException("Unknown leg: " + leg);
            }
        }
    }

    private Position position = Position.GARDEN_START;
    private int cyclesCompleted = 0;
    private Field.HiveState predictedHiveState = Field.HiveState.UNTIPPED;
    private EnumSet<IntakeArea> intakesDone = EnumSet.noneOf(IntakeArea.class);
    private ShotOutcome lastShotOutcome = ShotOutcome.NOT_STARTED;
    private boolean lastShotSettled = false;
    private boolean lastShotTagConfirmed = false;
    private boolean predictionUncertain = false;
    private String controlPathFailure = "";
    // Pose error (in) from the shot side at the VISION decision and at
    // feed end for the most recent shot; NaN before any shot. Kept so
    // telemetry can show both persistently: the decision error is what
    // verified arrival, and a feed-end error past tolerance after a
    // verified decision is drift during align/feed, not a missed
    // approach (PathPlannerTestSim, 2026-12-27).
    private double lastDecisionPositionErrorIn = Double.NaN;
    private double lastFeedEndPositionErrorIn = Double.NaN;
    // A side switch has arrived at the other shoot pose and its batch
    // has not fed yet (align/spin-up/feed still ahead). The park
    // trigger reads this: cancelling the plan here throws the loaded
    // batch away, so the OpMode instead parks while auto-aligning
    // and feeding on the move (2027-01-01). Set by ShootCommand on
    // switch arrival; cleared when the feed completes or the shot
    // aborts -- deliberately NOT on interrupt, so a park retry after
    // a failed park start still preserves the shot.
    private boolean postSwitchShotPending = false;

    /** Resets all tree state to the start-of-auto values. */
    public void initialize() {
        position = Position.GARDEN_START;
        cyclesCompleted = 0;
        predictedHiveState = Field.HiveState.UNTIPPED;
        intakesDone = EnumSet.noneOf(IntakeArea.class);
        lastShotOutcome = ShotOutcome.NOT_STARTED;
        lastShotSettled = false;
        lastShotTagConfirmed = false;
        predictionUncertain = false;
        controlPathFailure = "";
        lastDecisionPositionErrorIn = Double.NaN;
        lastFeedEndPositionErrorIn = Double.NaN;
        postSwitchShotPending = false;
    }

    /** Switch arrived at the other shoot pose; batch not fed yet. */
    public void markPostSwitchShotPending() {
        postSwitchShotPending = true;
    }

    /** Post-switch batch fed (or shot aborted): nothing to preserve. */
    public void clearPostSwitchShotPending() {
        postSwitchShotPending = false;
    }

    public boolean postSwitchShotPending() {
        return postSwitchShotPending;
    }

    public Position position() {
        return position;
    }

    public void setPosition(Position position) {
        this.position = position;
    }

    /**
     * Records the plain (non-tree) preload shoot: the robot shot from
     * the garden side, so position moves to GARDEN_SHOOT and chained
     * runtime legs can select their delegates. Position only, like
     * the FromShootAnyPosition write-back: the plain shoot measures
     * no outcome, settled, tag, or verified arrival, so cycles, the
     * tip prediction, and intakes done are not updated and stay
     * stale (the preload intake area is null, so nothing is owed
     * there). A following tree shoot therefore records its batch as
     * cycle 1 even though preloads already shot; the tip model is
     * off by that one batch. GardenTwoTipAuto mixes the plain
     * preload leg with runtime legs and needs this write-back —
     * without it the state stays GARDEN_START, the runtime legs
     * throw unsupported-pair and degrade to no-ops, and the next
     * plain leg follows a path from the declared pose while the
     * robot is physically at garden shoot (2026-12-28 hive slam).
     */
    public void recordPlainPreloadShot() {
        position = Position.GARDEN_SHOOT;
    }

    public int attemptedBatches() {
        return cyclesCompleted;
    }

    public ShotOutcome lastShotOutcome() {
        return lastShotOutcome;
    }

    public boolean lastShotSettled() {
        return lastShotSettled;
    }

    public boolean lastShotTagConfirmed() {
        return lastShotTagConfirmed;
    }

    public boolean predictionUncertain() {
        return predictionUncertain;
    }

    /** Records the decision/feed-end pose errors of the latest shot. */
    public void recordShotPositionErrors(double decisionErrorIn, double feedEndErrorIn) {
        lastDecisionPositionErrorIn = decisionErrorIn;
        lastFeedEndPositionErrorIn = feedEndErrorIn;
    }

    public double lastDecisionPositionErrorIn() {
        return lastDecisionPositionErrorIn;
    }

    public double lastFeedEndPositionErrorIn() {
        return lastFeedEndPositionErrorIn;
    }

    public String controlPathFailure() {
        return controlPathFailure;
    }

    public boolean controlPathAborted() {
        return !controlPathFailure.isEmpty();
    }

    /** Latches failure until initialize; never launch another leg from an invented pose. */
    public void abortControlPath(String reason) {
        if (reason == null || reason.isEmpty()) {
            throw new IllegalArgumentException("A control-path failure reason is required");
        }
        controlPathFailure = reason;
    }

    /**
     * Clears a latched abort. TEST harness only (PathPlannerTestSim
     * simulating every planner variant, 2026-12-29): one leg's
     * unverified arrival in the slow ftcsim plant must not no-op
     * every remaining variant into an early park. Match autos never
     * call this; the caller re-derives position from the measured
     * pose before clearing.
     */
    public void clearControlPathAbort() {
        controlPathFailure = "";
    }

    public Field.HiveState predictedHiveState() {
        return predictedHiveState;
    }

    public EnumSet<IntakeArea> intakesDone() {
        return intakesDone;
    }

    public void markIntakeDone(IntakeArea area) {
        if (area == null) return;
        intakesDone.add(area);
    }

    /** True once a batch was attempted and all four intakes were visited. */
    public boolean sequenceComplete() {
        return attemptedBatches() > 0 && intakesDone().size() == IntakeArea.values().length;
    }

    /**
     * Advances sequence progress only for a completed timed batch attempt.
     * Neither speed readiness nor tag visibility confirms scored pollen;
     * the tip prediction becomes uncertain even for a non-degraded attempt.
     * Position changes only when measured arrival was verified:
     * {@code positionVerified} means the pose was within tolerance of
     * the shot side at the VISION decision or at feed end. Decision-
     * time verification counts on purpose — drift during the
     * align/feed window after a verified arrival must not strand the
     * cycle at the previous position (2026-12-27); the feed-end error
     * is recorded separately so the drift stays visible.
     */
    public void recordAttempt(Position shotFrom, ShotOutcome outcome, boolean settled,
                              boolean tagSeen, boolean positionVerified) {
        if (outcome != ShotOutcome.ATTEMPTED && outcome != ShotOutcome.ATTEMPTED_SPINUP_TIMEOUT) {
            throw new IllegalArgumentException("Only a completed feed counts as a batch attempt");
        }
        otherShootPosition(shotFrom);
        int cycles = attemptedBatches() + 1;
        cyclesCompleted = cycles;
        predictedHiveState = predictHiveState(cycles);
        predictionUncertain = true;
        lastShotOutcome = outcome;
        lastShotSettled = settled;
        lastShotTagConfirmed = tagSeen;
        if (positionVerified) {
            position = shotFrom;
        } else {
            abortControlPath("Batch attempted without verified arrival at " + shotFrom);
        }
    }

    /**
     * Records a skipped shot (zero velocity target): nothing was fed, so no
     * batch was attempted and the tip model does not advance. The position
     * still moves to the verified shot side, so selection moves on to the
     * next leg instead of re-selecting the skipped one. The caller also
     * marks the leg's intake area done, for the same reason; a skipped
     * batch never counts as a completed attempt.
     */
    public void recordSkippedShot(Position shotFrom, boolean settled,
                                  boolean tagSeen, boolean positionVerified) {
        otherShootPosition(shotFrom);
        lastShotOutcome = ShotOutcome.SKIPPED;
        lastShotSettled = settled;
        lastShotTagConfirmed = tagSeen;
        if (positionVerified) {
            position = shotFrom;
        } else {
            abortControlPath("Skipped shot without verified arrival at " + shotFrom);
        }
    }

    // ---- Pure logic (unit-tested) ----

    /**
     * Predicted hive state after {@code cyclesCompleted} shoots, assuming
     * every shot scores: tips = (cycles + 1) / 2; odd tips = TIPPED
     * (loading side), even = UNTIPPED (garden side).
     */
    public static Field.HiveState predictHiveState(int cyclesCompleted) {
        int tips = (cyclesCompleted + 1) / 2;
        return (tips % 2 == 1) ? Field.HiveState.TIPPED : Field.HiveState.UNTIPPED;
    }

    /** The shoot position matching the predicted state for the next shoot. */
    public static Position optimalShootPosition(int cyclesCompleted) {
        return predictHiveState(cyclesCompleted) == Field.HiveState.UNTIPPED
                ? Position.GARDEN_SHOOT
                : Position.LOADING_SHOOT;
    }

    /** The other shoot position (GARDEN_SHOOT &lt;-&gt; LOADING_SHOOT). */
    public static Position otherShootPosition(Position position) {
        if (position == Position.GARDEN_SHOOT) return Position.LOADING_SHOOT;
        if (position == Position.LOADING_SHOOT) return Position.GARDEN_SHOOT;
        throw new IllegalArgumentException("Not a shoot position: " + position);
    }

    /** The field pose for a {@link Position} (used as a leg's start pose). */
    public static Pose poseFor(Position position) {
        switch (position) {
            case GARDEN_START: return Constants.StartPoses.gardenArea;
            case GARDEN_SHOOT: return Constants.ShootPoses.garden;
            case LOADING_SHOOT: return Constants.ShootPoses.loading;
            default: throw new IllegalArgumentException("Unknown position: " + position);
        }
    }

    private static boolean intakeAvailable(LegId leg, int cyclesCompleted, Set<IntakeArea> done) {
        return leg.intakeArea() == null
                ? cyclesCompleted == 0
                : !done.contains(leg.intakeArea());
    }

    /** The selection policy described in the class javadoc. Pure. */
    public static Selection selectLeg(Position position, int cyclesCompleted, Set<IntakeArea> done) {
        Position optimal = optimalShootPosition(cyclesCompleted);
        // 1. Filtered leg from here.
        for (LegId leg : LegId.values()) {
            if (leg.from() == position && leg.to() == optimal && intakeAvailable(leg, cyclesCompleted, done)) {
                return Selection.of(leg);
            }
        }
        // 2. Filtered leg from the other shoot position -> reposition.
        if (position == Position.GARDEN_SHOOT || position == Position.LOADING_SHOOT) {
            Position other = otherShootPosition(position);
            for (LegId leg : LegId.values()) {
                if (leg.from() == other && leg.to() == optimal && intakeAvailable(leg, cyclesCompleted, done)) {
                    return Selection.REPOSITION;
                }
            }
        }
        // 3. Unfiltered leg from here (camera decides at shoot time).
        for (LegId leg : LegId.values()) {
            if (leg.from() == position && intakeAvailable(leg, cyclesCompleted, done)) {
                return Selection.of(leg);
            }
        }
        // 4. Unfiltered leg from the other shoot position -> reposition.
        if (position == Position.GARDEN_SHOOT || position == Position.LOADING_SHOOT) {
            Position other = otherShootPosition(position);
            for (LegId leg : LegId.values()) {
                if (leg.from() == other && intakeAvailable(leg, cyclesCompleted, done)) {
                    return Selection.REPOSITION;
                }
            }
        }
        return Selection.NONE;
    }
}
