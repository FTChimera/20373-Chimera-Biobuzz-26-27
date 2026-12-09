package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.cmdlib.cmd.Commands;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import com.rmsftc.utils.math.Pose;

import java.util.Objects;
import java.util.function.BiFunction;
import java.util.function.Supplier;

/**
 * Plain planner legs parameterized by the robot's current shoot side
 * and the intended shoot side. This is the {@link SideSwitchShoot}
 * API shape without the side switch: each leg selects the matching
 * {@link FromShootGardenPose} or {@link FromShootLoadingPose} leg,
 * and that delegate supplies both the paths and the command, ending
 * in the plain lineup wait and shoot. There is no vision-based
 * change of shoot side, so a leg ends on its intended side.
 *
 * <p>Every leg has construction-time, supplier and TreeState forms.
 * The construction-time forms, {@code (robot, currentSide,
 * intendedSide)} and {@code (robot, currentSide)} (intended inferred
 * as current), select the delegate in the constructor. They are
 * useful when the side is already known as the leg is constructed,
 * whether that is at plan-build time or by a selector constructing
 * legs between cycles. {@code from()} is the current side, and
 * {@code to()} and {@code getEndPose()} are the intended side.
 *
 * <p>The supplier forms, {@code (robot, currentSideSupplier,
 * intendedSide)} and {@code (robot, currentSideSupplier)} (intended
 * inferred as the current side at runtime), defer the decision
 * until {@code buildPaths()} at leg start. A leg already placed in a
 * plan can therefore adapt to the side the robot is actually on --
 * for example after a preceding {@link SideSwitchShoot} leg switched
 * sides. The delegate and its start pose are both derived from the
 * supplier's runtime side ({@link TreeState#poseFor(Position)}),
 * deliberately ignoring this leg's {@code startPose} field: a fixed
 * plan set that field from the declared chain, which may name the
 * wrong side after a switch.
 *
 * <p>The TreeState forms, {@code (robot, state, intendedSide)} and
 * {@code (robot, state)} (intended inferred as the current side at
 * runtime), are the supplier forms with {@code state::position} as
 * the source, plus write-back: when the leg finishes naturally (not
 * on interrupt), it records the intended side as
 * {@code state.position()} and marks its intake area done, so the
 * next runtime leg in a fixed sequence decides from the side this
 * leg actually ended on. That is the form that keeps the tree state
 * truthful for chaining. Cycles and the tip prediction are not
 * updated -- the plain shoot records no batch attempt -- so mixing
 * these legs into a tree cycle still leaves the tip model stale
 * even though position and intakes done stay current.
 *
 * <p>Because a supplier/TreeState leg's current side is unknown at
 * plan-validation time, its {@code from()} is {@link Position#ANY},
 * which {@code Plan} skips while validating the chain. The primary
 * runtime forms still report their fixed intended side from
 * {@code to()} and {@code getEndPose()}, so they chain on the end
 * side in a fixed plan. The inferred runtime forms report
 * {@code to()} as {@link Position#ANY} and evaluate
 * {@code getEndPose()} from the runtime source at call time;
 * fixed-plan chaining cannot rely on that end pose, so the inferred
 * forms' intended home is a dynamic selector that sets each leg's
 * start pose from the verified position between legs.
 *
 * <p>The generic supplier is read-only: {@code state::position} can
 * be passed to it, but the leg neither knows nor updates
 * {@link TreeState}, so {@code state.position()} goes stale after
 * the leg unless the selector accounts for the intended end side
 * itself. Prefer the TreeState form when the source is the tree
 * state; the supplier form remains for other runtime sources.
 *
 * <p>The delegate is held by composition and never scheduled:
 * {@link PathPlanner#preparePaths(Pose)} builds its paths, and
 * {@link PathPlanner#prepareCommand()} returns the delegate's
 * command for this leg to run inline (the TreeState form sequences
 * its write-back after that command).
 *
 * <p>Supported pairs are the full matrix for the west flower, north
 * flower, garden and partner-preload intakes: every (current,
 * intended) shoot-side pair has a plain leg behind it. The
 * loading-zone preload intake (no-show partner) is the exception --
 * it only starts from the loading side and ends at garden, so its
 * inferred-side forms have no supported pair. Construction-time
 * forms validate the whole pair in the constructor. Runtime forms
 * validate the explicit intended side in the constructor (for
 * loading preloads it must be garden) and the runtime current side
 * and pair at leg start; an unsupported runtime pair throws
 * {@link IllegalArgumentException} from {@code buildPaths()}, which
 * {@link PathPlanner#start()} degrades to a no-op leg with
 * telemetry, rather than silently building a wrong path.
 *
 * <p>There is deliberately no ShootPreloads leg here: it starts at
 * the garden start position, not at a shoot position, so it stays in
 * {@link FromStartGardenPose} (and {@link SideSwitchShoot} for the
 * tree-state version).
 */
public final class FromShootAnyPosition {

    private FromShootAnyPosition() {
    }

    private static Pose shootPose(Position side) {
        return side == Position.GARDEN_SHOOT
                ? Constants.ShootPoses.garden
                : Constants.ShootPoses.loading;
    }

    private static IllegalArgumentException unsupported(String leg, Position currentSide,
                                                          Position intendedSide) {
        return new IllegalArgumentException(
                "FromShootAnyPosition." + leg + " has no leg from " + currentSide
                        + " to " + intendedSide);
    }

    private static Position requireShootSide(String leg, Position intendedSide) {
        if (intendedSide != Position.GARDEN_SHOOT
                && intendedSide != Position.LOADING_SHOOT) {
            throw new IllegalArgumentException(
                    "FromShootAnyPosition." + leg
                            + " intended side must be a shoot side: " + intendedSide);
        }
        return intendedSide;
    }

    /**
     * Sequences the TreeState write-back after {@code command}: the
     * run-once step is only reached when the delegate command
     * finishes naturally in the sequence's loop. Interrupting the
     * sequence invalidates the running delegate child and never
     * advances to the write-back, unlike {@code finallyDo}, which
     * would also run on interrupt. Package-private so tests can
     * exercise the natural-finish/interrupt semantics directly.
     */
    static Command withStateWriteBack(Command command, TreeState state,
                                      Position intendedSide,
                                      TreeState.IntakeArea intakeArea) {
        return Commands.sequence(command, Commands.runOnce(() -> {
            state.setPosition(intendedSide);
            state.markIntakeDone(intakeArea);
        }));
    }

    /**
     * Base for the intake legs. The delegate plain leg supplies the
     * paths and the command; it is selected in the constructor for
     * the construction-time forms and in {@link #buildPaths()} for
     * the supplier/TreeState forms, through the same per-intake
     * delegate table either way. Unlike SideSwitchShoot, no generic
     * delegate type is needed: nothing here reads the delegate's
     * path fields, only its {@link PathPlanner} surface. A non-null
     * {@code state} marks the TreeState form, whose command gets
     * the write-back sequenced after the delegate command.
     */
    private abstract static class Leg extends PathPlanner {
        private final String legName;
        private final Supplier<Position> currentSideSupplier;
        private final TreeState state;
        private final TreeState.IntakeArea intakeArea;
        private final Position intendedSide;
        private final boolean inferIntendedSide;
        private final BiFunction<Position, Position, PathPlanner> delegateFactory;
        private Position currentSide;
        private Position selectedIntendedSide;
        private PathPlanner delegate;

        Leg(Robot robot, String legName, Position currentSide, Position intendedSide,
            TreeState.IntakeArea intakeArea,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.currentSideSupplier = null;
            this.state = null;
            this.intakeArea = intakeArea;
            this.intendedSide = intendedSide;
            this.inferIntendedSide = false;
            this.delegateFactory = delegateFactory;
            this.currentSide = currentSide;
            this.selectedIntendedSide = intendedSide;
            this.delegate = delegateFactory.apply(currentSide, intendedSide);
        }

        Leg(Robot robot, String legName, Supplier<Position> currentSideSupplier,
            Position intendedSide, TreeState.IntakeArea intakeArea,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.currentSideSupplier = Objects.requireNonNull(
                    currentSideSupplier, "currentSide supplier");
            this.state = null;
            this.intakeArea = intakeArea;
            this.intendedSide = requireShootSide(legName, intendedSide);
            this.inferIntendedSide = false;
            this.delegateFactory = delegateFactory;
            this.selectedIntendedSide = this.intendedSide;
        }

        Leg(Robot robot, String legName, Supplier<Position> currentSideSupplier,
            TreeState.IntakeArea intakeArea,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.currentSideSupplier = Objects.requireNonNull(
                    currentSideSupplier, "currentSide supplier");
            this.state = null;
            this.intakeArea = intakeArea;
            this.intendedSide = null;
            this.inferIntendedSide = true;
            this.delegateFactory = delegateFactory;
        }

        Leg(Robot robot, String legName, TreeState state, Position intendedSide,
            TreeState.IntakeArea intakeArea,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.state = Objects.requireNonNull(state, "state");
            this.currentSideSupplier = state::position;
            this.intakeArea = intakeArea;
            this.intendedSide = requireShootSide(legName, intendedSide);
            this.inferIntendedSide = false;
            this.delegateFactory = delegateFactory;
            this.selectedIntendedSide = this.intendedSide;
        }

        Leg(Robot robot, String legName, TreeState state,
            TreeState.IntakeArea intakeArea,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.state = Objects.requireNonNull(state, "state");
            this.currentSideSupplier = state::position;
            this.intakeArea = intakeArea;
            this.intendedSide = null;
            this.inferIntendedSide = true;
            this.delegateFactory = delegateFactory;
        }

        @Override
        public final Position from() {
            // A runtime leg's current side is decided at leg start,
            // after plan validation, so it cannot declare one here.
            return currentSideSupplier == null ? currentSide : Position.ANY;
        }

        @Override
        public final Position to() {
            return inferIntendedSide ? Position.ANY : intendedSide;
        }

        @Override
        public final Pose getEndPose() {
            // The inferred form's end side is the runtime current
            // side, so evaluate the source at call time. See the
            // class javadoc: fixed-plan chaining cannot rely on it.
            return inferIntendedSide
                    ? TreeState.poseFor(currentSideSupplier.get())
                    : shootPose(intendedSide);
        }

        @Override
        protected final void buildPaths() {
            if (delegate == null) {
                selectDelegate();
            }
            if (currentSideSupplier == null) {
                delegate.preparePaths(startPose);
            } else {
                // Derive the start pose from the runtime current
                // side, not the startPose field: a fixed plan set
                // that field from the declared chain, which may be
                // the wrong side after a preceding side switch.
                Pose runtimeStartPose = TreeState.poseFor(currentSide);
                startPose = runtimeStartPose;
                delegate.preparePaths(runtimeStartPose);
            }
        }

        private void selectDelegate() {
            Position current = currentSideSupplier.get();
            Position intended = inferIntendedSide ? current : intendedSide;
            // Select first, assign after: if the runtime pair is
            // unsupported this throws with the delegate still null,
            // so toString() stays safe for start()'s telemetry.
            PathPlanner selected = delegateFactory.apply(current, intended);
            currentSide = current;
            selectedIntendedSide = intended;
            delegate = selected;
        }

        @Override
        protected final Command buildCommand() {
            if (delegate == null) {
                throw new IllegalStateException(
                        "FromShootAnyPosition." + legName
                                + " paths have not been built; the delegate is"
                                + " selected in buildPaths()");
            }
            Command command = delegate.prepareCommand();
            if (state == null) {
                return command;
            }
            // TreeState form: record the end side and intake area
            // only if the delegate command finishes naturally.
            return withStateWriteBack(
                    command, state, selectedIntendedSide, intakeArea);
        }

        @NonNull
        @Override
        public String toString() {
            if (delegate != null) {
                // The delegate's name already states the actual
                // start side, intake and end side, so reuse it
                // verbatim.
                return delegate.toString();
            }
            // Runtime form before leg start: no delegate yet, and
            // PathPlanner.start() calls this for failure telemetry,
            // so it must not touch the source or a null delegate.
            return "FromShootAnyPosition." + legName
                    + " (current side decided at leg start)";
        }
    }

    /** Garden intake. Every current/intended shoot-side pair. */
    public static class Garden extends Leg {
        public Garden(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, "Garden", currentSide, intendedSide,
                    TreeState.IntakeArea.GARDEN,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public Garden(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public Garden(Robot robot, Supplier<Position> currentSide, Position intendedSide) {
            super(robot, "Garden", currentSide, intendedSide,
                    TreeState.IntakeArea.GARDEN,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public Garden(Robot robot, Supplier<Position> currentSide) {
            super(robot, "Garden", currentSide,
                    TreeState.IntakeArea.GARDEN,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form: current side read from state at leg start;
         * intended side and intake area written back on natural finish.
         */
        public Garden(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "Garden", state, intendedSide,
                    TreeState.IntakeArea.GARDEN,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form with intended side inferred as the current
         * side at leg start; write-back as above.
         */
        public Garden(Robot robot, TreeState state) {
            super(robot, "Garden", state,
                    TreeState.IntakeArea.GARDEN,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        private static PathPlanner delegateFor(
                Robot robot, Position currentSide, Position intendedSide) {
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootGardenPose.ToIntakeGarden(robot);
            }
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootGardenPose.ToIntakeGardenToLoading(robot);
            }
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootLoadingPose.ToIntakeGarden(robot);
            }
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootLoadingPose.ToIntakeGardenToLoading(robot);
            }
            throw unsupported("Garden", currentSide, intendedSide);
        }
    }

    /** West flower intake. Every current/intended shoot-side pair. */
    public static class WestFlower extends Leg {
        public WestFlower(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, "WestFlower", currentSide, intendedSide,
                    TreeState.IntakeArea.WEST_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public WestFlower(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public WestFlower(Robot robot, Supplier<Position> currentSide, Position intendedSide) {
            super(robot, "WestFlower", currentSide, intendedSide,
                    TreeState.IntakeArea.WEST_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public WestFlower(Robot robot, Supplier<Position> currentSide) {
            super(robot, "WestFlower", currentSide,
                    TreeState.IntakeArea.WEST_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form: current side read from state at leg start;
         * intended side and intake area written back on natural finish.
         */
        public WestFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "WestFlower", state, intendedSide,
                    TreeState.IntakeArea.WEST_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form with intended side inferred as the current
         * side at leg start; write-back as above.
         */
        public WestFlower(Robot robot, TreeState state) {
            super(robot, "WestFlower", state,
                    TreeState.IntakeArea.WEST_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        private static PathPlanner delegateFor(
                Robot robot, Position currentSide, Position intendedSide) {
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootGardenPose.ToIntakeFromWestFlower(robot);
            }
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootGardenPose.ToIntakeWestFlowerToLoading(robot);
            }
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootLoadingPose.ToIntakeWestFlowerToGarden(robot);
            }
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootLoadingPose.ToIntakeWestFlowerToLoading(robot);
            }
            throw unsupported("WestFlower", currentSide, intendedSide);
        }
    }

    /** North flower intake. Every current/intended shoot-side pair. */
    public static class NorthFlower extends Leg {
        public NorthFlower(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, "NorthFlower", currentSide, intendedSide,
                    TreeState.IntakeArea.NORTH_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public NorthFlower(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public NorthFlower(Robot robot, Supplier<Position> currentSide, Position intendedSide) {
            super(robot, "NorthFlower", currentSide, intendedSide,
                    TreeState.IntakeArea.NORTH_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public NorthFlower(Robot robot, Supplier<Position> currentSide) {
            super(robot, "NorthFlower", currentSide,
                    TreeState.IntakeArea.NORTH_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form: current side read from state at leg start;
         * intended side and intake area written back on natural finish.
         */
        public NorthFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "NorthFlower", state, intendedSide,
                    TreeState.IntakeArea.NORTH_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form with intended side inferred as the current
         * side at leg start; write-back as above.
         */
        public NorthFlower(Robot robot, TreeState state) {
            super(robot, "NorthFlower", state,
                    TreeState.IntakeArea.NORTH_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        private static PathPlanner delegateFor(
                Robot robot, Position currentSide, Position intendedSide) {
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootLoadingPose.ToIntakeFromNorthFlower(robot);
            }
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootLoadingPose.ToIntakeFromNorthFlowerToGarden(robot);
            }
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootGardenPose.ToIntakeNorthFlowerToLoading(robot);
            }
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootGardenPose.ToIntakeNorthFlowerToGarden(robot);
            }
            throw unsupported("NorthFlower", currentSide, intendedSide);
        }
    }

    /**
     * Partner-present preload sweep. Every current/intended shoot-side
     * pair.
     * FLAG (partner preloads): handling pending Shlok's explanation;
     * geometry/assumptions (partner parking spot, sweep, collectability)
     * to be revisited.
     */
    public static class PartnerPreloads extends Leg {
        public PartnerPreloads(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, "PartnerPreloads", currentSide, intendedSide,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public PartnerPreloads(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public PartnerPreloads(Robot robot, Supplier<Position> currentSide,
                               Position intendedSide) {
            super(robot, "PartnerPreloads", currentSide, intendedSide,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public PartnerPreloads(Robot robot, Supplier<Position> currentSide) {
            super(robot, "PartnerPreloads", currentSide,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form: current side read from state at leg start;
         * intended side and intake area written back on natural finish.
         */
        public PartnerPreloads(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "PartnerPreloads", state, intendedSide,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form with intended side inferred as the current
         * side at leg start; write-back as above.
         */
        public PartnerPreloads(Robot robot, TreeState state) {
            super(robot, "PartnerPreloads", state,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        private static PathPlanner delegateFor(
                Robot robot, Position currentSide, Position intendedSide) {
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootLoadingPose.ToIntakePartnerPreloadsToGarden(robot);
            }
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootLoadingPose.ToIntakePartnerPreloadsToLoading(robot);
            }
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootGardenPose.ToIntakePartnerPreloadsToGarden(robot);
            }
            if (currentSide == Position.GARDEN_SHOOT && intendedSide == Position.LOADING_SHOOT) {
                return new FromShootGardenPose.ToIntakePartnerPreloadsToLoading(robot);
            }
            throw unsupported("PartnerPreloads", currentSide, intendedSide);
        }
    }

    /**
     * Loading-zone preload intake (no-show partner). Loading side to
     * garden only, so the supplier primary form is the only usable
     * supplier form; the inferred supplier form has no supported
     * pair and throws at leg start.
     */
    public static class LoadingPreloads extends Leg {
        public LoadingPreloads(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, "LoadingPreloads", currentSide, intendedSide,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public LoadingPreloads(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public LoadingPreloads(Robot robot, Supplier<Position> currentSide,
                               Position intendedSide) {
            super(robot, "LoadingPreloads", currentSide,
                    requireGardenIntended(intendedSide),
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public LoadingPreloads(Robot robot, Supplier<Position> currentSide) {
            super(robot, "LoadingPreloads", currentSide,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form: current side read from state at leg start;
         * intended side and intake area written back on natural finish.
         */
        public LoadingPreloads(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "LoadingPreloads", state, requireGardenIntended(intendedSide),
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * TreeState form with intended side inferred as the current
         * side at leg start; write-back as above.
         */
        public LoadingPreloads(Robot robot, TreeState state) {
            super(robot, "LoadingPreloads", state,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        private static Position requireGardenIntended(Position intendedSide) {
            if (intendedSide != Position.GARDEN_SHOOT) {
                throw new IllegalArgumentException(
                        "FromShootAnyPosition.LoadingPreloads intended side"
                                + " must be GARDEN_SHOOT: " + intendedSide);
            }
            return intendedSide;
        }

        private static PathPlanner delegateFor(
                Robot robot, Position currentSide, Position intendedSide) {
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootLoadingPose.ToIntakeLoadingToGarden(robot);
            }
            throw unsupported("LoadingPreloads", currentSide, intendedSide);
        }
    }
}
