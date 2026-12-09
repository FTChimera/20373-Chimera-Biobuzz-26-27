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

/**
 * Plain planner legs parameterized by the intended shoot side. This
 * is the {@link SideSwitchShoot} API shape without the side switch:
 * each leg selects the matching {@link FromShootGardenPose} or
 * {@link FromShootLoadingPose} leg, and that delegate supplies both
 * the paths and the command, ending in the plain lineup wait and
 * shoot. There is no vision-based change of shoot side, so a leg
 * ends on its intended side.
 *
 * <p>The current side is never a constructor input: both constructor
 * forms read it from {@link TreeState#position()} in
 * {@code buildPaths()} at leg start, so a leg already placed in a
 * plan adapts to the side the robot is actually on -- for example
 * after a preceding {@link SideSwitchShoot} leg switched sides.
 * {@code (robot, state, intendedSide)} fixes the intended side;
 * {@code (robot, state)} infers it as the current side at runtime.
 * The delegate and its start pose are both derived from the runtime
 * current side ({@link TreeState#poseFor(Position)}), deliberately
 * ignoring this leg's {@code startPose} field: a fixed plan set that
 * field from the declared chain, which may name the wrong side after
 * a switch.
 *
 * <p>Write-back: when the leg finishes naturally (not on interrupt),
 * it records the intended side as {@code state.position()} and marks
 * its intake area done, so the next runtime leg in a fixed sequence
 * decides from the side this leg actually ended on. That is what
 * keeps the tree state truthful for chaining. Cycles and the tip
 * prediction are not updated -- the plain shoot records no batch
 * attempt -- so mixing these legs into a tree cycle still leaves the
 * tip model stale even though position and intakes done stay
 * current.
 *
 * <p>Because the current side is unknown at plan-validation time,
 * {@code from()} is {@link Position#ANY}, which {@code Plan} skips
 * while validating the chain. The fixed-intended form still reports
 * its intended side from {@code to()} and {@code getEndPose()}, so it
 * chains on the end side in a fixed plan. The inferred form reports
 * {@code to()} as {@link Position#ANY} and evaluates
 * {@code getEndPose()} from the state at call time; fixed-plan
 * chaining cannot rely on that end pose, so the inferred form's
 * intended home is a dynamic selector that sets each leg's start
 * pose from the verified position between legs.
 *
 * <p>The delegate is held by composition and never scheduled:
 * {@link PathPlanner#preparePaths(Pose)} builds its paths, and
 * {@link PathPlanner#prepareCommand()} returns the delegate's
 * command for this leg to run inline, with the write-back sequenced
 * after it.
 *
 * <p>Supported pairs are the full matrix for the west flower, north
 * flower, garden and partner-preload intakes: every (current,
 * intended) shoot-side pair has a plain leg behind it. The
 * loading-zone preload intake (no-show partner) is the exception --
 * it only starts from the loading side and ends at garden, so its
 * inferred form has no supported pair. The explicit intended side
 * is validated in the constructor (for loading preloads it must be
 * garden); the runtime current side and pair are validated at leg
 * start, and an unsupported runtime pair throws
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
     * paths and the command; it is selected in {@link #buildPaths()}
     * from {@code state.position()} through the per-intake delegate
     * table. Unlike SideSwitchShoot, no generic delegate type is
     * needed: nothing here reads the delegate's path fields, only
     * its {@link PathPlanner} surface. The command gets the
     * write-back sequenced after the delegate command.
     */
    private abstract static class Leg extends PathPlanner {
        private final String legName;
        private final TreeState state;
        private final TreeState.IntakeArea intakeArea;
        private final Position intendedSide;
        private final boolean inferIntendedSide;
        private final BiFunction<Position, Position, PathPlanner> delegateFactory;
        private Position currentSide;
        private Position selectedIntendedSide;
        private PathPlanner delegate;

        Leg(Robot robot, String legName, TreeState state, Position intendedSide,
            TreeState.IntakeArea intakeArea,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.state = Objects.requireNonNull(state, "state");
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
            this.intakeArea = intakeArea;
            this.intendedSide = null;
            this.inferIntendedSide = true;
            this.delegateFactory = delegateFactory;
        }

        @Override
        public final Position from() {
            // The current side is decided at leg start, after plan
            // validation, so it cannot be declared here.
            return Position.ANY;
        }

        @Override
        public final Position to() {
            return inferIntendedSide ? Position.ANY : intendedSide;
        }

        @Override
        public final Pose getEndPose() {
            // The inferred form's end side is the runtime current
            // side, so evaluate the state at call time. See the
            // class javadoc: fixed-plan chaining cannot rely on it.
            return inferIntendedSide
                    ? TreeState.poseFor(state.position())
                    : shootPose(intendedSide);
        }

        @Override
        protected final void buildPaths() {
            if (delegate == null) {
                selectDelegate();
            }
            // Derive the start pose from the runtime current side,
            // not the startPose field: a fixed plan set that field
            // from the declared chain, which may be the wrong side
            // after a preceding side switch.
            Pose runtimeStartPose = TreeState.poseFor(currentSide);
            startPose = runtimeStartPose;
            delegate.preparePaths(runtimeStartPose);
        }

        private void selectDelegate() {
            Position current = state.position();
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
            // Record the end side and intake area only if the
            // delegate command finishes naturally.
            return withStateWriteBack(
                    delegate.prepareCommand(), state, selectedIntendedSide, intakeArea);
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
            // Before leg start: no delegate yet, and
            // PathPlanner.start() calls this for failure telemetry,
            // so it must not touch the state or a null delegate.
            return "FromShootAnyPosition." + legName
                    + " (current side decided at leg start)";
        }
    }

    /** Garden intake. Every current/intended shoot-side pair. */
    public static class Garden extends Leg {
        /**
         * Fixed intended side; the current side is read from state
         * at leg start, and the intended side and intake area are
         * written back on natural finish.
         */
        public Garden(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "Garden", state, intendedSide,
                    TreeState.IntakeArea.GARDEN,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * Intended side inferred as the current side at leg start;
         * write-back as above.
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
        /**
         * Fixed intended side; the current side is read from state
         * at leg start, and the intended side and intake area are
         * written back on natural finish.
         */
        public WestFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "WestFlower", state, intendedSide,
                    TreeState.IntakeArea.WEST_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * Intended side inferred as the current side at leg start;
         * write-back as above.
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
        /**
         * Fixed intended side; the current side is read from state
         * at leg start, and the intended side and intake area are
         * written back on natural finish.
         */
        public NorthFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "NorthFlower", state, intendedSide,
                    TreeState.IntakeArea.NORTH_FLOWER,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * Intended side inferred as the current side at leg start;
         * write-back as above.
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
        /**
         * Fixed intended side; the current side is read from state
         * at leg start, and the intended side and intake area are
         * written back on natural finish.
         */
        public PartnerPreloads(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "PartnerPreloads", state, intendedSide,
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * Intended side inferred as the current side at leg start;
         * write-back as above.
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
     * garden only, so the fixed-intended form is the only usable
     * form; the inferred form has no supported pair and throws at
     * leg start.
     */
    public static class LoadingPreloads extends Leg {
        /**
         * Fixed intended side; the current side is read from state
         * at leg start, and the intended side and intake area are
         * written back on natural finish.
         */
        public LoadingPreloads(Robot robot, TreeState state, Position intendedSide) {
            super(robot, "LoadingPreloads", state, requireGardenIntended(intendedSide),
                    TreeState.IntakeArea.LOADING_PRELOADS,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        /**
         * Intended side inferred as the current side at leg start;
         * write-back as above.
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
