package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.rmsftc.cmdlib.cmd.Command;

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
 * <p>Every leg has construction-time and supplier forms. The
 * construction-time forms, {@code (robot, currentSide, intendedSide)}
 * and {@code (robot, currentSide)} (intended inferred as current),
 * select the delegate in the constructor. They are useful when the
 * side is already known as the leg is constructed, whether that is
 * at plan-build time or by a selector constructing legs between
 * cycles. {@code from()} is the current side, and {@code to()} and
 * {@code getEndPose()} are the intended side.
 *
 * <p>The supplier forms, {@code (robot, currentSideSupplier,
 * intendedSide)} and {@code (robot, currentSideSupplier)} (intended
 * inferred as the current side at runtime), defer the decision
 * until {@code buildPaths()} at leg start. The expected supplier is
 * {@code state::position}, so a leg already placed in a plan can
 * adapt to the side the robot is actually on -- for example after a
 * preceding {@link SideSwitchShoot} leg switched sides. The delegate
 * and its start pose are both derived from the supplier's runtime
 * side ({@link TreeState#poseFor(Position)}), deliberately ignoring
 * this leg's {@code startPose} field: a fixed plan set that field
 * from the declared chain, which may name the wrong side after a
 * switch.
 *
 * <p>Because a supplier leg's current side is unknown at
 * plan-validation time, its {@code from()} is {@link Position#ANY},
 * which {@code Plan} skips while validating the chain. The primary
 * supplier form still reports its fixed intended side from
 * {@code to()} and {@code getEndPose()}, so it chains on the end
 * side in a fixed plan. The inferred supplier form reports
 * {@code to()} as {@link Position#ANY} and evaluates
 * {@code getEndPose()} from the supplier at call time; fixed-plan
 * chaining cannot rely on that end pose, so the inferred form's
 * intended home is a dynamic selector that sets each leg's start
 * pose from the verified position between legs.
 *
 * <p>The supplier is generic and read-only: {@code state::position}
 * is the expected source, but the leg neither knows nor updates
 * {@link TreeState}. The plain shoot records nothing, so mixing
 * these legs into a tree cycle leaves {@code state.position()}
 * stale after the leg unless the selector accounts for the leg's
 * intended end side itself.
 *
 * <p>The delegate is held by composition and never scheduled:
 * {@link PathPlanner#preparePaths(Pose)} builds its paths, and
 * {@link PathPlanner#prepareCommand()} returns the delegate's
 * command for this leg to run inline.
 *
 * <p>Supported pairs are the full matrix for the west flower, north
 * flower, garden and partner-preload intakes: every (current,
 * intended) shoot-side pair has a plain leg behind it. The
 * loading-zone preload intake (no-show partner) is the exception --
 * it only starts from the loading side and ends at garden, so its
 * inferred-side forms have no supported pair. Construction-time
 * forms validate the whole pair in the constructor. Supplier forms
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
     * Base for the intake legs. The delegate plain leg supplies the
     * paths and the command; it is selected in the constructor for
     * the construction-time forms and in {@link #buildPaths()} for
     * the supplier forms, through the same per-intake delegate table
     * either way. Unlike SideSwitchShoot, no generic delegate type
     * is needed: nothing here reads the delegate's path fields, only
     * its {@link PathPlanner} surface.
     */
    private abstract static class Leg extends PathPlanner {
        private final String legName;
        private final Supplier<Position> currentSideSupplier;
        private final Position intendedSide;
        private final boolean inferIntendedSide;
        private final BiFunction<Position, Position, PathPlanner> delegateFactory;
        private Position currentSide;
        private PathPlanner delegate;

        Leg(Robot robot, String legName, Position currentSide, Position intendedSide,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.currentSideSupplier = null;
            this.intendedSide = intendedSide;
            this.inferIntendedSide = false;
            this.delegateFactory = delegateFactory;
            this.currentSide = currentSide;
            this.delegate = delegateFactory.apply(currentSide, intendedSide);
        }

        Leg(Robot robot, String legName, Supplier<Position> currentSideSupplier,
            Position intendedSide,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.currentSideSupplier = Objects.requireNonNull(
                    currentSideSupplier, "currentSide supplier");
            this.intendedSide = requireShootSide(legName, intendedSide);
            this.inferIntendedSide = false;
            this.delegateFactory = delegateFactory;
        }

        Leg(Robot robot, String legName, Supplier<Position> currentSideSupplier,
            BiFunction<Position, Position, PathPlanner> delegateFactory) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.legName = legName;
            this.currentSideSupplier = Objects.requireNonNull(
                    currentSideSupplier, "currentSide supplier");
            this.intendedSide = null;
            this.inferIntendedSide = true;
            this.delegateFactory = delegateFactory;
        }

        @Override
        public final Position from() {
            // A supplier leg's current side is decided at leg start,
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
            // side, so evaluate the supplier at call time. See the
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
            return delegate.prepareCommand();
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
            // Supplier form before leg start: no delegate yet, and
            // PathPlanner.start() calls this for failure telemetry,
            // so it must not touch the supplier or a null delegate.
            return "FromShootAnyPosition." + legName
                    + " (current side decided at leg start)";
        }
    }

    /** Garden intake. Every current/intended shoot-side pair. */
    public static class Garden extends Leg {
        public Garden(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, "Garden", currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public Garden(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public Garden(Robot robot, Supplier<Position> currentSide, Position intendedSide) {
            super(robot, "Garden", currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public Garden(Robot robot, Supplier<Position> currentSide) {
            super(robot, "Garden", currentSide,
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
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public WestFlower(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public WestFlower(Robot robot, Supplier<Position> currentSide, Position intendedSide) {
            super(robot, "WestFlower", currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public WestFlower(Robot robot, Supplier<Position> currentSide) {
            super(robot, "WestFlower", currentSide,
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
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public NorthFlower(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public NorthFlower(Robot robot, Supplier<Position> currentSide, Position intendedSide) {
            super(robot, "NorthFlower", currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public NorthFlower(Robot robot, Supplier<Position> currentSide) {
            super(robot, "NorthFlower", currentSide,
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
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public PartnerPreloads(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public PartnerPreloads(Robot robot, Supplier<Position> currentSide,
                               Position intendedSide) {
            super(robot, "PartnerPreloads", currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public PartnerPreloads(Robot robot, Supplier<Position> currentSide) {
            super(robot, "PartnerPreloads", currentSide,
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
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public LoadingPreloads(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
        }

        public LoadingPreloads(Robot robot, Supplier<Position> currentSide,
                               Position intendedSide) {
            super(robot, "LoadingPreloads", currentSide,
                    requireGardenIntended(intendedSide),
                    (current, intended) -> delegateFor(robot, current, intended));
        }

        public LoadingPreloads(Robot robot, Supplier<Position> currentSide) {
            super(robot, "LoadingPreloads", currentSide,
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
