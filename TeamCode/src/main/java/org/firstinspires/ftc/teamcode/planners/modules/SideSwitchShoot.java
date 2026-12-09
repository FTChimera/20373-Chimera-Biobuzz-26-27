package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.pedropathing.paths.Path;
import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.cmdlib.cmd.Commands;
import com.rmsftc.cmdlib.cmd.WaitCommand;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands;
import org.firstinspires.ftc.teamcode.planners.tree.TreeShooterCommands;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import com.rmsftc.utils.math.Pose;

import java.util.Objects;
import java.util.function.BiFunction;
import java.util.function.Supplier;

/**
 * Side-switch versions of the shared planner legs, parameterized by the
 * robot's current shoot side and the intended shoot side. This replaces
 * the old TreeLegs, whose legs each hardcoded one start side: one class
 * per intake now covers every supported (current, intended) pair.
 *
 * <p>Every intake leg has construction-time and TreeState runtime
 * forms. The construction-time forms are
 * {@code (robot, state, currentSide, intendedSide)} and
 * {@code (robot, state, currentSide)} (intended inferred as current);
 * they select the delegate in the constructor. The runtime forms read
 * the current side from {@link TreeState#position()} in
 * {@code buildPaths()} at leg start, so a leg already placed in a fixed
 * sequence adapts if a preceding side-switch leg ended on the other
 * side. The inferred runtime form is {@code (robot, state)} (intended
 * inferred as the current side at runtime). The fixed-intended runtime
 * form is the static factory {@code LegClass.runtime(robot, state,
 * intendedSide)} rather than another constructor: the existing
 * {@code (robot, state, Position)} constructor already means the
 * current side, and Java cannot overload it by parameter name alone.
 * ShootPreloads has no runtime form; it always starts at garden.
 *
 * <p>Geometry comes from a delegate plain-module leg chosen by the
 * (current, intended) pair, held by composition and never scheduled:
 * {@link PathPlanner#preparePaths(Pose)} builds its paths, and
 * {@code buildCommand()} drives the delegate's package-private path
 * fields (this class lives in {@code planners.modules} for that
 * access, the same reason TreeLegs did). Construction-time legs build
 * delegate paths from this leg's {@code startPose}; runtime legs derive
 * both delegate and start pose from the runtime current side
 * ({@link TreeState#poseFor(Position)}), deliberately ignoring the
 * {@code startPose} field a fixed plan set from the declared chain.
 * The ending {@code waitForHiveLineup + shootAllPollen} of the plain
 * legs is replaced by the tree shoot step
 * ({@link TreeShooterCommands#shoot}), which checks the latest camera
 * result after bounded physical settling (plain tag rule: any alliance
 * tag shoots from the intended side, else one measured side switch)
 * and records the side actually shot from, outcome and intake area
 * back into the tree state. Runtime legs therefore need no extra
 * write-back of their own.
 *
 * <p>Because a runtime leg's current side is unknown at
 * plan-validation time, its {@code from()} is {@link Position#ANY},
 * which {@code Plan} skips while validating the chain. The
 * fixed-intended runtime form still reports its intended side from
 * {@code to()} and {@code getEndPose()}, so it chains on the end side
 * in a fixed plan. The inferred runtime form reports {@code to()} as
 * {@link Position#ANY} and evaluates {@code getEndPose()} from the
 * tree state at call time; fixed-plan chaining cannot rely on that
 * end pose, so its intended home is a dynamic selector.
 *
 * <p>Supported pairs are the full matrix for the west flower, north
 * flower, garden and partner-preload intakes: every (current,
 * intended) shoot-side pair has a plain leg behind it. The
 * loading-zone preload intake (no-show partner) is the exception --
 * it only starts from the loading side and ends at garden, so its
 * inferred forms have no supported pair. Construction-time forms
 * validate the whole pair in the constructor. Runtime forms validate
 * the explicit intended side at construction (for loading preloads it
 * must be garden) and the runtime current side and pair at leg start;
 * an unsupported runtime pair throws {@link IllegalArgumentException}
 * from {@code buildPaths()}, which {@link PathPlanner#start()}
 * degrades to a no-op leg with telemetry, rather than silently
 * building a wrong path.
 *
 * <p>{@link PathPlanner#to()} declares the <em>intended</em> side: a
 * side switch can end the leg at the other shoot pose, and
 * {@link TreeState} tracks the side actually shot from (the same
 * caveat the TreeLegs legs had). Runtime legs read that tracked side
 * at leg start, which is what lets fixed sequences of side-switch
 * legs adapt after a switch.
 */
public final class SideSwitchShoot {

    private SideSwitchShoot() {
    }

    /**
     * Creates the side-switch leg for {@code legId}, with the current
     * side {@code legId.from()} and the intended side {@code legId.to()}.
     */
    public static PathPlanner create(TreeState.LegId legId, Robot robot, TreeState state) {
        switch (legId) {
            case SHOOT_PRELOADS:
                return new ShootPreloads(robot, state);
            case GARDEN_TO_LOADING:
            case GARDEN:
                return new Garden(robot, state, legId.from(), legId.to());
            case WEST_FLOWER:
            case WEST_FLOWER_TO_GARDEN:
                return new WestFlower(robot, state, legId.from(), legId.to());
            case NORTH_FLOWER:
                return new NorthFlower(robot, state, legId.from(), legId.to());
            case LOADING_TO_GARDEN:
                return new LoadingPreloads(robot, state, legId.from(), legId.to());
            default:
                throw new IllegalArgumentException("Unknown leg: " + legId);
        }
    }

    private static String sideName(Position side) {
        return side == Position.GARDEN_SHOOT ? "Garden" : "Loading";
    }

    private static Pose shootPose(Position side) {
        return side == Position.GARDEN_SHOOT
                ? Constants.ShootPoses.garden
                : Constants.ShootPoses.loading;
    }

    private static IllegalArgumentException unsupported(String leg, Position currentSide,
                                                          Position intendedSide) {
        return new IllegalArgumentException(
                "SideSwitchShoot." + leg + " has no leg from " + currentSide
                        + " to " + intendedSide);
    }

    private static Position requireShootSide(String leg, Position intendedSide) {
        if (intendedSide != Position.GARDEN_SHOOT
                && intendedSide != Position.LOADING_SHOOT) {
            throw new IllegalArgumentException(
                    "SideSwitchShoot." + leg
                            + " intended side must be a shoot side: " + intendedSide);
        }
        return intendedSide;
    }

    private static Position requireGardenIntended(Position intendedSide) {
        if (intendedSide != Position.GARDEN_SHOOT) {
            throw new IllegalArgumentException(
                    "SideSwitchShoot.LoadingPreloads intended side"
                            + " must be GARDEN_SHOOT: " + intendedSide);
        }
        return intendedSide;
    }

    /** Shared garden-intake leg: intake on the way out, return, then the tree shoot. */
    private static Command gardenIntake(Robot robot, TreeState state, Supplier<Path> toGarden,
                                        Supplier<Path> back, Position intendedSide) {
        return Commands.sequence(
                Commands.runOnce(robot.intake::setFullPower),
                DrivetrainCommands.followForIntake(robot.follower, toGarden, Constants.Timings.gardenIntakeTimeoutMs, Constants.Timings.gardenIntakeTimeMs, robot.clock),
                DrivetrainCommands.followWithTimeout(robot.follower, back, Constants.Tree.Shoot.SHOOT_APPROACH_TIMEOUT_MS, robot.clock),
                TreeShooterCommands.shoot(robot, state, intendedSide, TreeState.IntakeArea.GARDEN));
    }

    /**
     * Shared flower leg: turn to the flower, intake out and back, align
     * to the shoot heading, then the tree shoot. The final align turn
     * mirrors the plain legs: the short returns end facing the flower,
     * so turn to the shoot heading before shooting instead of shooting
     * while still rotating; on the long crossed returns the path
     * already arrives at the shoot heading and the turn only settles.
     */
    private static Command flowerIntake(Robot robot, TreeState state, Supplier<Path> toFlower,
                                        Supplier<Path> back, double flowerHeading, double shootHeading,
                                        Position intendedSide, TreeState.IntakeArea intakeArea) {
        return Commands.sequence(
                Commands.runOnce(robot.intake::setFullPower),
                DrivetrainCommands.turnToHeadingWithTimeout(robot.follower, flowerHeading, Constants.Timings.flowerTurnTimeoutMs, robot.clock),
                Commands.parallel(DrivetrainCommands.followForIntake(robot.follower, toFlower, Constants.Timings.flowerFollowTimeoutMs, Constants.Timings.flowerIntakeTime * 1000L, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.flowerIntakeDeployTValue, () -> robot.intake.setDeployed(true))),
                Commands.parallel(DrivetrainCommands.followWithTimeout(robot.follower, back, Constants.Timings.flowerFollowTimeoutMs, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.flowerIntakeStowTValue, () -> robot.intake.setDeployed(false))),
                DrivetrainCommands.turnToHeadingWithTimeout(robot.follower, shootHeading, Constants.Timings.flowerTurnTimeoutMs, robot.clock),
                TreeShooterCommands.shoot(robot, state, intendedSide, intakeArea))
                .finallyDo(() -> robot.intake.setDeployed(false));
    }

    /**
     * Base for the intake legs: holds the tree state, the delegate
     * plain leg supplying the geometry, and the current/intended
     * shoot sides. Construction-time legs select the delegate in the
     * constructor; runtime legs select it in {@link #buildPaths()}
     * from {@code state.position()} through the same per-intake
     * delegate table. {@code from()} is the current side for
     * construction-time legs and {@link Position#ANY} for runtime
     * legs; {@code to()} and {@code getEndPose()} are the intended
     * side, or ANY / state-evaluated for the inferred runtime form.
     */
    private abstract static class Leg<D extends PathPlanner> extends PathPlanner {
        final TreeState state;
        private final String legName;
        private final String intakeName;
        private final BiFunction<Position, Position, D> delegateFactory;
        private final boolean runtimeCurrentSide;
        private final boolean inferIntendedSide;
        private final Position fixedIntendedSide;
        Position currentSide;
        Position intendedSide;
        D delegate;

        Leg(Robot robot, TreeState state, Position currentSide, Position intendedSide,
            BiFunction<Position, Position, D> delegateFactory,
            String legName, String intakeName) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.state = state;
            this.legName = legName;
            this.intakeName = intakeName;
            this.delegateFactory = delegateFactory;
            this.runtimeCurrentSide = false;
            this.inferIntendedSide = false;
            this.fixedIntendedSide = intendedSide;
            this.currentSide = currentSide;
            this.intendedSide = intendedSide;
            this.delegate = delegateFactory.apply(currentSide, intendedSide);
        }

        Leg(Robot robot, TreeState state, Position intendedSide,
            BiFunction<Position, Position, D> delegateFactory,
            String legName, String intakeName) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.state = Objects.requireNonNull(state, "state");
            this.legName = legName;
            this.intakeName = intakeName;
            this.delegateFactory = delegateFactory;
            this.runtimeCurrentSide = true;
            this.inferIntendedSide = false;
            this.fixedIntendedSide = requireShootSide(legName, intendedSide);
            this.intendedSide = this.fixedIntendedSide;
        }

        Leg(Robot robot, TreeState state,
            BiFunction<Position, Position, D> delegateFactory,
            String legName, String intakeName) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.state = Objects.requireNonNull(state, "state");
            this.legName = legName;
            this.intakeName = intakeName;
            this.delegateFactory = delegateFactory;
            this.runtimeCurrentSide = true;
            this.inferIntendedSide = true;
            this.fixedIntendedSide = null;
        }

        @Override
        public final Position from() {
            // A runtime leg's current side is decided at leg start,
            // after plan validation, so it cannot declare one here.
            return runtimeCurrentSide ? Position.ANY : currentSide;
        }

        @Override
        public final Position to() {
            return inferIntendedSide ? Position.ANY : intendedSide;
        }

        @Override
        public final Pose getEndPose() {
            // The inferred runtime form's end side is the runtime
            // current side, so evaluate the state at call time. See
            // the class javadoc: fixed-plan chaining cannot rely on it.
            return inferIntendedSide
                    ? TreeState.poseFor(state.position())
                    : shootPose(intendedSide);
        }

        @Override
        protected final void buildPaths() {
            if (delegate == null) {
                selectDelegate();
            }
            if (!runtimeCurrentSide) {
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
            Position current = state.position();
            Position intended = inferIntendedSide ? current : fixedIntendedSide;
            // Select first, assign after: if the runtime pair is
            // unsupported this throws with the delegate still null,
            // so toString() stays safe for start()'s telemetry.
            D selected = delegateFactory.apply(current, intended);
            currentSide = current;
            intendedSide = intended;
            delegate = selected;
        }

        final void requireSelectedDelegate() {
            if (delegate == null) {
                throw new IllegalStateException(
                        "SideSwitchShoot." + legName
                                + " paths have not been built; the delegate is"
                                + " selected in buildPaths()");
            }
        }

        @NonNull
        @Override
        public String toString() {
            if (delegate == null) {
                // Runtime form before leg start: no delegate yet, and
                // PathPlanner.start() calls this for failure
                // telemetry, so it must not touch a null delegate.
                return "SideSwitchShoot." + legName
                        + " (current side decided at leg start)";
            }
            String name = "From Shoot " + sideName(currentSide) + " Pose to Intake " + intakeName;
            if (intendedSide != currentSide) {
                name += " to " + sideName(intendedSide);
            }
            return name + " (side-switch)";
        }
    }

    /** Garden intake. Every current/intended shoot-side pair. */
    public static class Garden extends Leg<FromShootGardenPose.ToIntakeGarden> {
        public Garden(Robot robot, TreeState state, Position currentSide, Position intendedSide) {
            super(robot, state, currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "Garden", "Garden");
        }

        public Garden(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
        }

        /** Runtime form: intended side inferred as the current side at leg start. */
        public Garden(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "Garden", "Garden");
        }

        /**
         * Runtime form with a fixed intended side: the current side
         * is read from state at leg start. A factory rather than a
         * constructor because (robot, state, Position) already means
         * the current side.
         */
        public static Garden runtime(Robot robot, TreeState state, Position intendedSide) {
            return new Garden(robot, state, intendedSide, true);
        }

        private Garden(Robot robot, TreeState state, Position intendedSide,
                      boolean runtimeCurrentSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "Garden", "Garden");
        }

        private static FromShootGardenPose.ToIntakeGarden delegateFor(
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

        @Override
        protected Command buildCommand() {
            requireSelectedDelegate();
            return gardenIntake(robot, state, () -> delegate.toGarden, () -> delegate.back,
                    intendedSide);
        }
    }

    /** West flower intake. Every current/intended shoot-side pair. */
    public static class WestFlower extends Leg<FromShootGardenPose.ToIntakeFromWestFlower> {
        public WestFlower(Robot robot, TreeState state, Position currentSide, Position intendedSide) {
            super(robot, state, currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "WestFlower", "West Flower");
        }

        public WestFlower(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
        }

        /** Runtime form: intended side inferred as the current side at leg start. */
        public WestFlower(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "WestFlower", "West Flower");
        }

        /**
         * Runtime form with a fixed intended side: the current side
         * is read from state at leg start. A factory rather than a
         * constructor because (robot, state, Position) already means
         * the current side.
         */
        public static WestFlower runtime(Robot robot, TreeState state, Position intendedSide) {
            return new WestFlower(robot, state, intendedSide, true);
        }

        private WestFlower(Robot robot, TreeState state, Position intendedSide,
                      boolean runtimeCurrentSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "WestFlower", "West Flower");
        }

        private static FromShootGardenPose.ToIntakeFromWestFlower delegateFor(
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

        @Override
        protected Command buildCommand() {
            requireSelectedDelegate();
            return flowerIntake(robot, state, () -> delegate.toFlower, () -> delegate.back,
                    Constants.IntakePoses.westFlower.heading(), shootPose(intendedSide).heading(),
                    intendedSide, TreeState.IntakeArea.WEST_FLOWER);
        }
    }

    /** North flower intake. Every current/intended shoot-side pair. */
    public static class NorthFlower extends Leg<FromShootLoadingPose.ToIntakeFromNorthFlower> {
        public NorthFlower(Robot robot, TreeState state, Position currentSide, Position intendedSide) {
            super(robot, state, currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "NorthFlower", "North Flower");
        }

        public NorthFlower(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
        }

        /** Runtime form: intended side inferred as the current side at leg start. */
        public NorthFlower(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "NorthFlower", "North Flower");
        }

        /**
         * Runtime form with a fixed intended side: the current side
         * is read from state at leg start. A factory rather than a
         * constructor because (robot, state, Position) already means
         * the current side.
         */
        public static NorthFlower runtime(Robot robot, TreeState state, Position intendedSide) {
            return new NorthFlower(robot, state, intendedSide, true);
        }

        private NorthFlower(Robot robot, TreeState state, Position intendedSide,
                      boolean runtimeCurrentSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "NorthFlower", "North Flower");
        }

        private static FromShootLoadingPose.ToIntakeFromNorthFlower delegateFor(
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

        @Override
        protected Command buildCommand() {
            requireSelectedDelegate();
            return flowerIntake(robot, state, () -> delegate.toFlower, () -> delegate.back,
                    Constants.IntakePoses.northFlower.heading(), shootPose(intendedSide).heading(),
                    intendedSide, TreeState.IntakeArea.NORTH_FLOWER);
        }
    }

    /**
     * Loading-zone preload intake (no-show partner). Loading side to
     * garden only. Keeps the TreeLegs.LoadingToGarden sequence shape:
     * intake while driving to the wall, then the garden approach and
     * the tree shoot.
     */
    public static class LoadingPreloads extends Leg<FromShootLoadingPose.ToIntakeLoadingToGarden> {
        public LoadingPreloads(Robot robot, TreeState state, Position currentSide, Position intendedSide) {
            super(robot, state, currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "LoadingPreloads", "Loading Preloads");
        }

        public LoadingPreloads(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
        }

        /** Runtime form: intended side inferred as the current side at leg start. */
        public LoadingPreloads(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "LoadingPreloads", "Loading Preloads");
        }

        /**
         * Runtime form with a fixed intended side: the current side
         * is read from state at leg start. A factory rather than a
         * constructor because (robot, state, Position) already means
         * the current side.
         */
        public static LoadingPreloads runtime(Robot robot, TreeState state, Position intendedSide) {
            return new LoadingPreloads(robot, state, requireGardenIntended(intendedSide), true);
        }

        private LoadingPreloads(Robot robot, TreeState state, Position intendedSide,
                      boolean runtimeCurrentSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "LoadingPreloads", "Loading Preloads");
        }

        private static FromShootLoadingPose.ToIntakeLoadingToGarden delegateFor(
                Robot robot, Position currentSide, Position intendedSide) {
            if (currentSide == Position.LOADING_SHOOT && intendedSide == Position.GARDEN_SHOOT) {
                return new FromShootLoadingPose.ToIntakeLoadingToGarden(robot);
            }
            throw unsupported("LoadingPreloads", currentSide, intendedSide);
        }

        @Override
        protected Command buildCommand() {
            requireSelectedDelegate();
            return Commands.sequence(
                    Commands.runOnce(robot.intake::setFullPower),
                    DrivetrainCommands.followForIntake(robot.follower, () -> delegate.toWall, Constants.Timings.gardenIntakeTimeoutMs, Constants.Timings.gardenIntakeTimeMs, robot.clock),
                    DrivetrainCommands.followWithTimeout(robot.follower, () -> delegate.toGarden, Constants.Tree.Shoot.SHOOT_APPROACH_TIMEOUT_MS, robot.clock),
                    TreeShooterCommands.shoot(robot, state, intendedSide, TreeState.IntakeArea.LOADING_PRELOADS));
        }
    }

    /**
     * Partner-present preload sweep. Every current/intended shoot-side
     * pair. Keeps the plain legs' sequence shape with the ending
     * swapped for the tree shoot. The intake area is LOADING_PRELOADS:
     * the partner's pollen are collected from the loading zone, the
     * same area the tree tracks for the no-show leg, so collecting
     * them marks that area done either way.
     * FLAG (partner preloads): handling pending Shlok's explanation;
     * geometry/assumptions (partner parking spot, sweep, collectability)
     * to be revisited.
     */
    public static class PartnerPreloads extends Leg<FromShootLoadingPose.ToIntakePartnerPreloadsToGarden> {
        public PartnerPreloads(Robot robot, TreeState state, Position currentSide, Position intendedSide) {
            super(robot, state, currentSide, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "PartnerPreloads", "Partner Preloads");
        }

        public PartnerPreloads(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
        }

        /** Runtime form: intended side inferred as the current side at leg start. */
        public PartnerPreloads(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "PartnerPreloads", "Partner Preloads");
        }

        /**
         * Runtime form with a fixed intended side: the current side
         * is read from state at leg start. A factory rather than a
         * constructor because (robot, state, Position) already means
         * the current side.
         */
        public static PartnerPreloads runtime(Robot robot, TreeState state, Position intendedSide) {
            return new PartnerPreloads(robot, state, intendedSide, true);
        }

        private PartnerPreloads(Robot robot, TreeState state, Position intendedSide,
                      boolean runtimeCurrentSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "PartnerPreloads", "Partner Preloads");
        }

        private static FromShootLoadingPose.ToIntakePartnerPreloadsToGarden delegateFor(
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

        @Override
        protected Command buildCommand() {
            requireSelectedDelegate();
            return Commands.sequence(
                    Commands.runOnce(robot.intake::setFullPower),
                    Commands.parallel(DrivetrainCommands.followWithTimeout(robot.follower, () -> delegate.toSweepStart, Constants.Timings.gardenIntakeTimeoutMs, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.flowerIntakeDeployTValue, () -> robot.intake.setDeployed(true))),
                    DrivetrainCommands.followWithTimeout(robot.follower, () -> delegate.sweep, Constants.Timings.gardenIntakeTimeoutMs, robot.clock),
                    new WaitCommand(Constants.Timings.gardenIntakeTimeMs, robot.clock),
                    Commands.parallel(DrivetrainCommands.followWithTimeout(robot.follower, () -> delegate.back, Constants.Timings.gardenIntakeTimeoutMs, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.flowerIntakeStowTValue, () -> robot.intake.setDeployed(false))),
                    TreeShooterCommands.shoot(robot, state, intendedSide, TreeState.IntakeArea.LOADING_PRELOADS));
        }
    }

    /**
     * Preload shoot at garden. No side switch: the preloads always
     * shoot from the garden side, as in TreeLegs.ShootPreloads.
     */
    public static class ShootPreloads extends FromStartGardenPose.ShootPreloads {
        private final TreeState state;

        public ShootPreloads(Robot robot, TreeState state) {
            super(robot);
            this.state = state;
        }

        @Override
        protected Command buildCommand() {
            return Commands.sequence(
                    DrivetrainCommands.followWithTimeout(robot.follower, () -> pathToShoot, Constants.Tree.Shoot.SHOOT_APPROACH_TIMEOUT_MS, robot.clock),
                    TreeShooterCommands.shootPreloads(robot, state));
        }

        @NonNull
        @Override
        public String toString() {
            return "Shoot Preloads at Garden (side-switch)";
        }
    }
}
