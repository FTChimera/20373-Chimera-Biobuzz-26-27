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
 * Side-switch versions of the shared planner legs, parameterized by
 * the intended shoot side. This replaces the old TreeLegs, whose legs
 * each hardcoded one start side: one class per intake now covers
 * every supported (current, intended) pair.
 *
 * <p>The current side is never a constructor input: both constructor
 * forms read it from {@link TreeState#position()} in
 * {@code buildPaths()} at leg start, so a leg already placed in a
 * fixed sequence adapts if a preceding side-switch leg ended on the
 * other side. {@code (robot, state, intendedSide)} fixes the
 * intended side; {@code (robot, state)} infers it as the current
 * side at runtime. ShootPreloads has no such form; it always starts
 * at garden.
 *
 * <p>Geometry comes from a delegate plain-module leg chosen by the
 * (current, intended) pair, held by composition and never scheduled:
 * {@link PathPlanner#preparePaths(Pose)} builds its paths, and
 * {@code buildCommand()} drives the delegate's package-private path
 * fields (this class lives in {@code planners.modules} for that
 * access, the same reason TreeLegs did). The delegate and its start
 * pose are both derived from the runtime current side
 * ({@link TreeState#poseFor(Position)}), deliberately ignoring the
 * {@code startPose} field a fixed plan set from the declared chain.
 * The ending {@code waitForHiveLineup + shootAllPollen} of the plain
 * legs is replaced by the tree shoot step
 * ({@link TreeShooterCommands#shoot}), which checks the latest camera
 * result after bounded physical settling (plain tag rule: any alliance
 * tag shoots from the intended side, else one measured side switch)
 * and records the side actually shot from, outcome and intake area
 * back into the tree state, so the next runtime leg decides from the
 * side this leg actually ended on.
 *
 * <p>Because the current side is unknown at plan-validation time,
 * {@code from()} is {@link Position#ANY}, which {@code Plan} skips
 * while validating the chain. The fixed-intended form still reports
 * its intended side from {@code to()} and {@code getEndPose()}, so it
 * chains on the end side in a fixed plan. The inferred form reports
 * {@code to()} as {@link Position#ANY} and evaluates
 * {@code getEndPose()} from the tree state at call time; fixed-plan
 * chaining cannot rely on that end pose, so its intended home is a
 * dynamic selector.
 *
 * <p>Supported pairs are the full matrix for the west flower, north
 * flower, garden and partner-preload intakes: every (current,
 * intended) shoot-side pair has a plain leg behind it. The
 * loading-zone preload intake (no-show partner) is the exception --
 * it only starts from the loading side and ends at garden, so its
 * inferred form has no supported pair. The explicit intended side
 * is validated at construction (for loading preloads it must be
 * garden); the runtime current side and pair are validated at leg
 * start, and an unsupported runtime pair throws
 * {@link IllegalArgumentException} from {@code buildPaths()}, which
 * {@link PathPlanner#start()} degrades to a no-op leg with
 * telemetry, rather than silently building a wrong path.
 *
 * <p>{@link PathPlanner#to()} declares the <em>intended</em> side: a
 * side switch can end the leg at the other shoot pose, and
 * {@link TreeState} tracks the side actually shot from (the same
 * caveat the TreeLegs legs had). Legs read that tracked side at leg
 * start, which is what lets fixed sequences of side-switch legs
 * adapt after a switch.
 */
public final class SideSwitchShoot {

    private SideSwitchShoot() {
    }

    /**
     * Creates the side-switch leg for {@code legId}, with the intended
     * side {@code legId.to()}; the current side is read from the state
     * at leg start. {@link TreeState#selectLeg} only returns a leg
     * whose {@code from()} matches the position it was given, so the
     * runtime current side is the {@code legId.from()} side the
     * selector picked for.
     */
    public static PathPlanner create(TreeState.LegId legId, Robot robot, TreeState state) {
        switch (legId) {
            case SHOOT_PRELOADS:
                return new ShootPreloads(robot, state);
            case GARDEN_TO_LOADING:
            case GARDEN:
                return new Garden(robot, state, legId.to());
            case WEST_FLOWER:
            case WEST_FLOWER_TO_GARDEN:
                return new WestFlower(robot, state, legId.to());
            case NORTH_FLOWER:
                return new NorthFlower(robot, state, legId.to());
            case LOADING_TO_GARDEN:
                return new LoadingPreloads(robot, state, legId.to());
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

    /** Shared garden-intake leg: intake on the way out, return, then the tree shoot.
     * Outbound follow timeout comes from the delegate plain leg, so the
     * crossed loading-to-garden outbound keeps its longer bound here
     * too; the return stays at SHOOT_APPROACH_TIMEOUT_MS (10 s). */
    private static Command gardenIntake(Robot robot, TreeState state, Supplier<Path> toGarden,
                                        Supplier<Path> back, double outboundFollowTimeoutMs,
                                        Position intendedSide) {
        return Commands.sequence(
                Commands.runOnce(robot.intake::setFullPower),
                DrivetrainCommands.followForIntake(robot.follower, toGarden, outboundFollowTimeoutMs, Constants.Timings.gardenIntakeTimeMs, robot.clock),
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
     * Follow timeouts come from the delegate plain leg, so crossed
     * segments keep their longer bound here too.
     */
    private static Command flowerIntake(Robot robot, TreeState state, Supplier<Path> toFlower,
                                        Supplier<Path> back, double flowerHeading, double shootHeading,
                                        double outboundFollowTimeoutMs, double returnFollowTimeoutMs,
                                        Position intendedSide, TreeState.IntakeArea intakeArea) {
        return Commands.sequence(
                Commands.runOnce(robot.intake::setFullPower),
                DrivetrainCommands.turnToHeadingWithTimeout(robot.follower, flowerHeading, Constants.Timings.flowerTurnTimeoutMs, robot.clock),
                Commands.parallel(DrivetrainCommands.followForIntake(robot.follower, toFlower, outboundFollowTimeoutMs, Constants.Timings.flowerIntakeTime * 1000L, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.flowerIntakeDeployTValue, () -> robot.intake.setDeployed(true))),
                Commands.parallel(DrivetrainCommands.followWithTimeout(robot.follower, back, returnFollowTimeoutMs, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.flowerIntakeStowTValue, () -> robot.intake.setDeployed(false))),
                DrivetrainCommands.turnToHeadingWithTimeout(robot.follower, shootHeading, Constants.Timings.flowerTurnTimeoutMs, robot.clock),
                TreeShooterCommands.shoot(robot, state, intendedSide, intakeArea))
                .finallyDo(() -> robot.intake.setDeployed(false));
    }

    /**
     * Base for the intake legs: holds the tree state, the delegate
     * plain leg supplying the geometry, and the intended shoot side.
     * The delegate is selected in {@link #buildPaths()} from
     * {@code state.position()} through the per-intake delegate table.
     * {@code from()} is {@link Position#ANY} (the current side is
     * decided at leg start, after plan validation); {@code to()} and
     * {@code getEndPose()} are the intended side, or ANY /
     * state-evaluated for the inferred form.
     */
    private abstract static class Leg<D extends PathPlanner> extends PathPlanner {
        final TreeState state;
        private final String legName;
        private final String intakeName;
        private final BiFunction<Position, Position, D> delegateFactory;
        private final boolean inferIntendedSide;
        private final Position fixedIntendedSide;
        Position currentSide;
        Position intendedSide;
        D delegate;

        Leg(Robot robot, TreeState state, Position intendedSide,
            BiFunction<Position, Position, D> delegateFactory,
            String legName, String intakeName) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.state = Objects.requireNonNull(state, "state");
            this.legName = legName;
            this.intakeName = intakeName;
            this.delegateFactory = delegateFactory;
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
            this.inferIntendedSide = true;
            this.fixedIntendedSide = null;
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
            // The inferred form's end side is the runtime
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
                // Before leg start: no delegate yet, and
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
        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public Garden(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "Garden", "Garden");
        }

        /** Intended side inferred as the current side at leg start. */
        public Garden(Robot robot, TreeState state) {
            super(robot, state,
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
                    delegate.outboundFollowTimeoutMs(), intendedSide);
        }
    }

    /** West flower intake. Every current/intended shoot-side pair. */
    public static class WestFlower extends Leg<FromShootGardenPose.ToIntakeFromWestFlower> {
        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public WestFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "WestFlower", "West Flower");
        }

        /** Intended side inferred as the current side at leg start. */
        public WestFlower(Robot robot, TreeState state) {
            super(robot, state,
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
                    delegate.outboundFollowTimeoutMs(), delegate.returnFollowTimeoutMs(),
                    intendedSide, TreeState.IntakeArea.WEST_FLOWER);
        }
    }

    /** North flower intake. Every current/intended shoot-side pair. */
    public static class NorthFlower extends Leg<FromShootLoadingPose.ToIntakeFromNorthFlower> {
        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public NorthFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "NorthFlower", "North Flower");
        }

        /** Intended side inferred as the current side at leg start. */
        public NorthFlower(Robot robot, TreeState state) {
            super(robot, state,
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
                    delegate.outboundFollowTimeoutMs(), delegate.returnFollowTimeoutMs(),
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
        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public LoadingPreloads(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, requireGardenIntended(intendedSide),
                    (current, intended) -> delegateFor(robot, current, intended),
                    "LoadingPreloads", "Loading Preloads");
        }

        /** Intended side inferred as the current side at leg start. */
        public LoadingPreloads(Robot robot, TreeState state) {
            super(robot, state,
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
        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public PartnerPreloads(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    "PartnerPreloads", "Partner Preloads");
        }

        /** Intended side inferred as the current side at leg start. */
        public PartnerPreloads(Robot robot, TreeState state) {
            super(robot, state,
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
