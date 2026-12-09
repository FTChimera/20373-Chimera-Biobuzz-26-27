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

import java.util.function.Supplier;

/**
 * Side-switch versions of the shared planner legs, parameterized by the
 * robot's current shoot side and the intended shoot side. Each leg
 * takes {@code (robot, state, currentSide, intendedSide)}; the
 * two-argument-side form {@code (robot, state, currentSide)} infers the
 * intended side as the current side. This replaces the old TreeLegs,
 * whose legs each hardcoded one start side: one class per intake now
 * covers every supported (current, intended) pair.
 *
 * <p>Geometry comes from a delegate plain-module leg chosen by the
 * (current, intended) pair, held by composition and never scheduled:
 * {@link PathPlanner#preparePaths(Pose)} builds its paths from this
 * leg's start pose, and {@code buildCommand()} drives the delegate's
 * package-private path fields (this class lives in
 * {@code planners.modules} for that access, the same reason TreeLegs
 * did). The ending {@code waitForHiveLineup + shootAllPollen} of the
 * plain legs is replaced by the tree shoot step
 * ({@link TreeShooterCommands#shoot}), which checks the latest camera
 * result after bounded physical settling (plain tag rule: any alliance
 * tag shoots from the intended side, else one measured side switch).
 *
 * <p>Supported pairs are the full matrix for the west flower, north
 * flower, garden and partner-preload intakes: every (current,
 * intended) shoot-side pair has a plain leg behind it. The
 * loading-zone preload intake (no-show partner) is the exception --
 * it only starts from the loading side and ends at garden. Any other
 * pair (including a non-shoot current or intended side) throws
 * {@link IllegalArgumentException} in the constructor, at plan-build
 * time, rather than silently building a wrong path.
 *
 * <p>{@link PathPlanner#to()} declares the <em>intended</em> side: a
 * side switch can end the leg at the other shoot pose, and
 * {@link TreeState} tracks the side actually shot from (the same
 * caveat the TreeLegs legs had). A caller chaining legs statically
 * must therefore read the current side from the tree state between
 * legs, the way GardenSoloCycleCommand does, not from the plan chain.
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
     * Base for the intake legs: holds the tree state, the current and
     * intended shoot sides, and the delegate plain leg supplying the
     * geometry. {@code from()} is the current side, {@code to()} and
     * {@code getEndPose()} the intended side.
     */
    private abstract static class Leg<D extends PathPlanner> extends PathPlanner {
        final TreeState state;
        final Position currentSide;
        final Position intendedSide;
        final D delegate;
        private final String intakeName;

        Leg(Robot robot, TreeState state, Position currentSide, Position intendedSide,
            D delegate, String intakeName) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.state = state;
            this.currentSide = currentSide;
            this.intendedSide = intendedSide;
            this.delegate = delegate;
            this.intakeName = intakeName;
        }

        @Override
        public final Position from() {
            return currentSide;
        }

        @Override
        public final Position to() {
            return intendedSide;
        }

        @Override
        public final Pose getEndPose() {
            return shootPose(intendedSide);
        }

        @Override
        protected final void buildPaths() {
            delegate.preparePaths(startPose);
        }

        @NonNull
        @Override
        public String toString() {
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
                    delegateFor(robot, currentSide, intendedSide), "Garden");
        }

        public Garden(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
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
            return gardenIntake(robot, state, () -> delegate.toGarden, () -> delegate.back,
                    intendedSide);
        }
    }

    /** West flower intake. Every current/intended shoot-side pair. */
    public static class WestFlower extends Leg<FromShootGardenPose.ToIntakeFromWestFlower> {
        public WestFlower(Robot robot, TreeState state, Position currentSide, Position intendedSide) {
            super(robot, state, currentSide, intendedSide,
                    delegateFor(robot, currentSide, intendedSide), "West Flower");
        }

        public WestFlower(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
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
            return flowerIntake(robot, state, () -> delegate.toFlower, () -> delegate.back,
                    Constants.IntakePoses.westFlower.heading(), shootPose(intendedSide).heading(),
                    intendedSide, TreeState.IntakeArea.WEST_FLOWER);
        }
    }

    /** North flower intake. Every current/intended shoot-side pair. */
    public static class NorthFlower extends Leg<FromShootLoadingPose.ToIntakeFromNorthFlower> {
        public NorthFlower(Robot robot, TreeState state, Position currentSide, Position intendedSide) {
            super(robot, state, currentSide, intendedSide,
                    delegateFor(robot, currentSide, intendedSide), "North Flower");
        }

        public NorthFlower(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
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
                    delegateFor(robot, currentSide, intendedSide), "Loading Preloads");
        }

        public LoadingPreloads(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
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
                    delegateFor(robot, currentSide, intendedSide), "Partner Preloads");
        }

        public PartnerPreloads(Robot robot, TreeState state, Position currentSide) {
            this(robot, state, currentSide, currentSide);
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
