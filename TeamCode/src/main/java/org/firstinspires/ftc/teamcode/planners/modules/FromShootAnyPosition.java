package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.rmsftc.cmdlib.cmd.Command;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import com.rmsftc.utils.math.Pose;

/**
 * Plain planner legs parameterized by the robot's current shoot side
 * and the intended shoot side. Each leg takes
 * {@code (robot, currentSide, intendedSide)}; the shorter form
 * {@code (robot, currentSide)} infers the intended side as the current
 * side. This is the {@link SideSwitchShoot} API shape without the
 * side switch: the constructor selects the matching
 * {@link FromShootGardenPose} or {@link FromShootLoadingPose} leg, and
 * that delegate supplies both the paths and the command, ending in
 * the plain lineup wait and shoot. There is no {@code TreeState} and
 * no vision-based change of shoot side, so {@code to()} is the side
 * the leg actually ends at.
 *
 * <p>The delegate is chosen when the leg is constructed. In a fixed
 * plan that is plan-build time, using the side the plan chain says the
 * robot will be on; a selector that constructs legs between cycles
 * can instead pass the side the robot is actually on at runtime.
 * The delegate is held by composition and never scheduled:
 * {@link PathPlanner#preparePaths(Pose)} builds its paths from this
 * leg's start pose, and {@link PathPlanner#prepareCommand()} returns
 * the delegate's command for this leg to run inline.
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

    /**
     * Base for the intake legs: holds the current and intended shoot
     * sides and the delegate plain leg supplying the paths and the
     * command. {@code from()} is the current side, {@code to()} and
     * {@code getEndPose()} the intended side. Unlike SideSwitchShoot,
     * no generic delegate type is needed: nothing here reads the
     * delegate's path fields, only its {@link PathPlanner} surface.
     */
    private abstract static class Leg extends PathPlanner {
        final Position currentSide;
        final Position intendedSide;
        final PathPlanner delegate;

        Leg(Robot robot, Position currentSide, Position intendedSide, PathPlanner delegate) {
            super(robot, robot.follower, robot.shooter, robot.transfer, robot.intake);
            this.currentSide = currentSide;
            this.intendedSide = intendedSide;
            this.delegate = delegate;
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

        @Override
        protected final Command buildCommand() {
            return delegate.prepareCommand();
        }

        @NonNull
        @Override
        public String toString() {
            // The delegate's name already states the actual start side,
            // intake and end side, so reuse it verbatim.
            return delegate.toString();
        }
    }

    /** Garden intake. Every current/intended shoot-side pair. */
    public static class Garden extends Leg {
        public Garden(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, currentSide, intendedSide,
                    delegateFor(robot, currentSide, intendedSide));
        }

        public Garden(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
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
            super(robot, currentSide, intendedSide,
                    delegateFor(robot, currentSide, intendedSide));
        }

        public WestFlower(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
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
            super(robot, currentSide, intendedSide,
                    delegateFor(robot, currentSide, intendedSide));
        }

        public NorthFlower(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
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
            super(robot, currentSide, intendedSide,
                    delegateFor(robot, currentSide, intendedSide));
        }

        public PartnerPreloads(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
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
     * garden only.
     */
    public static class LoadingPreloads extends Leg {
        public LoadingPreloads(Robot robot, Position currentSide, Position intendedSide) {
            super(robot, currentSide, intendedSide,
                    delegateFor(robot, currentSide, intendedSide));
        }

        public LoadingPreloads(Robot robot, Position currentSide) {
            this(robot, currentSide, currentSide);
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
