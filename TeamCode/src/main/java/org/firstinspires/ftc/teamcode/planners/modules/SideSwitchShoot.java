package org.firstinspires.ftc.teamcode.planners.modules;

import androidx.annotation.NonNull;

import com.pedropathing.paths.Path;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import com.rmsftc.cmd1.cmd.WaitCommand;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.commands.DrivetrainCommands;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.planners.tree.TreeShooterCommands;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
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
 * intended) shoot-side pair has a plain leg behind it. The explicit
 * intended side is validated at construction; the runtime current
 * side and pair are validated at leg start, and an unsupported
 * runtime pair throws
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
                return new PartnerPreloads(robot, state, legId.to());
            default:
                throw new IllegalArgumentException("Unknown leg: " + legId);
        }
    }

    private static String sideName(Position side) {
        return side == Position.GARDEN_SHOOT ? "Garden" : "Loading";
    }

    /**
     * Every plain intake-and-shoot planner a side-switch intake leg
     * can delegate to, named as {@link #selectedPlanner} reports
     * them: the four intakes times the four (current, intended)
     * shoot-side pairs.
     */
    public static List<String> allPlanners() {
        Position[] sides = {Position.GARDEN_SHOOT, Position.LOADING_SHOOT};
        List<String> all = new ArrayList<>();
        for (String leg : new String[]{
                Garden.NAME, WestFlower.NAME, NorthFlower.NAME, PartnerPreloads.NAME}) {
            for (Position current : sides) {
                for (Position intended : sides) {
                    all.add(plannerName(leg, current, intended));
                }
            }
        }
        return Collections.unmodifiableList(all);
    }

    /**
     * The planner a started side-switch intake leg delegated to, named
     * as in {@link #allPlanners}; null when {@code leg} is not a
     * side-switch intake leg, has not started, or degraded to a no-op
     * at leg start.
     */
    public static String selectedPlanner(PathPlanner leg) {
        if (!(leg instanceof Leg)) return null;
        Leg<?> sideSwitch = (Leg<?>) leg;
        if (sideSwitch.delegate == null || !leg.pathFailure().isEmpty()) return null;
        return plannerName(sideSwitch.legName, sideSwitch.currentSide, sideSwitch.intendedSide);
    }

    private static String plannerName(String leg, Position current, Position intended) {
        return leg + " " + current + " -> " + intended;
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

    /**
     * Leg-start sanity bound: the measured pose must be within
     * this of {@code poseFor(state.position())} for the leg's
     * delegate geometry to be built from the declared shoot pose.
     * Matches the follow early-end distance: a leg that ended
     * early/settle-short is inside it, a leg built from the wrong
     * side (shoot poses are ~110 in apart) is far outside it.
     */
    static final double LEG_START_MAX_ERROR_IN = 6.0;

    /**
     * Resolves the pose a runtime leg's delegate paths are built
     * from, checking the measured pose against the tracked
     * position first (auto review e9d0485, finding 1: after an
     * unverified arrival the state stayed on the old side, the
     * next leg built its path from that invented pose, the follow
     * "completed" in 20 ms from the wrong side, and the robot
     * swept across the field without shooting again).
     *
     * <ul>
     *   <li>Within {@link #LEG_START_MAX_ERROR_IN} of the tracked
     *       side: build from that shoot pose, as before.</li>
     *   <li>Far from the tracked side but within the bound of the
     *       OTHER shoot pose: the state is stranded on the wrong
     *       side. Correct it to the side the robot is actually on
     *       (the caller's delegate selection then rebuilds from
     *       that side) and latch the reason.</li>
     *   <li>Far from both: rebuild the delegate geometry from the
     *       measured pose itself rather than an invented one, and
     *       latch the reason. The delegate's control points still
     *       steer the curve; only its start point moves.</li>
     *   <li>Control path already aborted, or a non-finite measured
     *       pose: throw, so {@code PathPlanner.start()} degrades
     *       the leg to a no-op. Every remaining runtime leg does
     *       the same, the plan ends, and the auto parks instead of
     *       driving more legs from an invented pose. Exception:
     *       RobotMode.TEST (PathPlannerTestSim simulating every
     *       planner variant, 2026-12-29) clears the abort, corrects
     *       the tracked side to the measured pose's nearest shoot
     *       side, and continues -- in the slow ftcsim plant the
     *       match-tuned timeouts expire short, one unverified
     *       arrival aborted the path after the first garden leg,
     *       and the harness parked instead of simulating the
     *       remaining 15 variants. A non-finite pose still throws
     *       in TEST: there is no measured side to correct to.</li>
     * </ul>
     *
     * A null measured pose (geometry-only builds against a mock
     * robot in unit tests) skips the check and builds from the
     * tracked side; a real robot's {@code getPose()} never
     * returns null. Caller must have a shoot-side position.
     */
    static Pose legStartPose(Robot robot, TreeState state, String legName) {
        Pose actual = robot.getPose();
        if (state.controlPathAborted()) {
            if (robot.robotMode != RobotMode.TEST || actual == null
                    || !Double.isFinite(actual.x()) || !Double.isFinite(actual.y())) {
                throw new IllegalStateException("SideSwitchShoot." + legName
                        + " skipped: control path aborted ("
                        + state.controlPathFailure() + "); auto parks");
            }
            // TEST harness only (see javadoc): recover from the
            // measured pose so the remaining variants still run.
            Position nearest = actual.distance(TreeState.poseFor(Position.GARDEN_SHOOT))
                    <= actual.distance(TreeState.poseFor(Position.LOADING_SHOOT))
                    ? Position.GARDEN_SHOOT : Position.LOADING_SHOOT;
            robot.recordLegTiming(String.format(
                    "SideSwitchShoot.%s leg start: TEST harness cleared control-path"
                            + " abort (%s); tracked side corrected to measured nearest %s",
                    legName, state.controlPathFailure(), nearest));
            state.clearControlPathAbort();
            state.setPosition(nearest);
        }
        Position tracked = state.position();
        Pose trackedPose = TreeState.poseFor(tracked);
        if (actual == null) return trackedPose;
        if (!Double.isFinite(actual.x()) || !Double.isFinite(actual.y())
                || !Double.isFinite(actual.heading())) {
            String reason = "SideSwitchShoot." + legName
                    + " leg start pose is non-finite (" + actual
                    + "); control path aborted so the auto parks";
            state.abortControlPath(reason);
            throw new IllegalStateException(reason);
        }
        double trackedError = actual.distance(trackedPose);
        if (trackedError <= LEG_START_MAX_ERROR_IN) return trackedPose;
        Position other = TreeState.otherShootPosition(tracked);
        Pose otherPose = TreeState.poseFor(other);
        double otherError = actual.distance(otherPose);
        if (otherError <= LEG_START_MAX_ERROR_IN) {
            String reason = String.format(
                    "SideSwitchShoot.%s leg start: measured pose %.1f in from tracked %s"
                            + " but %.1f in from %s; state corrected and delegate"
                            + " rebuilt from the measured side",
                    legName, trackedError, tracked, otherError, other);
            // TEST corrections are expected plant-slowness, not a
            // leg failure: timing line only, no latched failure.
            if (robot.robotMode != RobotMode.TEST) robot.latchLegPathFailure(reason);
            robot.recordLegTiming(reason);
            state.setPosition(other);
            return otherPose;
        }
        String reason = String.format(
                "SideSwitchShoot.%s leg start: measured pose %.1f in from tracked %s"
                        + " (%.1f in from %s); delegate rebuilt from the measured pose",
                legName, trackedError, tracked, otherError, other);
        if (robot.robotMode != RobotMode.TEST) robot.latchLegPathFailure(reason);
        robot.recordLegTiming(reason);
        return actual;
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


    /** Shared garden-intake leg: intake on the way out, return, then the tree shoot.
     * Outbound follow timeout comes from the delegate plain leg, so the
     * crossed loading-to-garden outbound keeps its longer bound here
     * too; the return is capped at GARDEN_RETURN_TIMEOUT_MS (6 s,
     * matching the delegate bound) and may early-end at the
     * completion threshold when close to the shoot pose
     * (2026-12-28 speed cuts). */
    private static Command gardenIntake(Robot robot, TreeState state, Supplier<Path> toGarden,
                                        Supplier<Path> back, double outboundFollowTimeoutMs,
                                        Position intendedSide) {
        return Commands.sequence(
                Commands.runOnce(robot.intake::setFullPower),
                DrivetrainCommands.followForIntake(robot, "SideSwitch garden intake", toGarden, outboundFollowTimeoutMs, Constants.Timings.gardenIntakeTimeMs, robot.clock),
                ShooterCommands.warmUpArducam(robot),
                DrivetrainCommands.followWithTimeoutEarlyEnd(robot, "SideSwitch garden return", back, Constants.Tree.Shoot.GARDEN_RETURN_TIMEOUT_MS, robot.clock),
                TreeShooterCommands.shoot(robot, state, intendedSide, TreeState.IntakeArea.GARDEN))
                .finallyDo(() -> ShooterCommands.releaseArducam(robot));
    }

    /**
     * Shared flower leg (2026-12-28 motion redesign, Shlok): at the
     * shoot pose the deployer is commanded down (no pause; travel
     * overlaps what follows), the robot turns in place for most of
     * the heading change, then drives into the flower at full speed
     * while finishing the turn (outbound path blend starts at the
     * turn-most heading; arrival heading gate is the backstop).
     * Right after driving finishes it jiggles +/-30 deg x3 at the
     * flower, intake on, deployer down. Then it drives back while
     * turning to the shoot heading, a heading-finish gate makes
     * sure that turn completes before the tree shoot, and only
     * then is the deployer raised -- never moved next to the
     * flower. Follow timeouts come from the delegate plain leg, so
     * crossed segments keep their longer bound here too.
     */
    private static Command flowerIntake(Robot robot, TreeState state, Supplier<Path> toFlower,
                                        Supplier<Path> back,
                                        double outboundFollowTimeoutMs, double returnFollowTimeoutMs,
                                        double flowerHeading, double shootHeading,
                                        Position intendedSide, TreeState.IntakeArea intakeArea) {
        return Commands.sequence(
                Commands.runOnce(robot.intake::setFullPower),
                ShooterCommands.lowerDeployerForFlower(robot),
                DrivetrainCommands.turnMostToFlowerHeading(robot, "SideSwitch flower", flowerHeading, robot.clock),
                DrivetrainCommands.followForFlowerIntake(robot, "SideSwitch flower intake", toFlower, outboundFollowTimeoutMs, 0, robot.clock),
                DrivetrainCommands.jiggleAtFlower(robot, "SideSwitch flower", flowerHeading, robot.clock),
                ShooterCommands.warmUpArducam(robot),
                DrivetrainCommands.followWithTimeout(robot, "SideSwitch flower return", back, returnFollowTimeoutMs, robot.clock),
                DrivetrainCommands.headingFinish(robot, "SideSwitch flower", shootHeading, Constants.Timings.flowerTurnTimeoutMs, robot.clock),
                ShooterCommands.raiseDeployerAfterFlowerReturn(robot),
                TreeShooterCommands.shoot(robot, state, intendedSide, intakeArea))
                .finallyDo(() -> {
                    robot.intake.setDeployed(false);
                    ShooterCommands.releaseArducam(robot);
                });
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
            // Leg-start sanity first (see legStartPose): it may
            // correct a stranded state to the measured side, in
            // which case delegate selection below must read the
            // corrected position. A non-shoot tracked position
            // skips it so selectDelegate throws the unsupported
            // pair exactly as before.
            Position tracked = state.position();
            Pose runtimeStartPose = tracked == Position.GARDEN_SHOOT
                    || tracked == Position.LOADING_SHOOT
                    ? legStartPose(robot, state, legName) : null;
            selectDelegate();
            // Derive the start pose from the runtime current side,
            // not the startPose field: a fixed plan set that field
            // from the declared chain, which may be the wrong side
            // after a preceding side switch.
            if (runtimeStartPose == null) {
                runtimeStartPose = TreeState.poseFor(currentSide);
            }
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
        /** Leg name in telemetry and {@link #selectedPlanner}. */
        public static final String NAME = "Garden";

        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public Garden(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "Garden");
        }

        /** Intended side inferred as the current side at leg start. */
        public Garden(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "Garden");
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
        /** Leg name in telemetry and {@link #selectedPlanner}. */
        public static final String NAME = "WestFlower";

        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public WestFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "West Flower");
        }

        /** Intended side inferred as the current side at leg start. */
        public WestFlower(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "West Flower");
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
                    delegate.outboundFollowTimeoutMs(), delegate.returnFollowTimeoutMs(),
                    delegate.toFlower.endPose().heading(), delegate.back.endPose().heading(),
                    intendedSide, TreeState.IntakeArea.WEST_FLOWER);
        }
    }

    /** North flower intake. Every current/intended shoot-side pair. */
    public static class NorthFlower extends Leg<FromShootLoadingPose.ToIntakeFromNorthFlower> {
        /** Leg name in telemetry and {@link #selectedPlanner}. */
        public static final String NAME = "NorthFlower";

        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public NorthFlower(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "North Flower");
        }

        /** Intended side inferred as the current side at leg start. */
        public NorthFlower(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "North Flower");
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
                    delegate.outboundFollowTimeoutMs(), delegate.returnFollowTimeoutMs(),
                    delegate.toFlower.endPose().heading(), delegate.back.endPose().heading(),
                    intendedSide, TreeState.IntakeArea.NORTH_FLOWER);
        }
    }

    /**
     * Partner-preload sweep: the partner's row at y = 70.75, swept
     * west from x = 20 to the wall. Every current/intended shoot-side
     * pair. Keeps the plain legs' sequence shape with the ending
     * swapped for the tree shoot. The intake area is LOADING_PRELOADS.
     */
    public static class PartnerPreloads extends Leg<FromShootLoadingPose.ToIntakePartnerPreloadsToGarden> {
        /** Leg name in telemetry and {@link #selectedPlanner}. */
        public static final String NAME = "PartnerPreloads";

        /**
         * Fixed intended side; the current side is read from state
         * at leg start.
         */
        public PartnerPreloads(Robot robot, TreeState state, Position intendedSide) {
            super(robot, state, intendedSide,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "Partner Preloads");
        }

        /** Intended side inferred as the current side at leg start. */
        public PartnerPreloads(Robot robot, TreeState state) {
            super(robot, state,
                    (current, intended) -> delegateFor(robot, current, intended),
                    NAME, "Partner Preloads");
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
                    Commands.parallel(DrivetrainCommands.followWithTimeout(robot, toString(), () -> delegate.toSweepStart, Constants.Timings.gardenIntakeTimeoutMs, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.partnerSweepDeployTValue, () -> robot.intake.setDeployed(true))),
                    DrivetrainCommands.followWithTimeout(robot, toString(), () -> delegate.sweep, Constants.Timings.gardenIntakeTimeoutMs, robot.clock),
                    new WaitCommand(Constants.Timings.gardenIntakeTimeMs, robot.clock),
                    ShooterCommands.warmUpArducam(robot),
                    Commands.parallel(DrivetrainCommands.followWithTimeout(robot, toString(), () -> delegate.back, Constants.Timings.gardenIntakeTimeoutMs, robot.clock), DrivetrainCommands.runAtCompletion(robot, Constants.Values.partnerSweepStowTValue, () -> robot.intake.setDeployed(false))),
                    TreeShooterCommands.shoot(robot, state, intendedSide, TreeState.IntakeArea.LOADING_PRELOADS))
                    // Interrupt cleanup like the flower legs, plus
                    // stopping the intake: park can cancel this leg
                    // mid-sweep with the deployer down and the
                    // intake at full power, and releasing only the
                    // camera left both running into the park drive
                    // (auto review e9d0485, finding 12).
                    .finallyDo(() -> {
                        robot.intake.setDeployed(false);
                        robot.intake.stopImmediately();
                        ShooterCommands.releaseArducam(robot);
                    });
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
                    ShooterCommands.warmUpArducam(robot),
                    DrivetrainCommands.followWithTimeout(robot, toString(), () -> pathToShoot, Constants.Tree.Shoot.SHOOT_APPROACH_TIMEOUT_MS, robot.clock),
                    TreeShooterCommands.shootPreloads(robot, state))
                    .finallyDo(() -> ShooterCommands.releaseArducam(robot));
        }

        @NonNull
        @Override
        public String toString() {
            return "Shoot Preloads at Garden (side-switch)";
        }
    }
}
