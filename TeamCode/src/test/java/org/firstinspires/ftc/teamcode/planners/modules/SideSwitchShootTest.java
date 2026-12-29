package org.firstinspires.ftc.teamcode.planners.modules;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;
import static org.mockito.ArgumentMatchers.contains;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;
import java.util.function.Function;

/**
 * The planner matrix: {FromShootGardenPose, FromShootLoadingPose,
 * SideSwitchShoot} x {west flower, north flower, garden, partner
 * preload} x {garden shoot, loading shoot} = 24 planners. The plain
 * hosts fix the start side (8 legs each); SideSwitchShoot reads the
 * current side from the tree state at leg start, so its 8 planners
 * cover all 16 (current, intended) pairs. Loading preloads are
 * outside the matrix: loading-to-garden only. The fixed-intended
 * form reports its intended side from to()/getEndPose(); the
 * inferred form reports ANY with an end pose evaluated from the
 * state at call time; from() is ANY either way, since the current
 * side is decided at leg start ({@code buildPaths()}). Explicit
 * intended sides are validated at construction; runtime current
 * sides and pairs are validated at leg start.
 */
public class SideSwitchShootTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();
    private Robot robot;
    private TreeState state;

    @Before
    public void setUp() {
        robot = mock(Robot.class);
        robot.follower = mock(Follower.class);
        robot.intake = mock(Intake.class);
        robot.transfer = mock(Transfer.class);
        robot.shooter = mock(Shooter.class);
        state = new TreeState();
    }

    private void assertLeg(PathPlanner leg, Position from, Position to) {
        assertEquals(from, leg.from());
        assertEquals(to, leg.to());
        assertSame(to == Position.GARDEN_SHOOT
                ? Constants.ShootPoses.garden
                : Constants.ShootPoses.loading, leg.getEndPose());
        // Geometry builds from the declared start side, not just the
        // constructor: catches a delegate/control-point mix-up.
        leg.preparePaths(from == Position.GARDEN_SHOOT
                ? Constants.ShootPoses.garden
                : Constants.ShootPoses.loading);
    }

    private static final Position[] SHOOT_SIDES = {
            Position.GARDEN_SHOOT, Position.LOADING_SHOOT
    };

    @Test
    public void plainGardenHostMatrix() {
        assertLeg(new FromShootGardenPose.ToIntakeFromWestFlower(robot),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootGardenPose.ToIntakeWestFlowerToLoading(robot),
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new FromShootGardenPose.ToIntakeNorthFlowerToGarden(robot),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootGardenPose.ToIntakeNorthFlowerToLoading(robot),
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new FromShootGardenPose.ToIntakeGarden(robot),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootGardenPose.ToIntakeGardenToLoading(robot),
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new FromShootGardenPose.ToIntakePartnerPreloadsToGarden(robot),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootGardenPose.ToIntakePartnerPreloadsToLoading(robot),
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT);
    }

    @Test
    public void plainLoadingHostMatrix() {
        assertLeg(new FromShootLoadingPose.ToIntakeWestFlowerToGarden(robot),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootLoadingPose.ToIntakeWestFlowerToLoading(robot),
                Position.LOADING_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new FromShootLoadingPose.ToIntakeFromNorthFlowerToGarden(robot),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootLoadingPose.ToIntakeFromNorthFlower(robot),
                Position.LOADING_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new FromShootLoadingPose.ToIntakeGarden(robot),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootLoadingPose.ToIntakeGardenToLoading(robot),
                Position.LOADING_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new FromShootLoadingPose.ToIntakePartnerPreloadsToGarden(robot),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new FromShootLoadingPose.ToIntakePartnerPreloadsToLoading(robot),
                Position.LOADING_SHOOT, Position.LOADING_SHOOT);
    }

    /**
     * Crossed west-flower segments (98.6-100.8 in curves, 28.2-28.8
     * in/s average at 3.5 s) get crossedFollowTimeoutMs; crossed
     * north-flower segments (118.2-125.7 in, 33.8-35.9 in/s at 3.5 s)
     * get longCrossedFollowTimeoutMs; short segments stay at
     * flowerFollowTimeoutMs so a wedged robot gives up fast. Partner
     * and loading-preload legs stay at gardenIntakeTimeoutMs (5 s)
     * and are not covered here.
     */
    @Test
    public void crossedFlowerSegmentsGetLongerFollowTimeout() {
        double plain = Constants.Timings.flowerFollowTimeoutMs;
        double crossed = Constants.Timings.crossedFollowTimeoutMs;
        double longCrossed = Constants.Timings.longCrossedFollowTimeoutMs;
        assertEquals(5000, crossed, 0);
        assertEquals(6000, longCrossed, 0);
        // West flower: garden outbound/return short, loading
        // outbound and loading return long.
        assertFlowerTimeouts(new FromShootGardenPose.ToIntakeFromWestFlower(robot), plain, plain);
        assertFlowerTimeouts(new FromShootGardenPose.ToIntakeWestFlowerToLoading(robot), plain, crossed);
        assertFlowerTimeouts(new FromShootLoadingPose.ToIntakeWestFlowerToGarden(robot), crossed, plain);
        assertFlowerTimeouts(new FromShootLoadingPose.ToIntakeWestFlowerToLoading(robot), crossed, crossed);
        // North flower: loading outbound/return short, garden
        // corridor outbound and garden return longest.
        assertFlowerTimeouts(new FromShootLoadingPose.ToIntakeFromNorthFlower(robot), plain, plain);
        assertFlowerTimeouts(new FromShootLoadingPose.ToIntakeFromNorthFlowerToGarden(robot), plain, longCrossed);
        assertFlowerTimeouts(new FromShootGardenPose.ToIntakeNorthFlowerToLoading(robot), longCrossed, plain);
        assertFlowerTimeouts(new FromShootGardenPose.ToIntakeNorthFlowerToGarden(robot), longCrossed, longCrossed);
    }

    /**
     * Crossed garden segments (loading-to-garden outbound 138.3 in,
     * garden-to-loading return 138.3 in, 27.7 in/s average at
     * 5 s) get longCrossedFollowTimeoutMs; plain garden segments
     * (60.1 in) stay at gardenIntakeTimeoutMs.
     */
    @Test
    public void crossedGardenSegmentsGetLongerFollowTimeout() {
        double plain = Constants.Timings.gardenIntakeTimeoutMs;
        double longCrossed = Constants.Timings.longCrossedFollowTimeoutMs;
        assertEquals(5000, plain, 0);
        assertEquals(6000, longCrossed, 0);
        assertGardenTimeouts(new FromShootGardenPose.ToIntakeGarden(robot), plain, plain);
        assertGardenTimeouts(new FromShootGardenPose.ToIntakeGardenToLoading(robot), plain, longCrossed);
        assertGardenTimeouts(new FromShootLoadingPose.ToIntakeGarden(robot), longCrossed, plain);
        assertGardenTimeouts(new FromShootLoadingPose.ToIntakeGardenToLoading(robot), longCrossed, longCrossed);
    }

    private void assertGardenTimeouts(FromShootGardenPose.ToIntakeGarden leg,
                                      double outboundMs, double returnMs) {
        assertEquals(outboundMs, leg.outboundFollowTimeoutMs(), 0);
        assertEquals(returnMs, leg.returnFollowTimeoutMs(), 0);
    }

    private void assertFlowerTimeouts(FromShootGardenPose.ToIntakeFromWestFlower leg,
                                      double outboundMs, double returnMs) {
        assertEquals(outboundMs, leg.outboundFollowTimeoutMs(), 0);
        assertEquals(returnMs, leg.returnFollowTimeoutMs(), 0);
    }

    private void assertFlowerTimeouts(FromShootLoadingPose.ToIntakeFromNorthFlower leg,
                                      double outboundMs, double returnMs) {
        assertEquals(outboundMs, leg.outboundFollowTimeoutMs(), 0);
        assertEquals(returnMs, leg.returnFollowTimeoutMs(), 0);
    }

    private void assertUnsupported(Runnable construction) {
        try {
            construction.run();
            fail("Expected IllegalArgumentException for unsupported pair");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("SideSwitchShoot"));
        }
    }

    @Test
    public void factoryMapsEveryLegId() {
        for (TreeState.LegId legId : TreeState.LegId.values()) {
            // selectLeg only returns a leg whose from() matches the
            // position it was given, so the runtime current side at
            // leg start is legId.from().
            state.setPosition(legId.from());
            PathPlanner leg = SideSwitchShoot.create(legId, robot, state);
            assertEquals(legId.to(), leg.to());
            if (legId == TreeState.LegId.SHOOT_PRELOADS) {
                assertEquals(Position.GARDEN_START, leg.from());
            } else {
                // Runtime legs cannot declare a from() at
                // plan-validation time.
                assertEquals(Position.ANY, leg.from());
                // Delegate selection at leg start picks the
                // legId.from() -> legId.to() pair; the declared-chain
                // start pose is deliberately the wrong side.
                leg.preparePaths(shootPose(otherSide(legId.from())));
            }
        }
        assertTrue(SideSwitchShoot.create(TreeState.LegId.SHOOT_PRELOADS, robot, state)
                instanceof SideSwitchShoot.ShootPreloads);
        assertTrue(SideSwitchShoot.create(TreeState.LegId.GARDEN_TO_LOADING, robot, state)
                instanceof SideSwitchShoot.Garden);
        assertTrue(SideSwitchShoot.create(TreeState.LegId.WEST_FLOWER_TO_GARDEN, robot, state)
                instanceof SideSwitchShoot.WestFlower);
        assertTrue(SideSwitchShoot.create(TreeState.LegId.NORTH_FLOWER, robot, state)
                instanceof SideSwitchShoot.NorthFlower);
        assertTrue(SideSwitchShoot.create(TreeState.LegId.LOADING_TO_GARDEN, robot, state)
                instanceof SideSwitchShoot.PartnerPreloads);
    }

    @Test
    public void toStringNamesCurrentIntakeIntended() {
        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner west = new SideSwitchShoot.WestFlower(
                robot, state, Position.LOADING_SHOOT);
        west.preparePaths(Constants.ShootPoses.loading);
        assertEquals("From Shoot Garden Pose to Intake West Flower to Loading (side-switch)",
                west.toString());
        state.setPosition(Position.LOADING_SHOOT);
        PathPlanner north = new SideSwitchShoot.NorthFlower(robot, state);
        north.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake North Flower (side-switch)",
                north.toString());
        assertEquals("Shoot Preloads at Garden (side-switch)",
                new SideSwitchShoot.ShootPreloads(robot, state).toString());
    }

    /** The four matrix intakes as fixed-intended factories. */
    private List<Function<Position, PathPlanner>> runtimeFactories() {
        return Arrays.asList(
                intended -> new SideSwitchShoot.WestFlower(robot, state, intended),
                intended -> new SideSwitchShoot.NorthFlower(robot, state, intended),
                intended -> new SideSwitchShoot.Garden(robot, state, intended),
                intended -> new SideSwitchShoot.PartnerPreloads(robot, state, intended));
    }

    /** The four matrix intakes as inferred factories. */
    private List<java.util.function.Supplier<PathPlanner>> inferredRuntimeFactories() {
        return Arrays.asList(
                () -> new SideSwitchShoot.WestFlower(robot, state),
                () -> new SideSwitchShoot.NorthFlower(robot, state),
                () -> new SideSwitchShoot.Garden(robot, state),
                () -> new SideSwitchShoot.PartnerPreloads(robot, state));
    }

    private static com.rmsftc.utils.math.Pose shootPose(Position side) {
        return side == Position.GARDEN_SHOOT
                ? Constants.ShootPoses.garden
                : Constants.ShootPoses.loading;
    }

    private static Position otherSide(Position side) {
        return side == Position.GARDEN_SHOOT
                ? Position.LOADING_SHOOT
                : Position.GARDEN_SHOOT;
    }

    @Test
    public void runtimeMatrixAllCurrentIntendedPairs() {
        int count = 0;
        for (Function<Position, PathPlanner> factory : runtimeFactories()) {
            for (Position current : SHOOT_SIDES) {
                for (Position intended : SHOOT_SIDES) {
                    state.setPosition(current);
                    PathPlanner leg = factory.apply(intended);
                    assertEquals(Position.ANY, leg.from());
                    assertEquals(intended, leg.to());
                    assertSame(shootPose(intended), leg.getEndPose());
                    // The declared-chain start pose is deliberately
                    // the wrong side: a runtime leg derives its
                    // start pose from the state at leg start.
                    leg.preparePaths(shootPose(otherSide(current)));
                    count++;
                }
            }
        }
        assertEquals(16, count);
    }

    @Test
    public void selectedPlannerNamesOnlyLegsThatSelectedADelegate() {
        java.util.Set<String> selected = new java.util.HashSet<>();
        for (Function<Position, PathPlanner> factory : runtimeFactories()) {
            for (Position current : SHOOT_SIDES) {
                for (Position intended : SHOOT_SIDES) {
                    state.setPosition(current);
                    PathPlanner leg = factory.apply(intended);
                    assertNull("No planner before leg start",
                            SideSwitchShoot.selectedPlanner(leg));
                    leg.preparePaths(shootPose(current));
                    selected.add(SideSwitchShoot.selectedPlanner(leg));
                }
            }
        }
        assertEquals(new java.util.HashSet<>(SideSwitchShoot.allPlanners()), selected);

        state.setPosition(Position.GARDEN_START);
        PathPlanner unsupported = new SideSwitchShoot.Garden(robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> unsupported.preparePaths(Constants.ShootPoses.garden));
        assertNull("A leg that failed to select never counts",
                SideSwitchShoot.selectedPlanner(unsupported));
        assertNull("Preloads are not an intake planner",
                SideSwitchShoot.selectedPlanner(new SideSwitchShoot.ShootPreloads(robot, state)));
    }

    @Test
    public void runtimeInferredMatrixAllSides() {
        int count = 0;
        for (java.util.function.Supplier<PathPlanner> factory
                : inferredRuntimeFactories()) {
            for (Position side : SHOOT_SIDES) {
                state.setPosition(side);
                PathPlanner leg = factory.get();
                assertEquals(Position.ANY, leg.from());
                assertEquals(Position.ANY, leg.to());
                assertSame(shootPose(side), leg.getEndPose());
                leg.preparePaths(shootPose(otherSide(side)));
                count++;
            }
        }
        assertEquals(8, count);
    }

    @Test
    public void runtimeDecisionIsDeferredToLegStart() {
        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner leg = new SideSwitchShoot.WestFlower(
                robot, state, Position.LOADING_SHOOT);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.LOADING_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.loading, leg.getEndPose());
        // Safe before the leg starts: no delegate chosen yet.
        assertEquals("SideSwitchShoot.WestFlower"
                + " (current side decided at leg start)", leg.toString());

        // Flip after construction, before start (as a preceding
        // side switch would): the runtime value wins over the
        // declared-chain start pose.
        state.setPosition(Position.LOADING_SHOOT);
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake West Flower (side-switch)",
                leg.toString());
    }

    @Test
    public void reusedRuntimeLegReselectsTheCurrentSideOnEveryRun() {
        for (java.util.function.Supplier<PathPlanner> factory : inferredRuntimeFactories()) {
            state.setPosition(Position.GARDEN_SHOOT);
            PathPlanner leg = factory.get();
            leg.preparePaths(Constants.ShootPoses.garden);
            assertTrue(leg.toString(), leg.toString().startsWith("From Shoot Garden"));
            state.setPosition(Position.LOADING_SHOOT);
            leg.preparePaths(Constants.ShootPoses.garden);
            assertTrue(leg.toString(), leg.toString().startsWith("From Shoot Loading"));
        }
    }

    @Test
    public void runtimeInferredEndPoseFollowsStateAtCallTime() {
        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner leg = new SideSwitchShoot.NorthFlower(robot, state);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.ANY, leg.to());
        assertSame(Constants.ShootPoses.garden, leg.getEndPose());

        state.setPosition(Position.LOADING_SHOOT);
        assertSame(Constants.ShootPoses.loading, leg.getEndPose());
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake North Flower (side-switch)",
                leg.toString());
        assertEquals(Position.ANY, leg.to());
    }

    @Test
    public void runtimeBadIntendedSideThrowsAtConstruction() {
        assertUnsupported(() -> new SideSwitchShoot.Garden(
                robot, state, Position.ANY));
        assertUnsupported(() -> new SideSwitchShoot.Garden(
                robot, state, Position.GARDEN_START));
        assertUnsupported(() -> new SideSwitchShoot.WestFlower(
                robot, state, null));
        try {
            new SideSwitchShoot.Garden(robot, null);
            fail("Expected NullPointerException for null state");
        } catch (NullPointerException expected) {
            // Expected: the state is required.
        }
        try {
            new SideSwitchShoot.Garden(robot, null, Position.GARDEN_SHOOT);
            fail("Expected NullPointerException for null state");
        } catch (NullPointerException expected) {
            // Expected: the state is required.
        }
    }

    @Test
    public void runtimeBadCurrentSideThrowsAtLegStart() {
        // Construction succeeds; the pair is only known at leg start.
        state.setPosition(Position.GARDEN_START);
        PathPlanner startSide = new SideSwitchShoot.Garden(
                robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> startSide.preparePaths(Constants.ShootPoses.garden));
        // toString stays safe after the failed selection, for
        // PathPlanner.start()'s failure telemetry.
        assertEquals("SideSwitchShoot.Garden"
                + " (current side decided at leg start)", startSide.toString());

        state.setPosition(Position.ANY);
        PathPlanner anySide = new SideSwitchShoot.WestFlower(robot, state);
        assertUnsupported(() -> anySide.preparePaths(Constants.ShootPoses.garden));

        state.setPosition(null);
        PathPlanner nullSide = new SideSwitchShoot.NorthFlower(
                robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> nullSide.preparePaths(Constants.ShootPoses.garden));
    }

    @Test
    public void legStartAtOtherShootPoseCorrectsStrandedStateAndRebuildsDelegate() {
        // Finding 1: state stranded at GARDEN_SHOOT while the
        // robot is physically at the loading shoot pose. The
        // partner leg must build the loading-side delegate, not
        // the garden-side path that "completed" in 20 ms from
        // the wrong side.
        state.setPosition(Position.GARDEN_SHOOT);
        when(robot.getPose()).thenReturn(Constants.ShootPoses.loading);
        PathPlanner leg = new SideSwitchShoot.PartnerPreloads(
                robot, state, Position.GARDEN_SHOOT);
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals(Position.LOADING_SHOOT, state.position());
        assertEquals("From Shoot Loading Pose to Intake Partner Preloads to Garden"
                + " (side-switch)", leg.toString());
        verify(robot).latchLegPathFailure(contains("state corrected"));
    }

    @Test
    public void legStartFarFromBothShootPosesRebuildsFromMeasuredPose() {
        state.setPosition(Position.GARDEN_SHOOT);
        com.rmsftc.utils.math.Pose actual =
                new com.rmsftc.utils.math.Pose(20, 70.75, Math.PI);
        when(robot.getPose()).thenReturn(actual);
        PathPlanner leg = new SideSwitchShoot.PartnerPreloads(
                robot, state, Position.GARDEN_SHOOT);
        leg.preparePaths(Constants.ShootPoses.garden);
        // Tracked side stands, but the reason is latched and the
        // delegate geometry was built from the measured pose.
        assertEquals(Position.GARDEN_SHOOT, state.position());
        verify(robot).latchLegPathFailure(contains("rebuilt from the measured pose"));
    }

    @Test
    public void legStartAfterControlPathAbortSkipsSoAutoParks() {
        state.setPosition(Position.LOADING_SHOOT);
        state.abortControlPath("Batch attempted without verified arrival");
        when(robot.getPose()).thenReturn(Constants.ShootPoses.loading);
        PathPlanner leg = new SideSwitchShoot.PartnerPreloads(
                robot, state, Position.GARDEN_SHOOT);
        try {
            leg.preparePaths(Constants.ShootPoses.loading);
            fail("Expected IllegalStateException for aborted control path");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage().contains("auto parks"));
        }
    }

    @Test
    public void loadingToGardenSelectionBuildsPartnerLeg() {
        // The tree's loading-to-garden step is the partner sweep now
        // that the no-show wall intake is deleted.
        state.setPosition(Position.LOADING_SHOOT);
        PathPlanner leg = SideSwitchShoot.create(
                TreeState.LegId.LOADING_TO_GARDEN, robot, state);
        assertTrue(leg instanceof SideSwitchShoot.PartnerPreloads);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.GARDEN_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.garden, leg.getEndPose());
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake Partner Preloads to Garden"
                + " (side-switch)", leg.toString());
    }

}
