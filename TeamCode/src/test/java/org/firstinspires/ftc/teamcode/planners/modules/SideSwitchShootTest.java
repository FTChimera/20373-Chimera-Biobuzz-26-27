package org.firstinspires.ftc.teamcode.planners.modules;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;
import static org.mockito.Mockito.mock;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;
import java.util.function.BiFunction;
import java.util.function.Function;

/**
 * The planner matrix: {FromShootGardenPose, FromShootLoadingPose,
 * SideSwitchShoot} x {west flower, north flower, garden, partner
 * preload} x {garden shoot, loading shoot} = 24 planners. The plain
 * hosts fix the start side (8 legs each); SideSwitchShoot parameterizes
 * the current side, so its 8 planners cover all 16 (current, intended)
 * pairs. Supported pairs construct with matching
 * from()/to()/getEndPose(); unsupported pairs throw in the constructor
 * so a bad plan fails at build time. The two-side form infers the
 * intended side as the current side. Loading preloads are outside the
 * matrix: loading-to-garden only. The TreeState runtime forms defer
 * the current-side decision to leg start ({@code buildPaths()}):
 * {@code from()} is ANY, the fixed-intended factory form still
 * reports its intended side, and the inferred constructor form
 * reports ANY with an end pose evaluated from the state at call
 * time. Explicit intended sides are validated at construction;
 * runtime current sides and pairs are validated at leg start.
 */
public class SideSwitchShootTest {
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

    /** The four matrix intakes as SideSwitchShoot leg factories. */
    private List<BiFunction<Position, Position, PathPlanner>> sideSwitchFactories() {
        return Arrays.asList(
                (current, intended) -> new SideSwitchShoot.WestFlower(robot, state, current, intended),
                (current, intended) -> new SideSwitchShoot.NorthFlower(robot, state, current, intended),
                (current, intended) -> new SideSwitchShoot.Garden(robot, state, current, intended),
                (current, intended) -> new SideSwitchShoot.PartnerPreloads(robot, state, current, intended));
    }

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

    @Test
    public void sideSwitchMatrixAllCurrentIntendedPairs() {
        int count = 0;
        for (BiFunction<Position, Position, PathPlanner> factory : sideSwitchFactories()) {
            for (Position current : SHOOT_SIDES) {
                for (Position intended : SHOOT_SIDES) {
                    assertLeg(factory.apply(current, intended), current, intended);
                    count++;
                }
            }
        }
        assertEquals(16, count);
    }

    @Test
    public void loadingPreloadsOutsideMatrix() {
        assertLeg(new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
    }

    @Test
    public void secondaryConstructorInfersIntendedSide() {
        for (Position side : SHOOT_SIDES) {
            assertLeg(new SideSwitchShoot.WestFlower(robot, state, side), side, side);
            assertLeg(new SideSwitchShoot.NorthFlower(robot, state, side), side, side);
            assertLeg(new SideSwitchShoot.Garden(robot, state, side), side, side);
            assertLeg(new SideSwitchShoot.PartnerPreloads(robot, state, side), side, side);
        }
    }

    @Test
    public void unsupportedPairsThrow() {
        // Loading preloads: every pair except loading-to-garden.
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.LOADING_SHOOT, Position.LOADING_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT));
        // The inferred-side form throws too: neither round trip exists.
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.LOADING_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.GARDEN_SHOOT));
        // Non-shoot positions are not valid current or intended sides
        // for any matrix intake.
        for (BiFunction<Position, Position, PathPlanner> factory : sideSwitchFactories()) {
            assertUnsupported(() -> factory.apply(Position.GARDEN_START, Position.GARDEN_SHOOT));
            assertUnsupported(() -> factory.apply(Position.GARDEN_SHOOT, Position.ANY));
        }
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
            PathPlanner leg = SideSwitchShoot.create(legId, robot, state);
            assertEquals(legId.from(), leg.from());
            assertEquals(legId.to(), leg.to());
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
                instanceof SideSwitchShoot.LoadingPreloads);
    }

    @Test
    public void toStringNamesCurrentIntakeIntended() {
        assertEquals("From Shoot Garden Pose to Intake West Flower to Loading (side-switch)",
                new SideSwitchShoot.WestFlower(robot, state,
                        Position.GARDEN_SHOOT, Position.LOADING_SHOOT).toString());
        assertEquals("From Shoot Loading Pose to Intake North Flower (side-switch)",
                new SideSwitchShoot.NorthFlower(robot, state,
                        Position.LOADING_SHOOT).toString());
        assertEquals("Shoot Preloads at Garden (side-switch)",
                new SideSwitchShoot.ShootPreloads(robot, state).toString());
    }

    /** The four matrix intakes as fixed-intended runtime factories. */
    private List<Function<Position, PathPlanner>> runtimeFactories() {
        return Arrays.asList(
                intended -> SideSwitchShoot.WestFlower.runtime(robot, state, intended),
                intended -> SideSwitchShoot.NorthFlower.runtime(robot, state, intended),
                intended -> SideSwitchShoot.Garden.runtime(robot, state, intended),
                intended -> SideSwitchShoot.PartnerPreloads.runtime(robot, state, intended));
    }

    /** The four matrix intakes as inferred runtime factories. */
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
        PathPlanner leg = SideSwitchShoot.WestFlower.runtime(
                robot, state, Position.LOADING_SHOOT);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.LOADING_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.loading, leg.getEndPose());
        // Safe before the leg starts: no delegate chosen yet.
        assertEquals("SideSwitchShoot.WestFlower"
                + " (current side decided at leg start)", leg.toString());

        // Flip after construction, before start (as a preceding
        // side switch would): the runtime value wins over both the
        // construction-time value and the declared-chain start pose.
        state.setPosition(Position.LOADING_SHOOT);
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake West Flower (side-switch)",
                leg.toString());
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
        assertUnsupported(() -> SideSwitchShoot.Garden.runtime(
                robot, state, Position.ANY));
        assertUnsupported(() -> SideSwitchShoot.Garden.runtime(
                robot, state, Position.GARDEN_START));
        assertUnsupported(() -> SideSwitchShoot.WestFlower.runtime(
                robot, state, null));
        // Loading preloads: intended is known at construction, so
        // anything but garden fails fast there.
        assertUnsupported(() -> SideSwitchShoot.LoadingPreloads.runtime(
                robot, state, Position.LOADING_SHOOT));
        assertUnsupported(() -> SideSwitchShoot.LoadingPreloads.runtime(
                robot, state, Position.ANY));
        try {
            new SideSwitchShoot.Garden(robot, null);
            fail("Expected NullPointerException for null state");
        } catch (NullPointerException expected) {
            // Expected: the state is required.
        }
        try {
            SideSwitchShoot.Garden.runtime(robot, null, Position.GARDEN_SHOOT);
            fail("Expected NullPointerException for null state");
        } catch (NullPointerException expected) {
            // Expected: the state is required.
        }
    }

    @Test
    public void runtimeBadCurrentSideThrowsAtLegStart() {
        // Construction succeeds; the pair is only known at leg start.
        state.setPosition(Position.GARDEN_START);
        PathPlanner startSide = SideSwitchShoot.Garden.runtime(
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
        PathPlanner nullSide = SideSwitchShoot.NorthFlower.runtime(
                robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> nullSide.preparePaths(Constants.ShootPoses.garden));
    }

    @Test
    public void runtimeLoadingPreloadsValidation() {
        // The one supported pair, decided at leg start.
        state.setPosition(Position.LOADING_SHOOT);
        PathPlanner leg = SideSwitchShoot.LoadingPreloads.runtime(
                robot, state, Position.GARDEN_SHOOT);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.GARDEN_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.garden, leg.getEndPose());
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake Loading Preloads to Garden"
                + " (side-switch)", leg.toString());

        // Runtime current on the garden side has no leg.
        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner wrongSide = SideSwitchShoot.LoadingPreloads.runtime(
                robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> wrongSide.preparePaths(Constants.ShootPoses.garden));

        // The inferred form has no supported pair on either side.
        for (Position current : SHOOT_SIDES) {
            state.setPosition(current);
            PathPlanner inferred = new SideSwitchShoot.LoadingPreloads(robot, state);
            assertUnsupported(() -> inferred.preparePaths(shootPose(current)));
        }
    }
}
