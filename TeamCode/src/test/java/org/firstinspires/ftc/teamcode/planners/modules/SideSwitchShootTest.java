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
 * matrix: loading-to-garden only.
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
}
