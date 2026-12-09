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

/**
 * SideSwitchShoot legs are parameterized by (currentSide, intendedSide)
 * and pick their geometry delegate from that pair. Supported pairs
 * construct with matching from()/to()/getEndPose(); unsupported pairs
 * throw in the constructor so a bad plan fails at build time. The
 * two-side form infers the intended side as the current side.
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
    }

    @Test
    public void gardenSupportedPairs() {
        assertLeg(new SideSwitchShoot.Garden(robot, state,
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new SideSwitchShoot.Garden(robot, state,
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT),
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT);
    }

    @Test
    public void westFlowerSupportedPairs() {
        assertLeg(new SideSwitchShoot.WestFlower(robot, state,
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new SideSwitchShoot.WestFlower(robot, state,
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT),
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new SideSwitchShoot.WestFlower(robot, state,
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
    }

    @Test
    public void northFlowerSupportedPairs() {
        assertLeg(new SideSwitchShoot.NorthFlower(robot, state,
                Position.LOADING_SHOOT, Position.LOADING_SHOOT),
                Position.LOADING_SHOOT, Position.LOADING_SHOOT);
        assertLeg(new SideSwitchShoot.NorthFlower(robot, state,
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new SideSwitchShoot.NorthFlower(robot, state,
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT),
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT);
    }

    @Test
    public void loadingPreloadSupportedPairs() {
        assertLeg(new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new SideSwitchShoot.PartnerPreloads(robot, state,
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
    }

    @Test
    public void secondaryConstructorInfersIntendedSide() {
        assertLeg(new SideSwitchShoot.Garden(robot, state, Position.GARDEN_SHOOT),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new SideSwitchShoot.WestFlower(robot, state, Position.GARDEN_SHOOT),
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertLeg(new SideSwitchShoot.NorthFlower(robot, state, Position.LOADING_SHOOT),
                Position.LOADING_SHOOT, Position.LOADING_SHOOT);
    }

    @Test
    public void unsupportedPairsThrow() {
        assertUnsupported(() -> new SideSwitchShoot.Garden(robot, state,
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.Garden(robot, state,
                Position.LOADING_SHOOT, Position.LOADING_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.WestFlower(robot, state,
                Position.LOADING_SHOOT, Position.LOADING_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.NorthFlower(robot, state,
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.LOADING_SHOOT, Position.LOADING_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT));
        assertUnsupported(() -> new SideSwitchShoot.PartnerPreloads(robot, state,
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT));
        // Non-shoot positions are not valid current sides either.
        assertUnsupported(() -> new SideSwitchShoot.WestFlower(robot, state,
                Position.GARDEN_START, Position.GARDEN_SHOOT));
        // The inferred-side form throws too when the round trip has no leg.
        assertUnsupported(() -> new SideSwitchShoot.LoadingPreloads(robot, state,
                Position.LOADING_SHOOT));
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
