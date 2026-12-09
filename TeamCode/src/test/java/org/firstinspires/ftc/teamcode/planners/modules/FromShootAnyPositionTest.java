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
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;
import java.util.function.BiFunction;

/**
 * FromShootAnyPosition is the plain-leg counterpart of
 * SideSwitchShoot: one leg class per intake, parameterized by the
 * current and intended shoot sides, delegating to the matching
 * FromShootGardenPose/FromShootLoadingPose leg. The four matrix
 * intakes cover all 16 (current, intended) pairs; loading preloads
 * are outside the matrix (loading-to-garden only). Supported pairs
 * construct with matching from()/to()/getEndPose() and build their
 * delegate geometry from the declared start side; unsupported pairs
 * throw in the constructor so a bad plan fails at build time. The
 * shorter constructor form infers the intended side as the current
 * side.
 */
public class FromShootAnyPositionTest {
    private Robot robot;

    @Before
    public void setUp() {
        robot = mock(Robot.class);
        robot.follower = mock(Follower.class);
        robot.intake = mock(Intake.class);
        robot.transfer = mock(Transfer.class);
        robot.shooter = mock(Shooter.class);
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

    /** The four matrix intakes as FromShootAnyPosition leg factories. */
    private List<BiFunction<Position, Position, PathPlanner>> factories() {
        return Arrays.asList(
                (current, intended) -> new FromShootAnyPosition.Garden(robot, current, intended),
                (current, intended) -> new FromShootAnyPosition.WestFlower(robot, current, intended),
                (current, intended) -> new FromShootAnyPosition.NorthFlower(robot, current, intended),
                (current, intended) -> new FromShootAnyPosition.PartnerPreloads(robot, current, intended));
    }

    @Test
    public void matrixAllCurrentIntendedPairs() {
        int count = 0;
        for (BiFunction<Position, Position, PathPlanner> factory : factories()) {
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
        assertLeg(new FromShootAnyPosition.LoadingPreloads(robot,
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT),
                Position.LOADING_SHOOT, Position.GARDEN_SHOOT);
    }

    @Test
    public void secondaryConstructorInfersIntendedSide() {
        for (Position side : SHOOT_SIDES) {
            assertLeg(new FromShootAnyPosition.Garden(robot, side), side, side);
            assertLeg(new FromShootAnyPosition.WestFlower(robot, side), side, side);
            assertLeg(new FromShootAnyPosition.NorthFlower(robot, side), side, side);
            assertLeg(new FromShootAnyPosition.PartnerPreloads(robot, side), side, side);
        }
    }

    @Test
    public void unsupportedPairsThrow() {
        // Loading preloads: every pair except loading-to-garden.
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(robot,
                Position.LOADING_SHOOT, Position.LOADING_SHOOT));
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(robot,
                Position.GARDEN_SHOOT, Position.GARDEN_SHOOT));
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(robot,
                Position.GARDEN_SHOOT, Position.LOADING_SHOOT));
        // The inferred-side form throws too: neither round trip exists.
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(robot,
                Position.LOADING_SHOOT));
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(robot,
                Position.GARDEN_SHOOT));
        // Non-shoot positions are not valid current or intended sides
        // for any matrix intake.
        for (BiFunction<Position, Position, PathPlanner> factory : factories()) {
            assertUnsupported(() -> factory.apply(Position.GARDEN_START, Position.GARDEN_SHOOT));
            assertUnsupported(() -> factory.apply(Position.GARDEN_SHOOT, Position.ANY));
        }
    }

    private void assertUnsupported(Runnable construction) {
        try {
            construction.run();
            fail("Expected IllegalArgumentException for unsupported pair");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("FromShootAnyPosition"));
        }
    }

    @Test
    public void toStringIsDelegatesName() {
        assertEquals("From Shoot Garden Pose to Intake West Flower to Loading",
                new FromShootAnyPosition.WestFlower(robot,
                        Position.GARDEN_SHOOT, Position.LOADING_SHOOT).toString());
        assertEquals("From Shoot Loading Pose to Intake North Flower",
                new FromShootAnyPosition.NorthFlower(robot,
                        Position.LOADING_SHOOT).toString());
        assertEquals("From Shoot Loading Pose to Intake Loading Preloads to Garden",
                new FromShootAnyPosition.LoadingPreloads(robot,
                        Position.LOADING_SHOOT, Position.GARDEN_SHOOT).toString());
    }
}
