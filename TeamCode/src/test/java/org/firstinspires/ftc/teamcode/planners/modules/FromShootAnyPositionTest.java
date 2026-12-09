package org.firstinspires.ftc.teamcode.planners.modules;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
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
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * FromShootAnyPosition is the plain-leg counterpart of
 * SideSwitchShoot: one leg class per intake, parameterized by the
 * intended shoot side, delegating to the matching
 * FromShootGardenPose/FromShootLoadingPose leg. The current side is
 * read from the tree state at leg start ({@code buildPaths()}), so
 * the four matrix intakes cover all 16 (current, intended) pairs;
 * loading preloads are outside the matrix (loading-to-garden only).
 * {@code from()} is ANY, since the current side is decided after
 * plan validation; the fixed-intended form reports its intended
 * side from to()/getEndPose(), and the inferred form reports ANY
 * with an end pose evaluated from the state at call time. Explicit
 * intended sides are validated in the constructor; runtime current
 * sides and pairs are validated at leg start. On natural finish
 * (not interrupt) a leg records its intended side and intake area
 * in the state, so chained runtime legs decide from the side the
 * previous leg ended on.
 */
public class FromShootAnyPositionTest {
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

    private static final Position[] SHOOT_SIDES = {
            Position.GARDEN_SHOOT, Position.LOADING_SHOOT
    };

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
        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner west = new FromShootAnyPosition.WestFlower(
                robot, state, Position.LOADING_SHOOT);
        west.preparePaths(Constants.ShootPoses.loading);
        assertEquals("From Shoot Garden Pose to Intake West Flower to Loading",
                west.toString());
        state.setPosition(Position.LOADING_SHOOT);
        PathPlanner north = new FromShootAnyPosition.NorthFlower(robot, state);
        north.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake North Flower",
                north.toString());
        PathPlanner loading = new FromShootAnyPosition.LoadingPreloads(
                robot, state, Position.GARDEN_SHOOT);
        loading.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake Loading Preloads to Garden",
                loading.toString());
    }

    /** The four matrix intakes as fixed-intended leg factories. */
    private List<Function<Position, PathPlanner>> treeStateFactories() {
        return Arrays.asList(
                intended -> new FromShootAnyPosition.Garden(robot, state, intended),
                intended -> new FromShootAnyPosition.WestFlower(robot, state, intended),
                intended -> new FromShootAnyPosition.NorthFlower(robot, state, intended),
                intended -> new FromShootAnyPosition.PartnerPreloads(robot, state, intended));
    }

    /** The four matrix intakes as inferred leg factories. */
    private List<Supplier<PathPlanner>> inferredTreeStateFactories() {
        return Arrays.asList(
                () -> new FromShootAnyPosition.Garden(robot, state),
                () -> new FromShootAnyPosition.WestFlower(robot, state),
                () -> new FromShootAnyPosition.NorthFlower(robot, state),
                () -> new FromShootAnyPosition.PartnerPreloads(robot, state));
    }

    @Test
    public void treeStateMatrixAllCurrentIntendedPairs() {
        int count = 0;
        for (Function<Position, PathPlanner> factory : treeStateFactories()) {
            for (Position current : SHOOT_SIDES) {
                for (Position intended : SHOOT_SIDES) {
                    state.setPosition(current);
                    PathPlanner leg = factory.apply(intended);
                    assertEquals(Position.ANY, leg.from());
                    assertEquals(intended, leg.to());
                    assertSame(shootPose(intended), leg.getEndPose());
                    // The declared-chain start pose is deliberately
                    // the wrong side: a TreeState leg derives its
                    // start pose from the state at leg start.
                    leg.preparePaths(shootPose(otherSide(current)));
                    // Selection alone writes nothing back; only a
                    // natural finish does.
                    assertEquals(current, state.position());
                    count++;
                }
            }
        }
        assertEquals(16, count);
    }

    @Test
    public void treeStateInferredMatrixAllSides() {
        int count = 0;
        for (Supplier<PathPlanner> factory : inferredTreeStateFactories()) {
            for (Position side : SHOOT_SIDES) {
                state.setPosition(side);
                PathPlanner leg = factory.get();
                assertEquals(Position.ANY, leg.from());
                assertEquals(Position.ANY, leg.to());
                assertSame(shootPose(side), leg.getEndPose());
                leg.preparePaths(shootPose(otherSide(side)));
                assertEquals(side, state.position());
                count++;
            }
        }
        assertEquals(8, count);
    }

    @Test
    public void treeStateDecisionIsDeferredToLegStart() {
        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner leg = new FromShootAnyPosition.WestFlower(
                robot, state, Position.LOADING_SHOOT);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.LOADING_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.loading, leg.getEndPose());
        assertEquals("FromShootAnyPosition.WestFlower"
                + " (current side decided at leg start)", leg.toString());

        // Flip after construction, before start (as a preceding
        // side switch would): the runtime value wins.
        state.setPosition(Position.LOADING_SHOOT);
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake West Flower to Loading",
                leg.toString());
        // Still no write-back: the leg has not run yet.
        assertEquals(Position.LOADING_SHOOT, state.position());
        assertTrue(state.intakesDone().isEmpty());
    }

    @Test
    public void treeStateInferredEndPoseFollowsStateAtCallTime() {
        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner leg = new FromShootAnyPosition.NorthFlower(robot, state);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.ANY, leg.to());
        assertSame(Constants.ShootPoses.garden, leg.getEndPose());

        state.setPosition(Position.LOADING_SHOOT);
        assertSame(Constants.ShootPoses.loading, leg.getEndPose());
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake North Flower",
                leg.toString());
        assertEquals(Position.ANY, leg.to());
    }

    @Test
    public void treeStateBadIntendedSideThrowsInConstructor() {
        assertUnsupported(() -> new FromShootAnyPosition.Garden(
                robot, state, Position.ANY));
        assertUnsupported(() -> new FromShootAnyPosition.Garden(
                robot, state, Position.GARDEN_START));
        assertUnsupported(() -> new FromShootAnyPosition.WestFlower(
                robot, state, null));
        // Loading preloads: intended is known at construction, so
        // anything but garden fails fast there.
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(
                robot, state, Position.LOADING_SHOOT));
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(
                robot, state, Position.ANY));
        try {
            new FromShootAnyPosition.Garden(robot, (TreeState) null, Position.GARDEN_SHOOT);
            fail("Expected NullPointerException for null state");
        } catch (NullPointerException expected) {
            // Expected: the state is required.
        }
        try {
            new FromShootAnyPosition.Garden(robot, (TreeState) null);
            fail("Expected NullPointerException for null state");
        } catch (NullPointerException expected) {
            // Expected: the state is required.
        }
    }

    @Test
    public void treeStateBadCurrentSideThrowsAtLegStart() {
        state.setPosition(Position.GARDEN_START);
        PathPlanner startSide = new FromShootAnyPosition.Garden(
                robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> startSide.preparePaths(Constants.ShootPoses.garden));
        assertEquals("FromShootAnyPosition.Garden"
                + " (current side decided at leg start)", startSide.toString());

        state.setPosition(Position.ANY);
        PathPlanner anySide = new FromShootAnyPosition.WestFlower(robot, state);
        assertUnsupported(() -> anySide.preparePaths(Constants.ShootPoses.garden));

        state.setPosition(null);
        PathPlanner nullSide = new FromShootAnyPosition.NorthFlower(
                robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> nullSide.preparePaths(Constants.ShootPoses.garden));
    }

    @Test
    public void treeStateLoadingPreloadsRuntimeValidation() {
        state.setPosition(Position.LOADING_SHOOT);
        PathPlanner leg = new FromShootAnyPosition.LoadingPreloads(
                robot, state, Position.GARDEN_SHOOT);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.GARDEN_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.garden, leg.getEndPose());
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake Loading Preloads to Garden",
                leg.toString());

        state.setPosition(Position.GARDEN_SHOOT);
        PathPlanner wrongSide = new FromShootAnyPosition.LoadingPreloads(
                robot, state, Position.GARDEN_SHOOT);
        assertUnsupported(() -> wrongSide.preparePaths(Constants.ShootPoses.garden));

        // The inferred form has no supported pair on either side.
        for (Position current : SHOOT_SIDES) {
            state.setPosition(current);
            PathPlanner inferred = new FromShootAnyPosition.LoadingPreloads(robot, state);
            assertUnsupported(() -> inferred.preparePaths(shootPose(current)));
        }
    }

    @Test
    public void treeStateLegCommandDoesNotWriteBackBeforeExecution() throws Exception {
        // The delegate command's construction reads robot.clock,
        // which is final and therefore null on the mock Robot.
        java.lang.reflect.Field clockField = Robot.class.getDeclaredField("clock");
        clockField.setAccessible(true);
        clockField.set(robot, mock(com.rmsftc.utils.Clock.class));
        state.setPosition(Position.LOADING_SHOOT);
        PathPlanner leg = new FromShootAnyPosition.WestFlower(
                robot, state, Position.GARDEN_SHOOT);
        leg.preparePaths(Constants.ShootPoses.garden);
        // Building the (write-back-wrapped) command writes nothing;
        // only running it to a natural finish does. The delegate
        // command itself needs a full robot rig to execute, so the
        // finish/interrupt semantics are exercised directly on the
        // wrapper below.
        assertNotNull(leg.prepareCommand());
        assertEquals(Position.LOADING_SHOOT, state.position());
        assertTrue(state.intakesDone().isEmpty());
    }

    @Test
    public void stateWriteBackOnNaturalFinish() {
        state.setPosition(Position.LOADING_SHOOT);
        AtomicBoolean delegateRan = new AtomicBoolean();
        com.rmsftc.cmdlib.cmd.Command command =
                FromShootAnyPosition.withStateWriteBack(
                        com.rmsftc.cmdlib.cmd.Commands.runOnce(
                                () -> delegateRan.set(true)),
                        state, Position.GARDEN_SHOOT,
                        TreeState.IntakeArea.WEST_FLOWER);
        assertFalse(command.execute().isRunning());
        assertTrue(delegateRan.get());
        assertEquals(Position.GARDEN_SHOOT, state.position());
        assertTrue(state.intakesDone().contains(TreeState.IntakeArea.WEST_FLOWER));
        // Cycles/prediction are not the plain leg's to update.
        assertEquals(0, state.attemptedBatches());
    }

    @Test
    public void stateWriteBackNotOnInterrupt() {
        state.setPosition(Position.LOADING_SHOOT);
        com.rmsftc.cmdlib.cmd.Command command =
                FromShootAnyPosition.withStateWriteBack(
                        com.rmsftc.cmdlib.cmd.Commands.waitUntil(() -> false),
                        state, Position.GARDEN_SHOOT,
                        TreeState.IntakeArea.WEST_FLOWER);
        assertTrue(command.execute().isRunning());
        command.invalidate();
        assertEquals(Position.LOADING_SHOOT, state.position());
        assertTrue(state.intakesDone().isEmpty());
    }
}
