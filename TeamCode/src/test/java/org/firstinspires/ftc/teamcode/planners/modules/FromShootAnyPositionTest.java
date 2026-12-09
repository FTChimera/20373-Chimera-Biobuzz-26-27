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
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BiFunction;
import java.util.function.Function;
import java.util.function.Supplier;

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
 * side. The supplier forms defer the current-side decision to leg
 * start ({@code buildPaths()}): {@code from()} is ANY, the primary
 * form still reports its fixed intended side, and the inferred form
 * reports ANY with an end pose evaluated from the supplier at call
 * time. Explicit intended sides are validated in the constructor;
 * runtime current sides and pairs are validated at leg start. The
 * TreeState forms are the supplier forms sourced from
 * {@code state.position()} plus write-back: on natural finish (not
 * interrupt) they record the intended side and intake area in the
 * state, so chained runtime legs decide from the side the previous
 * leg ended on.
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

    /** The four matrix intakes as supplier-form leg factories. */
    private List<BiFunction<Supplier<Position>, Position, PathPlanner>> supplierFactories() {
        return Arrays.asList(
                (current, intended) -> new FromShootAnyPosition.Garden(robot, current, intended),
                (current, intended) -> new FromShootAnyPosition.WestFlower(robot, current, intended),
                (current, intended) -> new FromShootAnyPosition.NorthFlower(robot, current, intended),
                (current, intended) -> new FromShootAnyPosition.PartnerPreloads(robot, current, intended));
    }

    /** The four matrix intakes as inferred supplier-form factories. */
    private List<Function<Supplier<Position>, PathPlanner>> inferredSupplierFactories() {
        return Arrays.asList(
                current -> new FromShootAnyPosition.Garden(robot, current),
                current -> new FromShootAnyPosition.WestFlower(robot, current),
                current -> new FromShootAnyPosition.NorthFlower(robot, current),
                current -> new FromShootAnyPosition.PartnerPreloads(robot, current));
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

    @Test
    public void supplierMatrixAllCurrentIntendedPairs() {
        int count = 0;
        for (BiFunction<Supplier<Position>, Position, PathPlanner> factory
                : supplierFactories()) {
            for (Position current : SHOOT_SIDES) {
                for (Position intended : SHOOT_SIDES) {
                    AtomicReference<Position> side = new AtomicReference<>(current);
                    PathPlanner leg = factory.apply(side::get, intended);
                    assertEquals(Position.ANY, leg.from());
                    assertEquals(intended, leg.to());
                    assertSame(shootPose(intended), leg.getEndPose());
                    // The declared-chain start pose is deliberately
                    // the wrong side: a supplier leg derives its
                    // start pose from the runtime current side.
                    leg.preparePaths(shootPose(otherSide(current)));
                    count++;
                }
            }
        }
        assertEquals(16, count);
    }

    @Test
    public void supplierInferredMatrixAllSides() {
        int count = 0;
        for (Function<Supplier<Position>, PathPlanner> factory
                : inferredSupplierFactories()) {
            for (Position side : SHOOT_SIDES) {
                AtomicReference<Position> current = new AtomicReference<>(side);
                PathPlanner leg = factory.apply(current::get);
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
    public void supplierDecisionIsDeferredToLegStart() {
        AtomicReference<Position> side =
                new AtomicReference<>(Position.GARDEN_SHOOT);
        PathPlanner leg = new FromShootAnyPosition.WestFlower(
                robot, side::get, Position.LOADING_SHOOT);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.LOADING_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.loading, leg.getEndPose());
        // Safe before the leg starts: no delegate chosen yet.
        assertEquals("FromShootAnyPosition.WestFlower"
                + " (current side decided at leg start)", leg.toString());

        // Flip after construction, before start: the runtime value
        // wins over both the construction-time value and the
        // declared-chain start pose handed to preparePaths.
        side.set(Position.LOADING_SHOOT);
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake West Flower to Loading",
                leg.toString());
    }

    @Test
    public void supplierInferredEndPoseFollowsSupplierAtCallTime() {
        AtomicReference<Position> side =
                new AtomicReference<>(Position.GARDEN_SHOOT);
        PathPlanner leg = new FromShootAnyPosition.NorthFlower(robot, side::get);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.ANY, leg.to());
        assertSame(Constants.ShootPoses.garden, leg.getEndPose());

        side.set(Position.LOADING_SHOOT);
        assertSame(Constants.ShootPoses.loading, leg.getEndPose());
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake North Flower",
                leg.toString());
        assertEquals(Position.ANY, leg.to());
    }

    @Test
    public void supplierIsNotReadAtConstruction() {
        AtomicInteger calls = new AtomicInteger();
        Supplier<Position> supplier = () -> {
            calls.incrementAndGet();
            return Position.GARDEN_SHOOT;
        };
        PathPlanner primary = new FromShootAnyPosition.Garden(
                robot, supplier, Position.LOADING_SHOOT);
        assertEquals(0, calls.get());
        assertEquals(Position.ANY, primary.from());
        assertEquals(Position.LOADING_SHOOT, primary.to());
        assertSame(Constants.ShootPoses.loading, primary.getEndPose());
        assertEquals(0, calls.get());
        primary.preparePaths(Constants.ShootPoses.loading);
        assertEquals(1, calls.get());

        calls.set(0);
        PathPlanner inferred = new FromShootAnyPosition.Garden(robot, supplier);
        assertEquals(0, calls.get());
        assertEquals(Position.ANY, inferred.from());
        assertEquals(Position.ANY, inferred.to());
        assertEquals(0, calls.get());
        // Only the inferred end pose reads the supplier early.
        assertSame(Constants.ShootPoses.garden, inferred.getEndPose());
        assertEquals(1, calls.get());
    }

    @Test
    public void supplierBadIntendedSideThrowsInConstructor() {
        assertUnsupported(() -> new FromShootAnyPosition.Garden(robot,
                () -> Position.GARDEN_SHOOT, Position.ANY));
        assertUnsupported(() -> new FromShootAnyPosition.Garden(robot,
                () -> Position.GARDEN_SHOOT, Position.GARDEN_START));
        assertUnsupported(() -> new FromShootAnyPosition.WestFlower(robot,
                () -> Position.GARDEN_SHOOT, null));
        // Loading preloads: intended is known at construction, so
        // anything but garden fails fast there.
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(robot,
                () -> Position.LOADING_SHOOT, Position.LOADING_SHOOT));
        assertUnsupported(() -> new FromShootAnyPosition.LoadingPreloads(robot,
                () -> Position.LOADING_SHOOT, Position.ANY));
        try {
            new FromShootAnyPosition.Garden(
                    robot, (Supplier<Position>) null, Position.GARDEN_SHOOT);
            fail("Expected NullPointerException for null supplier");
        } catch (NullPointerException expected) {
            // Expected: the supplier is required.
        }
    }

    @Test
    public void supplierBadRuntimeSideThrowsAtLegStart() {
        // Construction succeeds; the pair is only known at leg start.
        PathPlanner startSide = new FromShootAnyPosition.Garden(robot,
                () -> Position.GARDEN_START, Position.GARDEN_SHOOT);
        assertUnsupported(() -> startSide.preparePaths(Constants.ShootPoses.garden));
        // toString stays safe after the failed selection, for
        // PathPlanner.start()'s failure telemetry.
        assertEquals("FromShootAnyPosition.Garden"
                + " (current side decided at leg start)", startSide.toString());

        PathPlanner anySide = new FromShootAnyPosition.WestFlower(robot,
                () -> Position.ANY, Position.LOADING_SHOOT);
        assertUnsupported(() -> anySide.preparePaths(Constants.ShootPoses.garden));

        PathPlanner nullSide = new FromShootAnyPosition.NorthFlower(robot,
                () -> null, Position.GARDEN_SHOOT);
        assertUnsupported(() -> nullSide.preparePaths(Constants.ShootPoses.garden));
    }

    @Test
    public void supplierLoadingPreloadsRuntimeValidation() {
        // The one supported pair, decided at leg start.
        AtomicReference<Position> side =
                new AtomicReference<>(Position.LOADING_SHOOT);
        PathPlanner leg = new FromShootAnyPosition.LoadingPreloads(
                robot, side::get, Position.GARDEN_SHOOT);
        assertEquals(Position.ANY, leg.from());
        assertEquals(Position.GARDEN_SHOOT, leg.to());
        assertSame(Constants.ShootPoses.garden, leg.getEndPose());
        leg.preparePaths(Constants.ShootPoses.garden);
        assertEquals("From Shoot Loading Pose to Intake Loading Preloads to Garden",
                leg.toString());

        // Runtime current on the garden side has no leg.
        PathPlanner wrongSide = new FromShootAnyPosition.LoadingPreloads(robot,
                () -> Position.GARDEN_SHOOT, Position.GARDEN_SHOOT);
        assertUnsupported(() -> wrongSide.preparePaths(Constants.ShootPoses.garden));

        // The inferred form has no supported pair on either side.
        for (Position current : SHOOT_SIDES) {
            AtomicReference<Position> inferredSide = new AtomicReference<>(current);
            PathPlanner inferred = new FromShootAnyPosition.LoadingPreloads(
                    robot, inferredSide::get);
            assertUnsupported(() -> inferred.preparePaths(shootPose(current)));
        }
    }

    /** The four matrix intakes as TreeState-form leg factories. */
    private List<Function<Position, PathPlanner>> treeStateFactories() {
        return Arrays.asList(
                intended -> new FromShootAnyPosition.Garden(robot, state, intended),
                intended -> new FromShootAnyPosition.WestFlower(robot, state, intended),
                intended -> new FromShootAnyPosition.NorthFlower(robot, state, intended),
                intended -> new FromShootAnyPosition.PartnerPreloads(robot, state, intended));
    }

    /** The four matrix intakes as inferred TreeState-form factories. */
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
