package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import java.lang.reflect.Field;
import java.util.Map;

import static org.junit.Assert.*;

/**
 * Garden Solo Partner on tree legs. Regression for 2026-12-28: the
 * fixed plain-leg sequence assumed preloads tip the hive, so at
 * 1 pollen + 3 nectar (no tip) the garden leg's plain loading ending
 * waited the full 10 s + 2 s blind lineup facing the untipped hive,
 * flywheel spun up, transfer never running before park cancelled the
 * plan. Now every leg is a SideSwitchShoot leg: stub vision sees no
 * tag at loading, so the garden leg must side-switch to garden and
 * feed there, and the following north-flower/partner/west legs must
 * adapt their delegates to the side each leg actually ended on --
 * no leg may degrade to a no-op (the TwoTip stranded-state shape).
 *
 * <p>Runs on RobotMode.TEST (no match clock), like
 * PathPlannerTestSimSimulationTest, so the switch budget gate does
 * not blind-feed merely because the unit plant is slower than the
 * robot; the budget behavior itself is covered by the tree tests.
 */
public class GardenSoloAutoPartnerSimulationTest {
    private static final long STEP_NS = 20_000_000;
    private static final double STEP_SEC = STEP_NS / 1e9;
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    public static final class Example extends GardenSoloAutoPartner {
        private final RobotTestRig rig;
        public Example(RobotTestRig rig) { this.rig = rig; }
        @Override protected RobotMode robotMode() { return RobotMode.TEST; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    robotMode(), OpModeStorage.pose.get());
        }
    }

    @Test public void partnerSwitchesAtLoadingAndRunsEveryLeg() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.initialized.set(false);
        Shooter.useSotm.set(false);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            RecordingTelemetry telemetry = new RecordingTelemetry();
            Example mode = new Example(rig);
            OpModeRunner<Example> runner = new OpModeRunner<>(
                    mode, rig.hardwareMap, telemetry, simulation.clock,
                    STEP_NS, 6000).startAfterTicks(5).beforeTick(r -> rig.advance(STEP_SEC));
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);

            // No leg degraded: a stranded TreeState position makes
            // delegate selection throw and latches the leg failure.
            assertTrue("No leg path failure: " + rig.robot.legPathFailure(),
                    rig.robot.legPathFailure().isEmpty());

            TreeState state = (TreeState) readField(runner.opMode(), "state");
            // Tree preloads wrote the state (position left
            // GARDEN_START) and every leg's shoot recorded a batch:
            // preloads, garden, north flower, partner, west flower.
            assertNotEquals("State must be written by tree preloads",
                    Position.GARDEN_START, state.position());
            assertTrue("Every leg must record a batch, got "
                            + state.attemptedBatches(),
                    state.attemptedBatches() >= 5);
            assertTrue("Garden intake done",
                    state.intakesDone().contains(TreeState.IntakeArea.GARDEN));
            assertTrue("North flower intake done",
                    state.intakesDone().contains(TreeState.IntakeArea.NORTH_FLOWER));
            assertTrue("Partner preloads intake done",
                    state.intakesDone().contains(TreeState.IntakeArea.LOADING_PRELOADS));
            assertTrue("West flower intake done",
                    state.intakesDone().contains(TreeState.IntakeArea.WEST_FLOWER));
            assertFalse("Control path must not abort: " + state.controlPathFailure(),
                    state.controlPathAborted());

            // The switch itself at loading with no tag: SWITCH phase
            // while intended side is LOADING_SHOOT, then FEED from
            // GARDEN_SHOOT. A blind feed at loading records the batch
            // without either.
            boolean sawSwitchFromLoading = false;
            boolean sawGardenFeedAfterSwitch = false;
            for (RecordingTelemetry.Update update : telemetry.updates()) {
                Map<String, String> values = update.values();
                if ("SWITCH".equals(values.get("Tree shooting phase"))
                        && "LOADING_SHOOT".equals(values.get("Tree shooting side"))) {
                    sawSwitchFromLoading = true;
                }
                if (sawSwitchFromLoading
                        && "FEED".equals(values.get("Tree shooting phase"))
                        && "GARDEN_SHOOT".equals(values.get("Tree shooting side"))) {
                    sawGardenFeedAfterSwitch = true;
                }
            }
            assertTrue("No-tag at loading must side switch", sawSwitchFromLoading);
            assertTrue("Post-switch feed must be from the garden side",
                    sawGardenFeedAfterSwitch);
            assertTrue("Must end parked in the zone", rig.robot.inParkZone());
        }
    }

    /**
     * Match-clock variant: real 30 s AUTONOMOUS clock (no TEST
     * override) and stub vision that sees an alliance tag only
     * from the side the tip model expects for the next batch
     * ({@link TreeState#optimalShootPosition(int)}), which is
     * the side each Partner leg intends to shoot from. This is
     * the review's ideal-tag probe (e9d0485 finding 1): the
     * garden return early-ends ~5 in short of the loading pose,
     * a tag is seen there, and the old hold-actual settle left
     * the arrival unverified, aborted the control path, and
     * every later leg ran from the wrong side without shooting
     * (2 batches, unparked). With settle holding the intended
     * pose, the auto must keep shooting and park.
     */
    public static final class MatchExample extends GardenSoloAutoPartner {
        private final RobotTestRig rig;
        public MatchExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            Robot robot = rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    robotMode(), OpModeStorage.pose.get());
            robot.vision = new Vision.StubVision(rig.hardwareMap, AllianceColor.RED) {
                private boolean tagFromExpectedSide() {
                    Position expected = TreeState.optimalShootPosition(
                            state.attemptedBatches());
                    com.rmsftc.utils.math.Pose actual = rig.robot.getPose();
                    double expectedError = actual.distance(TreeState.poseFor(expected));
                    double otherError = actual.distance(TreeState.poseFor(
                            TreeState.otherShootPosition(expected)));
                    return expectedError <= 15.0 && expectedError < otherError;
                }
                @Override public boolean anyAllianceFiducialLatest() {
                    return tagFromExpectedSide();
                }
                @Override public boolean anyAllianceFiducial() {
                    return tagFromExpectedSide();
                }
                @Override public boolean anyAllianceFiducialAfter(long notBeforeNanos) {
                    return tagFromExpectedSide();
                }
            };
            return robot;
        }
    }

    @Test public void partnerOnMatchClockWithTagsFromExpectedSideShootsAndParks()
            throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.initialized.set(false);
        Shooter.useSotm.set(false);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            RecordingTelemetry telemetry = new RecordingTelemetry();
            MatchExample mode = new MatchExample(rig);
            OpModeRunner<MatchExample> runner = new OpModeRunner<>(
                    mode, rig.hardwareMap, telemetry, simulation.clock,
                    STEP_NS, 2200).startAfterTicks(5).beforeTick(r -> rig.advance(STEP_SEC));
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);

            TreeState state = (TreeState) readField(runner.opMode(), "state");
            assertFalse("Control path must not abort: " + state.controlPathFailure(),
                    state.controlPathAborted());
            assertTrue("No leg path failure: " + rig.robot.legPathFailure(),
                    rig.robot.legPathFailure().isEmpty());
            assertTrue("More than the review's 2 batches, got "
                            + state.attemptedBatches() + " timings="
                            + rig.robot.legTimings(),
                    state.attemptedBatches() > 2);
            assertTrue("Must end parked in the zone, pose=" + rig.robot.getPose(),
                    rig.robot.inParkZone());
        }
    }

    private static Object readField(Object instance, String name)
            throws ReflectiveOperationException {
        Class<?> cls = instance.getClass();
        while (cls != null) {
            try {
                Field field = cls.getDeclaredField(name);
                field.setAccessible(true);
                return field.get(instance);
            } catch (NoSuchFieldException e) {
                cls = cls.getSuperclass();
            }
        }
        throw new NoSuchFieldException(name);
    }
}
