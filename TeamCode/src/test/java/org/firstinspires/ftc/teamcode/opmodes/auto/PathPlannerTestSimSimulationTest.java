package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import java.lang.reflect.Field;
import java.util.EnumSet;
import java.util.HashSet;

import static org.junit.Assert.*;

/**
 * PathPlannerTestSim must actually run its legs. Regression for
 * 2026-12-20 ("side switch shoot doesnt do anything in test
 * switch"): the garden leg was sequenced directly from GARDEN_START,
 * its delegate selection threw unsupported-pair, PathPlanner.start
 * degraded it to a no-op, and the auto parked at t~0. With the
 * preload leg first the state reaches GARDEN_SHOOT, the single leg
 * (partner sweep intended for loading) intakes, side-switches on
 * stub vision, feeds from garden, and parks.
 *
 * <p>Second regression, 2026-12-20 ("even though side switch is
 * allowed it feeds like no side switch happened"): in ftcsim the
 * plant reaches the VISION decision slower than this unit plant,
 * the 30 s autonomous clock left less than the switch+feed+park
 * budget, and the budget gate blind-fed from the loading side. The
 * harness now runs RobotMode.TEST (no match clock) like the other
 * dev tests; the assertions below pin that the SWITCH phase
 * actually happens, which the old batches/distance assertions
 * could not distinguish from a blind feed.
 */
public class PathPlannerTestSimSimulationTest {
    private static final long STEP_NS = 20_000_000;
    private static final double STEP_SEC = STEP_NS / 1e9;
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    public static final class Example extends PathPlannerTestSim {
        private final RobotTestRig rig;
        private final Sequence sequence;
        private final boolean tagsAlwaysSeen;
        public Example(RobotTestRig rig) { this(rig, Sequence.SINGLE_LEG, false); }
        public Example(RobotTestRig rig, Sequence sequence, boolean tagsAlwaysSeen) {
            this.rig = rig;
            this.sequence = sequence;
            this.tagsAlwaysSeen = tagsAlwaysSeen;
        }
        @Override protected Sequence sequence() { return sequence; }
        @Override protected Robot createRobot() {
            // robotMode(), not a hardcoded mode: the harness clock is
            // part of the behavior under test.
            Robot robot = rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    robotMode(), OpModeStorage.pose.get());
            if (tagsAlwaysSeen) {
                robot.vision = new Vision.StubVision(rig.hardwareMap,
                        OpModeStorage.allianceColor.get()) {
                    @Override public boolean anyAllianceFiducialLatest() { return true; }
                    @Override public boolean anyAllianceFiducial() { return true; }
                    @Override public boolean anyAllianceFiducialAfter(long notBeforeNanos) {
                        return true;
                    }
                };
            }
            return robot;
        }
    }

    private static void configureMatch() {
        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.initialized.set(false);
        Shooter.useSotm.set(false);
    }

    @Test public void singleLegRunsPreloadsLegSwitchAndParks() throws Exception {
        configureMatch();
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            RecordingTelemetry telemetry = new RecordingTelemetry();
            Example mode = new Example(rig);
            OpModeRunner<Example> runner = new OpModeRunner<>(
                    mode, rig.hardwareMap, telemetry, simulation.clock,
                    STEP_NS, 1800).startAfterTicks(5).beforeTick(r -> rig.advance(STEP_SEC));
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            // The dead-leg bug ended at t~3 s parked; a real run takes
            // the preload + garden + switch sequence well past that.
            assertTrue("Legs must run, not park immediately: end t="
                            + rig.robot.getOpModeTimeSeconds(),
                    rig.robot.getOpModeTimeSeconds() > 15);
            assertTrue("Must end parked in the zone", rig.robot.inParkZone());
            assertTrue("Measured drive motion must cover the legs",
                    rig.distanceTravelled() > 40);
            TreeState state = (TreeState) readField(runner.opMode(), "state");
            assertTrue("Preload and post-switch batches must be recorded",
                    state.attemptedBatches() >= 2);
            assertTrue("The single leg's intake must be marked done",
                    state.intakesDone().contains(TreeState.IntakeArea.LOADING_PRELOADS));
            assertFalse("Control path must not abort: " + state.controlPathFailure(),
                    state.controlPathAborted());
            // The switch itself, not just a second batch: a blind feed
            // from the loading side also records two batches.
            boolean sawSwitch = false;
            boolean sawGardenFeedAfterSwitch = false;
            for (RecordingTelemetry.Update update : telemetry.updates()) {
                java.util.Map<String, String> values = update.values();
                if ("SWITCH".equals(values.get("Tree shooting phase"))) sawSwitch = true;
                if (sawSwitch && "FEED".equals(values.get("Tree shooting phase"))
                        && "GARDEN_SHOOT".equals(values.get("Tree shooting side"))) {
                    sawGardenFeedAfterSwitch = true;
                }
                assertFalse("Budget gate must not blind-feed the harness: "
                                + values.get("Tree shooting WARNING"),
                        String.valueOf(values.get("Tree shooting WARNING"))
                                .contains("No time to side switch"));
            }
            assertTrue("Side switch phase must run", sawSwitch);
            assertTrue("Post-switch feed must be from the garden side",
                    sawGardenFeedAfterSwitch);
            assertEquals("Harness runs without a match clock",
                    RobotMode.TEST, rig.robot.robotMode);
            // TEST never time-parks (2026-12-29): the park at the end
            // of this run must be plan-finished, never the match
            // clock, however long the legs took.
            String parkTrigger = null;
            for (RecordingTelemetry.Update update : telemetry.updates()) {
                String value = update.values().get("Park trigger (latched)");
                if (value != null) parkTrigger = value;
            }
            assertNotNull("Park trigger must be latched", parkTrigger);
            assertTrue("TEST park must be plan-finished, was: " + parkTrigger,
                    parkTrigger.startsWith("plan finished"));
            assertFalse("TEST has no deadline past 30 s",
                    PathPlannerOpMode.deadlineExceeded(RobotMode.TEST, -60.0));
            assertTrue("AUTONOMOUS deadline still fires at 0 remaining",
                    PathPlannerOpMode.deadlineExceeded(RobotMode.AUTONOMOUS, 0.0));
            assertFalse("AUTONOMOUS deadline does not fire early",
                    PathPlannerOpMode.deadlineExceeded(RobotMode.AUTONOMOUS, 0.1));
        }
    }

    /**
     * The default sequence must run all 16 intake-and-shoot planners
     * in one pass. Stub vision sees no tags, so every leg switches
     * sides, the same as ftcsim.
     */
    @Test public void allPlannersSequenceRunsEveryPlannerWhenEveryLegSwitches()
            throws Exception {
        assertAllPlannersRun(false);
    }

    /** Same coverage when every leg sees a tag and shoots where it planned. */
    @Test public void allPlannersSequenceRunsEveryPlannerWhenEveryLegSeesATag()
            throws Exception {
        assertAllPlannersRun(true);
    }

    /**
     * ftcsim's plant is slower than this unit plant (2026-12-29:
     * "still parking after doing a loading shoot (intake garden),
     * even though it is supposed to simulate everything"). At slow
     * plant speeds the match-tuned follow/switch timeouts expire
     * short of the shoot pose; one unverified arrival or failed
     * switch must not abort the control path and no-op every
     * remaining variant into an early park. TEST exists to simulate
     * everything, so all 16 planners still run and park comes only
     * after the plan finishes.
     */
    @Test public void allPlannersSequenceRunsEveryPlannerInSlowPlant()
            throws Exception {
        assertAllPlannersRun(false, 35, 28, 2.0, 90_000);
    }

    /** Same slow plant, tag seen: the loading-shoot-then-park report. */
    @Test public void allPlannersSequenceRunsEveryPlannerInSlowPlantWithTags()
            throws Exception {
        assertAllPlannersRun(true, 35, 28, 2.0, 90_000);
    }

    private void assertAllPlannersRun(boolean tagsAlwaysSeen) throws Exception {
        assertAllPlannersRun(tagsAlwaysSeen, 81.5, 65.4, 4, 30_000);
    }

    private void assertAllPlannersRun(boolean tagsAlwaysSeen, double forwardIps,
                                      double strafeIps, double angularRadps,
                                      int tickCap) throws Exception {
        assertEquals("ftcsim runs the all-planners sequence by default",
                PathPlannerTestSim.Sequence.ALL_INTAKE_SHOOT_PLANNERS,
                PathPlannerTestSim.SEQUENCE);
        configureMatch();
        try (RobotTestRig rig = new RobotTestRig(simulation.clock, () -> 12,
                forwardIps, strafeIps, angularRadps)) {
            // ~190 s of 50 Hz loops: watch each update instead of
            // keeping ~19k snapshots (~150 MB) for the whole run.
            boolean[] sawSwitch = {false};
            String[] covered = {null};
            String[] parkTrigger = {null};
            RecordingTelemetry telemetry = new RecordingTelemetry().retainLatest(1).onUpdate(update -> {
                java.util.Map<String, String> values = update.values();
                if ("SWITCH".equals(values.get("Tree shooting phase"))) sawSwitch[0] = true;
                if (values.get("PathPlannerTestSim planners covered") != null) {
                    covered[0] = values.get("PathPlannerTestSim planners covered");
                }
                if (values.get("Park trigger (latched)") != null) {
                    parkTrigger[0] = values.get("Park trigger (latched)");
                }
            });
            Example mode = new Example(rig,
                    PathPlannerTestSim.Sequence.ALL_INTAKE_SHOOT_PLANNERS, tagsAlwaysSeen);
            OpModeRunner<Example> runner = new OpModeRunner<>(
                    mode, rig.hardwareMap, telemetry, simulation.clock,
                    STEP_NS, tickCap).startAfterTicks(5).beforeTick(r -> rig.advance(STEP_SEC));
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals("The plan, not the tick cap, must end the run",
                    OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            assertEquals("Every intake-and-shoot planner must run",
                    new HashSet<>(SideSwitchShoot.allPlanners()),
                    new HashSet<>(runner.opMode().coveredPlanners()));
            assertEquals("No leg may degrade to a no-op", "", rig.robot.legPathFailure());
            TreeState state = (TreeState) readField(runner.opMode(), "state");
            assertFalse("Control path must not abort: " + state.controlPathFailure(),
                    state.controlPathAborted());
            assertEquals(EnumSet.allOf(TreeState.IntakeArea.class), state.intakesDone());
            assertEquals("Preloads plus one batch per leg", 18, state.attemptedBatches());
            assertEquals("A tag shoots in place; no tag switches",
                    !tagsAlwaysSeen, sawSwitch[0]);
            assertEquals("16/16", covered[0]);
            assertNotNull("Park trigger must be latched", parkTrigger[0]);
            assertTrue("Park only after the plan finishes, was: " + parkTrigger[0],
                    parkTrigger[0].startsWith("plan finished"));
            assertEquals("Only the latest update is retained", 1, telemetry.updates().size());
            assertTrue("Must end parked in the zone", rig.robot.inParkZone());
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
