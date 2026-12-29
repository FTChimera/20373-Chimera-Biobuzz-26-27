package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import java.lang.reflect.Field;

import static org.junit.Assert.*;

/**
 * PathPlannerTestSim must actually run its legs. Regression for
 * 2026-12-20 ("side switch shoot doesnt do anything in test
 * switch"): the garden leg was sequenced directly from GARDEN_START,
 * its delegate selection threw unsupported-pair, PathPlanner.start
 * degraded it to a no-op, and the auto parked at t~0. With the
 * preload leg first the state reaches GARDEN_SHOOT, the garden leg
 * intakes, side-switches on stub vision, feeds, and parks.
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
        public Example(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            // robotMode(), not a hardcoded mode: the harness clock is
            // part of the behavior under test.
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    robotMode(), OpModeStorage.pose.get());
        }
    }

    @Test public void testSimRunsPreloadsGardenLegSwitchAndParks() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.initialized.set(false);
        Shooter.useSotm.set(false);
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
            assertTrue("Garden intake must be marked done",
                    state.intakesDone().contains(TreeState.IntakeArea.GARDEN));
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
