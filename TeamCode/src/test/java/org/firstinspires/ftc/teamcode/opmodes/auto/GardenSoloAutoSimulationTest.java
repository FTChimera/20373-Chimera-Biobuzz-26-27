package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.rmsftc.cmd1.cmd.ICommand;
import com.rmsftc.cmd1.scheduler.SchedulerEventListener;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.fakeHw.FakeDcMotorEx;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.DynamicCycleCommand;
import org.firstinspires.ftc.teamcode.planners.tree.GardenSoloLegSelector;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.*;

/**
 * Full runOpMode for the Plan auto: only createRobot is overridden;
 * no leg, cycle or mechanism is replaced. The no-tag sim burns the
 * tree's 2 s VISION wait per shoot (Constants.Tree.Shoot
 * .VISION_WAIT_MS), so it feeds preloads, runs the garden leg to the
 * loading side, side-switches back through the corridor, and feeds
 * the garden batch. The next selection is REPOSITION toward the
 * north-flower leg, but with ~8.7 s remaining that leg plus the park
 * drive cannot fit, so the selector's time budget ends the cycle and
 * the robot parks directly from garden instead of repositioning into
 * a park interrupt (2026-12-20). The corridor must complete:
 * the old Paths.through Bezier overshot past the loading pose with a
 * heading-flip cusp at its start and the follower oscillated there
 * until the traverse timeout (2026-12-20).
 */
public class GardenSoloAutoSimulationTest {
    private static final long STEP_NS = 20_000_000;
    private static final double STEP_SEC = STEP_NS / 1e9;
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    public static final class GardenSoloExample extends GardenSoloAuto {
        private final RobotTestRig rig;
        public GardenSoloExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        }
    }

    private static final class PlanEvents implements SchedulerEventListener {
        final List<ICommand> scheduled = new ArrayList<>();
        final List<ICommand> finished = new ArrayList<>();
        final List<ICommand> cancelled = new ArrayList<>();
        @Override public void onScheduled(ICommand command) { scheduled.add(command); }
        @Override public void onFinished(ICommand command) { finished.add(command); }
        @Override public void onInterrupted(ICommand command) { cancelled.add(command); }
        @Override public void onCancelled(ICommand command) { cancelled.add(command); }
        @Override public void onSuspended(ICommand command) { }
        @Override public void onResumed(ICommand command) { }
    }

    @Test public void planAutoRunsPreloadShootThenParksAtParkStop() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.initialized.set(false);
        Shooter.useSotm.set(false);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            RecordingTelemetry telemetry = new RecordingTelemetry();
            GardenSoloExample mode = new GardenSoloExample(rig);
            OpModeRunner<GardenSoloExample> runner = new OpModeRunner<>(
                    mode, rig.hardwareMap, telemetry, simulation.clock,
                    STEP_NS, 1800).startAfterTicks(5).beforeTick(r -> rig.advance(STEP_SEC));
            ArchitectureManager manager = (ArchitectureManager) readField(
                    ArchitecturalOpMode.class, runner.opMode(), "manager");
            PlanEvents events = new PlanEvents();
            manager.scheduler().addEventListener(events);
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals("The OpMode, not the safety tick cap, must end the match",
                    OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            // The park-stop ends the auto once the robot has settled in
            // the park zone; it must not run on to the deadline.
            assertTrue("Park-stop must end the match at or before the deadline",
                    rig.robot.getOpModeTimeSeconds() <= 30);
            assertTrue("Park-stop must end the match in the park zone",
                    rig.robot.inParkZone());
            assertTrue("Park-stop must end the match settled",
                    rig.robot.getVelocity().toVector2D().magnitude() <= 2);
            assertTrue(OpModeStorage.initialized.get());
            assertStopped(rig);
            assertTrue((Boolean) readField(runner.opMode().getClass(), runner.opMode(), "isStopped"));
            assertTrue("Parking must be attempted",
                    (Boolean) readField(runner.opMode().getClass(), runner.opMode(), "startParked"));
            Object plan = readField(runner.opMode().getClass(), runner.opMode(), "plan");
            assertTrue("The cycle plan must be scheduled", events.scheduled.contains(plan));
            assertTrue("Shutdown must leave no commands running", manager.scheduler().runningCommands().isEmpty());
            // The no-tag sim completes the preload feed, runs the
            // garden leg to loading, side-switches back through the
            // corridor and feeds the garden batch (2 s VISION wait
            // each side); the cycle must have recorded both batches.
            List<Double> feeds = completedFeedDurations(rig);
            assertTrue("Preload and post-switch batches must feed then stop: " + feeds,
                    feeds.size() >= 2);
            for (double duration : feeds) {
                // The batch is nominally exactly shootingTimeMs (900 ms =
                // 45 ticks); the transition timestamps are accumulated
                // 20 ms doubles, so an exactly-900 ms feed can compute to
                // 0.8999999999999986 s. Allow 1e-9 of float slack -- the
                // check is "full batch, not a pulse", not "over 900 ms".
                assertTrue("A completed feed is an attempt, not proof of a score",
                        duration >= Constants.Timings.shootingTimeMs / 1000.0 - 1e-9);
            }
            TreeState state = (TreeState) readField(runner.opMode().getClass(), runner.opMode(), "state");
            assertTrue("Cycle must record preload and post-switch batches",
                    state.attemptedBatches() >= 2);
            DynamicCycleCommand cycle = (DynamicCycleCommand) readField(
                    runner.opMode().getClass(), runner.opMode(), "cycle");
            GardenSoloLegSelector selector = (GardenSoloLegSelector) readField(
                    runner.opMode().getClass(), runner.opMode(), "selector");
            assertNotNull("Cycle must pick at least the preload leg", selector.lastSelection());
            // The side switch must complete and the cycle move on:
            // after the post-switch garden feed (~8.7 s remaining) the
            // next selection is REPOSITION toward north flower, but
            // reposition + north-flower leg + park needs ~18.5 s, so
            // the time budget blocks it and the robot parks directly
            // from garden. No cycle failure is acceptable -- the
            // corridor traverse timeout that used to be accepted here
            // was the Bezier-cusp bug, now fixed.
            assertEquals(TreeState.Selection.REPOSITION, selector.lastSelection());
            assertTrue("Reposition must be budget-blocked, not started",
                    selector.budgetBlocked());
            assertFalse("Cycle must not fail: " + state.controlPathFailure(), cycle.failed());
            assertFalse("Control path must not abort: " + state.controlPathFailure(),
                    state.controlPathAborted());
            assertTrue("Measured drive motion must cover the legs", rig.distanceTravelled() > 40);
            // The tree shoot's VISION phase emits its own blind-feed
            // warning ("No alliance tag for garden preloads") -- it
            // never calls ShooterCommands.waitForHiveLineup, so there is
            // no "Hive lineup timeout" line to look for. The warning is
            // the proof the stub vision invented no camera frame.
            assertTrue("Stub vision should report blind lineup, not invent a camera frame",
                    telemetry.updates().stream().flatMap(u -> u.entries.stream())
                            .anyMatch(e -> e.caption.equals("Tree shooting WARNING")
                                    && e.value.contains("No alliance tag for garden preloads")));
        }
    }

    // The auto is run through an Example subclass that adds no fields
    // of its own, so walk up to the declaring class instead of
    // requiring the exact owner.
    private static Object readField(Class<?> owner, Object instance, String name)
            throws ReflectiveOperationException {
        Class<?> cls = owner;
        while (cls != null) {
            try {
                java.lang.reflect.Field field = cls.getDeclaredField(name);
                field.setAccessible(true);
                return field.get(instance);
            } catch (NoSuchFieldException e) {
                cls = cls.getSuperclass();
            }
        }
        throw new NoSuchFieldException(name);
    }

    private static List<Double> completedFeedDurations(RobotTestRig rig) {
        List<Double> durations = new ArrayList<>();
        boolean feeding = false;
        double start = 0;
        for (RobotTestRig.TransferTransition transition : rig.timedTransferTransitions()) {
            if (transition.power > 0 && !feeding) {
                start = transition.seconds;
                feeding = true;
            } else if (transition.power <= 0 && feeding) {
                durations.add(transition.seconds - start);
                feeding = false;
            }
        }
        return durations;
    }

    private static void assertStopped(RobotTestRig rig) {
        for (FakeDcMotorEx motor : rig.motors) assertEquals("Shutdown motor power", 0, motor.getPower(), 0);
        assertEquals(Follower.Mode.IDLE, rig.robot.follower.mode());
        assertFalse(rig.robot.smartIntakeControl);
        assertFalse(rig.robot.smartShooterControl);
        assertFalse(rig.robot.intake.isDeployed());
    }
}
