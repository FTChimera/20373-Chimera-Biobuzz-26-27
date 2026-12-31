package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.ICommand;
import com.rmsftc.cmd1.cmd.groups.SequentialCommandGroup;
import com.rmsftc.cmd1.cmd.decorators.WrapperCommand;
import com.rmsftc.cmd1.scheduler.SchedulerEventListener;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.DriveVector;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.fakeHw.FakeDcMotorEx;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

import static org.junit.Assert.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;

/** Full runOpMode examples: only createRobot is overridden; no plan or mechanism is replaced. */
public class MatchOpModeSimulationTest {
    private static final long STEP_NS = 20_000_000;
    private static final double STEP_SEC = STEP_NS / 1e9;
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    public static final class TeleOpExample extends MainTeleOp {
        private final RobotTestRig rig;
        public TeleOpExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.TELEOP, OpModeStorage.pose.get());
        }
    }
    public static final class GardenExample extends Garden8 {
        private final RobotTestRig rig;
        public GardenExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        }
    }
    public static final class LoadingExample extends Loading8 {
        private final RobotTestRig rig;
        public LoadingExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        }
    }
    public static final class LoadingPreloadsExample extends LoadingPreloads {
        private final RobotTestRig rig;
        public LoadingPreloadsExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        }
    }
    public static final class Garden12Example extends Garden12 {
        private final RobotTestRig rig;
        public Garden12Example(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        }
    }
    public static final class LoadingSoloExample extends LoadingSoloAuto {
        private final RobotTestRig rig;
        public LoadingSoloExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        }
    }
    public static final class DetachedPoseGardenExample extends Garden8 {
        private final RobotTestRig rig;
        DetachedPoseGardenExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            Pose stored = OpModeStorage.pose.get();
            // Real SharedPreferences returns a parsed value, not the simulator's shared pose object.
            Pose detached = new Pose(stored.x(), stored.y(), stored.heading());
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, detached);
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

    private void configureMatch() {
        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.initialized.set(false);
        Shooter.useSotm.set(false);
    }

    @Test public void stoppingBeforeRobotInitializationDoesNotThrow() {
        new Garden8().onStop();
    }

    @Test public void autonomousMirrorsTheSavedStartBeforeConstructingTheRobot() {
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            OpModeStorage.allianceColor.set(color);
            org.firstinspires.ftc.teamcode.planners.CommonKt.init(
                    color.isRed() ? AllianceColor.BLUE : AllianceColor.RED);
            try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
                DetachedPoseGardenExample mode = new DetachedPoseGardenExample(rig);
                mode.telemetry = new RecordingTelemetry();
                mode.onInit();
                Pose expected = org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea;
                assertEquals(expected.x(), rig.robot.getPose().x(), 1e-9);
                assertEquals(expected.y(), rig.robot.getPose().y(), 1e-9);
                assertEquals(expected.heading(), rig.robot.getPose().heading(), 1e-9);
                mode.onStop();
            }
        }
    }

    @Test public void stopStillShutsDownRobotWhenSavingPoseFails() {
        configureMatch();
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            GardenExample mode = new GardenExample(rig);
            mode.telemetry = new RecordingTelemetry();
            mode.onInit();
            rig.robot.start();
            rig.robot.setSmartShooterControl(false);
            rig.robot.setTeleOpDrive(new DriveVector(0.5, 0, 0), false, false);
            rig.robot.intake.setFullPower();
            rig.robot.transfer.shootAll();
            rig.robot.shooter.panic();
            rig.robot.update();
            for (FakeDcMotorEx motor : rig.motors) assertNotEquals(0, motor.getPower(), 0);

            IllegalStateException failure = new IllegalStateException("Pose unavailable");
            rig.robot.autoAimerCalculator = spy(rig.robot.autoAimerCalculator);
            doThrow(failure).when(rig.robot.autoAimerCalculator).getCorrectedPoseOrFallback(any());

            assertSame(failure, assertThrows(IllegalStateException.class, mode::onStop));
            assertStopped(rig);
            mode.onStop();
        }
    }

    private <T extends OpMode> OpModeRunner<T> runner(T mode, RobotTestRig rig,
                                                    RecordingTelemetry telemetry) {
        return new OpModeRunner<>(mode, rig.hardwareMap, telemetry, simulation.clock,
                STEP_NS, 1800).startAfterTicks(5).beforeTick(r -> rig.advance(STEP_SEC));
    }

    @Test public void teleOpRunsRealInputsAndStopsEveryMotorOnDriverStop() throws Exception {
        configureMatch();
        OpModeStorage.pose.set(new Pose(36, 36, 0));
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            RecordingTelemetry telemetry = new RecordingTelemetry();
            OpModeRunner<TeleOpExample> runner = runner(new TeleOpExample(rig), rig, telemetry)
                    .stopAfterTicks(400).beforeTick(r -> {
                        rig.advance(STEP_SEC);
                        int tick = r.ticks();
                        r.opMode().gamepad1.left_stick_y = tick < 100 ? -0.5f : 0;
                        r.opMode().gamepad1.left_stick_x = tick >= 100 && tick < 150 ? -0.3f : 0;
                        r.opMode().gamepad1.right_stick_x = tick >= 150 && tick < 180 ? -0.2f : 0;
                        r.opMode().gamepad2.start = tick == 20;
                        r.opMode().gamepad2.a = tick == 30;
                        r.opMode().gamepad2.right_trigger = tick >= 50 && tick < 100 ? 1 : 0;
                        r.opMode().gamepad2.b = tick >= 200 && tick < 250;
                        r.opMode().gamepad2.left_stick_button = tick >= 270 && tick < 300;
                        r.opMode().gamepad2.back = tick >= 320 && tick < 350;
                    });
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            assertEquals(400, result.ticks);
            assertTrue("Drive sticks must move measured odometry", rig.distanceTravelled() > 20);
            assertTrue("Intake toggles/deployment must reach hardware", rig.deployer.getPositionHistory().size() >= 3);
            assertTrue("Panic feed must reach the real transfer", rig.transferTransitions().stream().anyMatch(p -> p > 0));
            assertTrue("Eject must reverse the transfer", rig.transferTransitions().stream().anyMatch(p -> p < 0));
            assertTrue("Real shooter controller must write power", rig.mainShooter.getPowerHistory().stream().anyMatch(p -> p > 0));
            assertTrue("Reverse input must reach flywheel", rig.mainShooter.getPowerHistory().stream().anyMatch(p -> p < 0));
            // Stopped ~8 s into the 2:00 timer: not the end of the match.
            assertEquals("Mid-match stop keeps the alliance for the re-INIT",
                    AllianceColor.BLUE, OpModeStorage.allianceColor.get());
            assertTrue("Mid-match stop saves the pose", OpModeStorage.initialized.get());
            Pose saved = OpModeStorage.pose.get();
            Pose end = rig.robot.getPose();
            assertEquals(end.x(), saved.x(), 1e-9);
            assertEquals(end.y(), saved.y(), 1e-9);
            assertEquals(end.heading(), saved.heading(), 1e-9);
            assertStopped(rig);
            assertFalse(telemetry.updates().isEmpty());
            // 20 ms sim ticks: the loop-time line shows the period and the 1 s max.
            assertTrue(telemetry.updates().stream().anyMatch(u ->
                    "20 ms, max 20 ms (last 1 s)".equals(u.values().get("Loop dt"))));
        }
    }

    @Test public void teleOpStoppedDuringInitLeavesStoredMatchUntouched() throws Exception {
        // Wrong TeleOp INIT'd after auto (one vs two controllers), then
        // switched: the stop before START used to endMatch() and the real
        // TeleOp INIT'd as RED from the garden start pose.
        configureMatch();
        Pose autoEnd = new Pose(36, 36, Math.PI / 2);
        OpModeStorage.setEndVals(autoEnd);
        OpModeStorage.matchState.set(OpModeStorage.MatchState.AUTO);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            OpModeRunner.Result result = runner(new TeleOpExample(rig), rig, new RecordingTelemetry())
                    .startAfterTicks(50).stopAfterTicks(10).run();
            assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            assertStopped(rig);
        }
        assertEquals(AllianceColor.BLUE, OpModeStorage.allianceColor.get());
        assertSame(autoEnd, OpModeStorage.pose.get());
        assertTrue(OpModeStorage.initialized.get());
        assertEquals(OpModeStorage.MatchState.AUTO, OpModeStorage.matchState.get());
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            runner(new TeleOpExample(rig), rig, new RecordingTelemetry())
                    .startAfterTicks(50).stopAfterTicks(10).run();
            assertEquals(AllianceColor.BLUE, rig.robot.allianceColor);
            assertEquals(autoEnd.x(), rig.robot.getPose().x(), 1e-9);
            assertEquals(autoEnd.y(), rig.robot.getPose().y(), 1e-9);
        }
    }

    @Test public void teleOpDoesNotSelfStopWhenMatchTimerRunsOut() throws Exception {
        // Regression: MainTeleOp used to cleanup()+interrupt() when the
        // 120 s timer hit zero, stopping the OpMode mid-park-leg in the
        // endgame. TeleOp must run until the driver/FMS stops it.
        configureMatch();
        OpModeStorage.pose.set(new Pose(36, 36, 0));
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            RecordingTelemetry telemetry = new RecordingTelemetry();
            OpModeRunner<TeleOpExample> runner = new OpModeRunner<>(
                    new TeleOpExample(rig), rig.hardwareMap, telemetry,
                    simulation.clock, 100_000_000L, 2000)
                    .startAfterTicks(5).stopAfterTicks(1305)
                    .beforeTick(r -> rig.advance(0.1));
            OpModeRunner.Result result = runner.run();
            assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            assertEquals(1305, result.ticks);
            assertTrue("TeleOp must run past the 120 s timer: "
                            + rig.robot.getOpModeTimeSeconds(),
                    rig.robot.getOpModeTimeSeconds() > 120);
            assertStopped(rig);
            assertEquals("Full-length TeleOp ends the match", OpModeStorage.MatchState.OFF,
                    OpModeStorage.matchState.get());
            assertEquals(AllianceColor.RED, OpModeStorage.allianceColor.get());
            assertFalse(OpModeStorage.initialized.get());
        }
    }

    @Test public void manualFastBurstStopsWhenTheShotTargetBecomesInfeasible() throws Exception {
        configureMatch();
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.pose.set(new Pose(36, 36, 0));
        boolean[] fed = {false};
        boolean[] fedWithZeroTarget = {false};
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            OpModeRunner<TeleOpExample> runner = runner(new TeleOpExample(rig), rig,
                    new RecordingTelemetry()).stopAfterTicks(60).beforeTick(r -> {
                rig.advance(STEP_SEC);
                r.opMode().gamepad2.a = r.ticks() == 10;
                r.opMode().gamepad2.right_trigger = r.ticks() >= 15 ? 1 : 0;
                if (rig.robot == null) return;
                rig.mainShooter.setMeasuredVelocity(rig.robot.shooter.mainMotor.targetTicksPerSecond);
                rig.counterShooter.setMeasuredVelocity(rig.robot.shooter.counterRoller.targetTicksPerSecond);
                if (r.ticks() == 25) fed[0] = rig.transfer.getPower() > 0;
                if (r.ticks() == 30) {
                    rig.robot.shooter.shotCalculator =
                            org.firstinspires.ftc.teamcode.util.shotcalc.ShotCalculator.ideal();
                    // This is a finite corridor pose, but too close for the fixed-angle model.
                    rig.localizer.setPose(new Pose(70, 60, 0));
                }
                if (r.ticks() >= 34) {
                    assertFalse(rig.robot.shooter.hasNonzeroVelocityTarget());
                    fedWithZeroTarget[0] |= rig.transfer.getPower() > 0;
                }
            });
            runner.run();
            assertTrue("The scenario must enter a real latched manual burst first", fed[0]);
            assertFalse("A held RT must not keep feeding a zero-target shot", fedWithZeroTarget[0]);
            assertStopped(rig);
        }
    }

    @Test public void gardenRunsPlannedLegsFeedsAndParksAtParkStop() throws Exception {
        // One feed, not two: with the 10 s no-tag lineup wait each shoot
        // burns 10 s before feeding blind, so a 30 s no-tag auto only
        // completes one feed before the park-stop. (On the real robot a
        // seen tag ends the wait early, so both shots feed.)
        runAutonomous(rig -> new GardenExample(rig), false, 4, 1, 2);
    }

    @Test public void loadingRunsPlannedLegsFeedsAndParksAtParkStop() throws Exception {
        // One feed, not two: same 10 s no-tag lineup wait as garden — a
        // 30 s no-tag auto only completes one feed before the park-stop.
        runAutonomous(rig -> new LoadingExample(rig), false, 4, 1, 2);
    }

    @Test public void loadingPreloadsRunsPreloadsAndParksAtParkStop() throws Exception {
        runAutonomous(rig -> new LoadingPreloadsExample(rig), false, 2, 1, 1);
    }

    @Test public void garden12RunsPlannedLegsFeedsAndParksAtParkStop() throws Exception {
        runAutonomous(rig -> new Garden12Example(rig), false, 4, 1, 3);
    }

    @Test public void loadingSoloRunsPlannedLegsFeedsAndParksAtParkStop() throws Exception {
        // Three batch commands exist by the park-stop, not four: legs
        // build their inner command only when they start, and in this
        // no-tag sim the longer corner-start preload drive plus the
        // hive-clearing west-flower diagonal mean the park-stop cuts
        // the plan before the final garden leg ever starts. With tags
        // seen the lineup waits collapse and the garden leg runs.
        runAutonomous(rig -> new LoadingSoloExample(rig), false, 4, 1, 3);
    }

    @Test public void stalledGardenDoesNotInventPathOrShotSuccessAndStillStopsAtDeadline() throws Exception {
        runAutonomous(rig -> new GardenExample(rig), true, 4, 2, 2);
    }

    private void runAutonomous(Function<RobotTestRig, OpMode> modeFactory, boolean stalled,
            int minPathRuns, int minFeeds, int expectedShots) throws Exception {
        configureMatch();
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            rig.setDriveStalled(stalled);
            RecordingTelemetry telemetry = new RecordingTelemetry();
            OpMode mode = modeFactory.apply(rig);
            OpModeRunner<OpMode> runner = runner(mode, rig, telemetry);
            ArchitectureManager manager = (ArchitectureManager) readField(
                    ArchitecturalOpMode.class, runner.opMode(), "manager");
            PlanEvents events = new PlanEvents();
            manager.scheduler().addEventListener(events);
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals("The OpMode, not the safety tick cap, must end the match",
                    OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            if (stalled) {
                // A stalled robot never parks, so only the 30 s deadline stops it.
                assertTrue("Run the full autonomous match", rig.robot.getOpModeTimeSeconds() >= 30);
                assertTrue("Bounded deadline overshoot", rig.robot.getOpModeTimeSeconds() < 30.1);
            } else {
                // The park-stop rule ends the auto once the robot has settled
                // in the park zone (velocity under 2 in/s); it must not run
                // on to the deadline after parking. The deadline is still
                // the backstop, so the match never runs past it.
                assertTrue("Park-stop must end the match at or before the deadline",
                        rig.robot.getOpModeTimeSeconds() <= 30);
                assertTrue("Park-stop must end the match in the park zone",
                        rig.robot.inParkZone());
                assertTrue("Park-stop must end the match settled",
                        rig.robot.getVelocity().toVector2D().magnitude() <= 2);
                assertTrue("Park-stop must also settle angular velocity",
                        Math.abs(rig.robot.getVelocity().omega) <= Math.toRadians(
                                org.firstinspires.ftc.teamcode.planners.Constants.Robot.Park
                                        .ANGULAR_SPEED_TOLERANCE_DEG_PER_SEC));
            }
            assertTrue(OpModeStorage.initialized.get());
            assertStopped(rig);
            assertStoredPose(rig);
            // The plan autos all declare the same end-of-auto fields on
            // their concrete class; read them instead of casting so a new
            // auto variant needs no new branch here.
            Command plan = (Command) readField(runner.opMode().getClass(), runner.opMode(), "plan");
            assertTrue((Boolean) readField(runner.opMode().getClass(), runner.opMode(), "isStopped"));
            assertTrue("Parking must be attempted",
                    (Boolean) readField(runner.opMode().getClass(), runner.opMode(), "startParked"));
            assertTrue("The actual match plan must be scheduled", events.scheduled.contains(plan));
            assertFalse("Deadline/parking must unschedule the real plan", manager.scheduler().isScheduled(plan));
            assertTrue("Shutdown must leave no commands running", manager.scheduler().runningCommands().isEmpty());
            List<ShooterCommands.ShotCommand> shots = new ArrayList<>();
            collectShots(plan, shots);
            if (stalled) {
                assertEquals(0, rig.distanceTravelled(), 1e-12);
                assertTrue("Stall must not manufacture completed path progress",
                        rig.pathProgress().values().stream().noneMatch(p -> p >= 1));
                assertTrue("Unfinished preload leg must not feed",
                        rig.transferTransitions().stream().noneMatch(p -> p > 0));
                assertTrue("A stalled preload leg must not claim an attempted shot",
                        shots.stream().noneMatch(ShooterCommands.ShotCommand::attempted));
                assertTrue("Parking must cancel the blocked real plan", events.cancelled.contains(plan));
                assertFalse("Stall must not report natural plan completion", events.finished.contains(plan));
            } else {
                assertTrue("Planned legs and park must create distinct path runs: "
                        + rig.pathProgress(), rig.pathProgress().size() >= minPathRuns);
                assertTrue("Real Foresight must advance paths, not merely start them",
                        rig.pathProgress().values().stream().anyMatch(p -> p > 0.8));
                assertTrue("Measured drive motion must cover planned legs", rig.distanceTravelled() > 40);
                List<Double> feeds = completedFeedDurations(rig);
                assertTrue("Real attempted batches must feed then stop: " + feeds, feeds.size() >= minFeeds);
                assertEquals("Planned batch commands must exist", expectedShots, shots.size());
                // With the 10 s no-tag lineup wait, a 30 s auto only feeds
                // some of its shots before the park-stop: the plan finishes
                // when every shot fed (LoadingPreloads), and is cancelled
                // mid-shot when the park-stop cuts it short (Garden/Loading).
                // Either way the plan must be done, not left running.
                if (feeds.size() >= expectedShots) {
                    assertTrue("Real planner legs must finish before parking",
                            events.finished.contains(plan));
                } else {
                    assertTrue("Park-stop must cancel the unfinished plan, not leave it running",
                            events.cancelled.contains(plan));
                }
                long attempted = shots.stream().filter(ShooterCommands.ShotCommand::attempted).count();
                assertEquals("Attempted shots must match completed feeds",
                        (long) feeds.size(), attempted);
                for (ShooterCommands.ShotCommand shot : shots) {
                    if (shot.attempted()) {
                        assertTrue("Real shot lifecycle must classify a timed feed as attempted: "
                                + shot.outcome(),
                                shot.outcome() == ShooterCommands.ShotOutcome.ATTEMPTED
                                        || shot.outcome() == ShooterCommands.ShotOutcome.ATTEMPTED_SPINUP_TIMEOUT);
                    }
                }
                for (double duration : feeds) {
                    assertTrue("A completed feed is an attempt, not proof of a score",
                            duration >= org.firstinspires.ftc.teamcode.planners.Constants.Timings.shootingTimeMs / 1000.0);
                }
                assertTrue("Stub vision should report blind lineup, not invent a camera frame",
                        telemetry.updates().stream().flatMap(u -> u.entries.stream())
                                .anyMatch(e -> e.caption.equals("Hive lineup timeout")));
            }
        }
    }

    // Vendor groups and PathPlanner intentionally expose no child accessor. Read only these
    // known composition fields; never change them or execute a command outside its real plan.
    private static void collectShots(Object command, List<ShooterCommands.ShotCommand> shots)
            throws ReflectiveOperationException {
        if (command instanceof ShooterCommands.ShotCommand) {
            shots.add((ShooterCommands.ShotCommand) command);
        } else if (command instanceof SequentialCommandGroup) {
            for (Object child : (List<?>) readField(SequentialCommandGroup.class, command, "children")) {
                collectShots(child, shots);
            }
        } else if (command instanceof PathPlanner) {
            collectShots(readField(PathPlanner.class, command, "inner"), shots);
        } else if (command instanceof ShooterCommands.LineupGateCommand) {
            collectShots(readField(ShooterCommands.LineupGateCommand.class, command, "inner"), shots);
        } else if (command instanceof WrapperCommand) {
            collectShots(readField(WrapperCommand.class, command, "wrapped"), shots);
        }
    }

    // The plan autos are run through Example subclasses that add no
    // fields of their own, so walk up to the declaring class instead of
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

    private static void assertStoredPose(RobotTestRig rig) {
        Pose expected = rig.robot.getPoseCompensatedForVelocity();
        Pose actual = OpModeStorage.pose.get();
        assertEquals(expected.x(), actual.x(), 1e-9);
        assertEquals(expected.y(), actual.y(), 1e-9);
        assertEquals(expected.heading(), actual.heading(), 1e-9);
    }
}
