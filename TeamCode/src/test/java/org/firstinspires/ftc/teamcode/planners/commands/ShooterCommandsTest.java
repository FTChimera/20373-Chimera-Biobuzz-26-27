package org.firstinspires.ftc.teamcode.planners.commands;

import static org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands.ShotOutcome.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.junit.Rule;
import org.junit.Test;

public class ShooterCommandsTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();
    private final ShooterCommands.ShotLifecycle shot = new ShooterCommands.ShotLifecycle();

    @Test
    public void hiveLineupExtraIsShortWhenLinedUpAndFullWhenBlind() {
        assertEquals(250, ShooterCommands.hiveLineupExtraMs(true));
        assertEquals(2000, ShooterCommands.hiveLineupExtraMs(false));
    }

    @Test
    public void lineupGateAllowsNearPoseAndBlocksFarOrInvalid() {
        assertTrue(ShooterCommands.lineupGateAllows(0));
        assertTrue(ShooterCommands.lineupGateAllows(
                ShooterCommands.LINEUP_GATE_MAX_ERROR_IN));
        assertFalse(ShooterCommands.lineupGateAllows(
                ShooterCommands.LINEUP_GATE_MAX_ERROR_IN + 0.1));
        assertFalse(ShooterCommands.lineupGateAllows(Double.NaN));
        assertFalse(ShooterCommands.lineupGateAllows(Double.POSITIVE_INFINITY));
    }

    @Test
    public void farFromShootPoseSkipsLineupAndShootWithLatch() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(40, 10, 0));
            Command gate = ShooterCommands.lineupAndShootIfAtPose(robot, "Garden leg",
                    new Pose(58.75, 120, -Math.PI / 2), Field.HiveState.TIPPED);
            // Completes immediately: no 12 s blind lineup, no feed.
            assertFalse(gate.execute());
            assertTrue(robot.skippedLineup(), robot.skippedLineup().contains("Garden leg"));
            assertTrue(robot.skippedLineup(),
                    robot.skippedLineup().contains("skipped lineup/shoot"));
        }
    }

    @Test
    public void linedUpHiveOnlyWaitsQuarterSecondExtra() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(40, 10, 0));
            // Fresh alliance tag on the first lineup tick: already lined up.
            robot.vision = new Vision.StubVision(rig.hardwareMap, AllianceColor.RED) {
                @Override
                public boolean anyAllianceFiducialAfter(long notBeforeNanos) {
                    return true;
                }
            };
            Command lineup = ShooterCommands.waitForHiveLineup(robot, Field.HiveState.UNTIPPED);
            assertTrue(lineup.execute());
            simulation.clock.add(249_000_000L);
            assertTrue(lineup.execute());
            simulation.clock.add(2_000_000L);
            assertFalse(lineup.execute());
        }
    }

    @Test
    public void hiveLineupTimeoutCapsNearTwoSecondsInAutoOnly() {
        // Finding 11: plain-leg lineup could cost 10 s + 2 s
        // blind in a 30 s auto. Match mode caps near 2 s; dev/
        // TEST keep the Common.kt bound.
        assertEquals(2.0, ShooterCommands.hiveLineupTimeoutSec(RobotMode.AUTONOMOUS), 0);
        assertEquals(10.0, ShooterCommands.hiveLineupTimeoutSec(RobotMode.TEST), 0);
        assertEquals(10.0, ShooterCommands.hiveLineupTimeoutSec(RobotMode.TELEOP), 0);
    }

    @Test
    public void blindHiveKeepsFullExtraAfterLineupTimeout() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(40, 10, 0));
            // Stub vision never sees a tag: ~2 s lineup timeout in
            // auto (was 10 s), then the full 2 s blind extra
            // settle, unchanged.
            Command lineup = ShooterCommands.waitForHiveLineup(robot, Field.HiveState.UNTIPPED);
            assertTrue(lineup.execute());
            simulation.clock.add(1_999_000_000L);
            assertTrue(lineup.execute());
            simulation.clock.add(2_000_000L);
            assertTrue(lineup.execute());
            simulation.clock.add(1_999_000_000L);
            assertTrue(lineup.execute());
            simulation.clock.add(2_000_000L);
            assertFalse(lineup.execute());
        }
    }

    @Test
    public void startsNotAttemptedAndWaitsForSpeed() {
        assertEquals(NOT_STARTED, shot.outcome());
        assertFalse(shot.attempted());
        shot.start();
        assertEquals(WAITING_FOR_SPEED, shot.outcome());
        assertFalse(shot.attempted());
    }

    @Test
    public void confirmedSpinupBecomesAttemptOnlyAfterTimedFeedCompletes() {
        shot.start();
        shot.feed(false);
        assertEquals(FEEDING, shot.outcome());
        assertFalse(shot.attempted());
        shot.end(false);
        assertEquals(ATTEMPTED, shot.outcome());
        assertTrue(shot.attempted());
    }

    @Test
    public void spinupTimeoutStillFeedsAndPersistsInCompletedOutcome() {
        shot.start();
        shot.feed(true);
        assertEquals(FEEDING, shot.outcome());
        assertFalse(shot.attempted());
        shot.end(false);
        assertEquals(ATTEMPTED_SPINUP_TIMEOUT, shot.outcome());
        assertTrue(shot.attempted());
        shot.end(false);
        assertEquals(ATTEMPTED_SPINUP_TIMEOUT, shot.outcome());
    }

    @Test
    public void interruptionWhileWaitingDoesNotCountAsAttempt() {
        shot.start();
        shot.end(true);
        assertEquals(INTERRUPTED, shot.outcome());
        assertFalse(shot.attempted());
    }

    @Test
    public void interruptionDuringEitherKindOfFeedDoesNotCountAsFullBatch() {
        for (boolean timedOut : new boolean[]{false, true}) {
            shot.start();
            shot.feed(timedOut);
            shot.end(true);
            assertEquals(INTERRUPTED, shot.outcome());
            assertFalse(shot.attempted());
        }
    }

    @Test
    public void endingWithoutFeedingCannotClaimAnAttempt() {
        shot.end(false);
        assertEquals(INTERRUPTED, shot.outcome());
        shot.start();
        shot.end(false);
        assertEquals(INTERRUPTED, shot.outcome());
        assertFalse(shot.attempted());
    }

    @Test
    public void zeroTargetSkipEndsAsSkippedNotInterrupted() {
        shot.start();
        shot.skip();
        assertEquals(SKIPPED, shot.outcome());
        assertFalse(shot.attempted());
    }

    @Test
    public void skippedOutcomeIsTerminalAcrossEndCalls() {
        shot.start();
        shot.skip();
        shot.end(false);
        assertEquals(SKIPPED, shot.outcome());
        shot.end(true);
        assertEquals(SKIPPED, shot.outcome());
        assertFalse(shot.attempted());
    }

    @Test(expected = IllegalStateException.class)
    public void cannotSkipAfterFeeding() {
        shot.start();
        shot.feed(false);
        shot.skip();
    }

    @Test
    public void repeatedEndPreservesTerminalOutcomes() {
        shot.start();
        shot.feed(false);
        shot.end(false);
        shot.end(true);
        assertEquals(ATTEMPTED, shot.outcome());
        shot.start();
        shot.feed(true);
        shot.end(true);
        shot.end(false);
        assertEquals(INTERRUPTED, shot.outcome());
    }

    @Test
    public void restartClearsPreviousTimeoutAndAttempt() {
        shot.start();
        shot.feed(true);
        shot.end(false);
        shot.start();
        assertEquals(WAITING_FOR_SPEED, shot.outcome());
        assertFalse(shot.attempted());
        shot.feed(false);
        shot.end(false);
        assertEquals(ATTEMPTED, shot.outcome());
    }

    @Test(expected = IllegalStateException.class)
    public void cannotFeedBeforeStarting() {
        shot.feed(false);
    }

    @Test(expected = IllegalStateException.class)
    public void cannotFeedTwiceInOneRun() {
        shot.start();
        shot.feed(true);
        shot.feed(false);
    }
}
