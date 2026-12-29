package org.firstinspires.ftc.teamcode.planners.commands;

import static org.junit.Assert.*;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import org.firstinspires.ftc.teamcode.pedro.FollowerTestRig;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.util.FakeClock;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

public class DrivetrainCommandsTest {
    @Test public void turnDoesNotTrustStaleBusyOrCompleteBeforeMeasurementUpdate() {
        FollowerTestRig rig = new FollowerTestRig();
        Command turn = DrivetrainCommands.turnToHeading(rig.follower, 1);
        assertTrue(turn.execute());
        assertEquals(1, rig.resets);
        rig.busy = false; // Includes Foresight's internal 100 ms timeout.
        rig.follower.update(.2);
        assertTrue(turn.execute());
        rig.pose = new Pose(0, 0, 1);
        rig.velocity = new Velocity(0, 0, 1);
        assertTrue(turn.execute());
        rig.velocity = new Velocity(1, 0, 0);
        assertTrue(turn.execute());
        rig.velocity = Velocity.zero();
        assertFalse(turn.execute());
        assertTrue(rig.follower.holding());
    }

    @Test public void boundedTurnStopsAndContinuesSequenceAfterTimeout() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        AtomicInteger next = new AtomicInteger();
        Command turn = new DrivetrainCommands.TurnCommand(rig.follower, 1, 1000,
                new double[]{.01, .1, .1}, clock);
        Command sequence = Commands.sequence(turn, Commands.runOnce(next::incrementAndGet));
        assertTrue(sequence.execute());
        clock.set(1_001_000_000);
        // Timeout degrades: the turn completes (stopped), the sequence
        // continues from the actual heading instead of throwing.
        assertFalse(sequence.execute());
        assertTrue(rig.follower.idle());
        assertEquals(1, rig.stops);
        assertEquals(1, next.get());
    }

    @Test public void progressWaitsForUpdateAndCallbackCanBeReused() {
        FollowerTestRig rig = new FollowerTestRig();
        AtomicInteger calls = new AtomicInteger();
        Command parallel = Commands.parallel(
                DrivetrainCommands.follow(rig.follower, FollowerTestRig::path),
                DrivetrainCommands.runAtCompletion(rig.follower, .5, calls::incrementAndGet));
        for (int run = 1; run <= 2; run++) {
            assertTrue(parallel.execute());
            assertEquals(run - 1, calls.get());
            rig.progress = .7;
            rig.follower.update(.02);
            assertTrue(parallel.execute());
            assertEquals(run, calls.get());
            rig.atEnd = true;
            rig.follower.update(.02);
            assertFalse(parallel.execute());
        }
    }

    @Test public void missedCallbackDoesNotHangParallelAfterApproachTimeout() {
        FollowerTestRig rig = new FollowerTestRig();
        AtomicInteger calls = new AtomicInteger();
        Command parallel = Commands.parallel(
                DrivetrainCommands.followWithTimeout(rig.follower, FollowerTestRig::path, 0),
                DrivetrainCommands.runAtCompletion(rig.follower, .9, calls::incrementAndGet));
        assertFalse(parallel.execute());
        assertEquals(0, calls.get());
        assertTrue(rig.follower.idle());
    }

    @Test public void externalTimeoutDecoratorAlsoStopsAndReleasesMissedCallback() {
        FollowerTestRig rig = new FollowerTestRig();
        Command parallel = Commands.parallel(
                DrivetrainCommands.follow(rig.follower, FollowerTestRig::path).withTimeout(0),
                DrivetrainCommands.runAtCompletion(rig.follower, .9, () -> fail("Missed threshold")));
        assertFalse(parallel.execute());
        assertTrue(rig.follower.idle());
        assertEquals(1, rig.stops);
    }

    @Test public void followTimeoutIsLatchedWithLabelPoseAndTarget() {
        FollowerTestRig rig = new FollowerTestRig();
        List<String> latched = new ArrayList<>();
        Command follow = new DrivetrainCommands.FollowCommand(rig.follower,
                FollowerTestRig::path, 0, 0, false, false, null,
                new FakeClock(), "Garden leg", latched::add);
        assertFalse(follow.execute());
        assertEquals(1, latched.size());
        assertTrue(latched.get(0), latched.get(0).contains("Garden leg"));
        assertTrue(latched.get(0), latched.get(0).contains("timed out after 0 ms"));
    }

    @Test public void normalCompletionDoesNotLatchTimeout() {
        FollowerTestRig rig = new FollowerTestRig();
        List<String> latched = new ArrayList<>();
        Command follow = new DrivetrainCommands.FollowCommand(rig.follower,
                FollowerTestRig::path, 60_000, 0, false, false, null,
                new FakeClock(), "Garden leg", latched::add);
        assertTrue(follow.execute());
        rig.atEnd = true;
        rig.follower.update(.02);
        assertFalse(follow.execute());
        assertTrue(latched.isEmpty());
    }

    @Test public void intakeKeepsPushingThroughTimeoutAndDwellThenStops() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        Command intake = DrivetrainCommands.followForIntake(
                rig.follower, FollowerTestRig::path, 100, 200, clock);
        assertTrue(intake.execute());
        clock.set(100_000_000);
        assertTrue(intake.execute());
        assertTrue(rig.follower.following());
        clock.set(299_000_000);
        assertTrue(intake.execute());
        clock.set(300_000_000);
        assertFalse(intake.execute());
        assertTrue(rig.follower.idle());
        assertEquals(1, rig.stops);
    }

    @Test public void intakeCancellationDuringDwellStopsImmediately() {
        FollowerTestRig rig = new FollowerTestRig();
        Command intake = DrivetrainCommands.followForIntake(
                rig.follower, FollowerTestRig::path, 0, 200);
        assertTrue(intake.execute());
        intake.invalidate();
        assertEquals(1, rig.stops);
        assertTrue(rig.follower.idle());
    }

    @Test public void intakeWithZeroDwellStillStopsAtNaturalCompletion() {
        FollowerTestRig rig = new FollowerTestRig();
        Command intake = DrivetrainCommands.followForIntake(
                rig.follower, FollowerTestRig::path, 1000, 0);
        assertTrue(intake.execute());
        rig.progress = 1;
        rig.atEnd = true;
        rig.follower.update(.02);
        assertFalse(intake.execute());
        assertTrue(rig.follower.idle());
    }

    @Test public void flowerDwellWaitsForHeadingGate() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        Command intake = new DrivetrainCommands.FollowCommand(rig.follower,
                FollowerTestRig::path, 1000, 200, true, false, null,
                clock, "flower", null, null, 1.0, 0, 0.1746);
        assertTrue(intake.execute());
        // At parametric end but heading 57 deg off the flower
        // heading: dwell must not start yet.
        rig.progress = 1;
        rig.atEnd = true;
        rig.pose = new Pose(10, 0, 1.0);
        rig.follower.update(.02);
        clock.set(500_000_000);
        assertTrue("dwell blocked by heading gate", intake.execute());
        // Heading arrives within tolerance: dwell starts, runs its
        // full 200 ms from there.
        rig.pose = new Pose(10, 0, 0.1);
        rig.follower.update(.02);
        assertTrue(intake.execute());
        clock.set(699_000_000);
        assertTrue(intake.execute());
        clock.set(700_000_000);
        assertFalse(intake.execute());
    }

    @Test public void flowerDwellHeadingGateBoundedByTimeout() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        Command intake = new DrivetrainCommands.FollowCommand(rig.follower,
                FollowerTestRig::path, 100, 200, true, false, null,
                clock, "flower", null, null, 1.0, 0, 0.1746);
        assertTrue(intake.execute());
        rig.progress = 1;
        rig.atEnd = true;
        rig.pose = new Pose(10, 0, 1.0);
        rig.follower.update(.02);
        // Timeout overrides the gate: dwell starts anyway.
        clock.set(100_000_000);
        assertTrue(intake.execute());
        clock.set(300_000_000);
        assertFalse(intake.execute());
    }

    @Test public void strictPathRejectsParametricEndUntilPoseAndBothVelocitiesSettle() {
        FollowerTestRig rig = new FollowerTestRig();
        Command path = DrivetrainCommands.followSettledWithTimeout(
                rig.follower, FollowerTestRig::path, 1000);
        assertTrue(path.execute());
        rig.finishSegment = true;
        rig.follower.update(.02);
        assertTrue(path.execute());
        rig.pose = new Pose(10, 0, .5);
        rig.follower.update(.02);
        assertTrue(path.execute());
        rig.pose = new Pose(10, 0, 0);
        rig.velocity = new Velocity(0, 0, 1);
        assertTrue(path.execute());
        rig.velocity = Velocity.zero();
        assertFalse(path.execute());
    }

    @Test public void strictPathTimeoutStopsAndContinuesSequence() {
        FollowerTestRig rig = new FollowerTestRig();
        AtomicInteger next = new AtomicInteger();
        Command sequence = Commands.sequence(
                DrivetrainCommands.followSettledWithTimeout(rig.follower, FollowerTestRig::path, 0),
                Commands.runOnce(next::incrementAndGet));
        // Timeout degrades: the path command completes (stopped), the
        // sequence continues instead of throwing.
        assertFalse(sequence.execute());
        assertEquals(1, next.get());
        assertTrue(rig.follower.idle());
    }

    @Test public void strictPathHandlesConfiguredNoHoldEnd() {
        FollowerTestRig rig = new FollowerTestRig();
        rig.follower.holdEnd.set(false);
        Command path = DrivetrainCommands.followSettledWithTimeout(
                rig.follower, FollowerTestRig::path, 1000);
        assertTrue(path.execute());
        rig.finishSegment = true;
        rig.follower.update(.02);
        rig.follower.update(.02);
        assertTrue(rig.follower.idle());
        assertTrue(path.execute());
        assertTrue(rig.follower.holding());
        rig.pose = new Pose(10, 0, 0);
        rig.follower.update(.02);
        assertFalse(path.execute());
    }

    @Test public void ordinaryFollowPreservesConfiguredNoHoldEnd() {
        FollowerTestRig rig = new FollowerTestRig();
        rig.follower.holdEnd.set(false);
        Command path = DrivetrainCommands.follow(rig.follower, FollowerTestRig::path);
        assertTrue(path.execute());
        rig.finishSegment = true;
        rig.follower.update(.02);
        assertFalse(path.execute());
        rig.follower.update(.02);
        assertTrue(rig.follower.idle());
    }

    @Test public void cancellationStopsTurnAndFollowWithoutAnotherFollowerUpdate() {
        FollowerTestRig rig = new FollowerTestRig();
        Command turn = DrivetrainCommands.turnToHeading(rig.follower, 1);
        turn.execute();
        turn.invalidate();
        assertEquals(1, rig.stops);
        Command path = DrivetrainCommands.follow(rig.follower, FollowerTestRig::path);
        path.execute();
        path.invalidate();
        assertEquals(2, rig.stops);
    }

    @Test public void invalidThresholdsDurationsAndTolerancesFailExplicitly() {
        FollowerTestRig rig = new FollowerTestRig();
        assertThrows(IllegalArgumentException.class,
                () -> DrivetrainCommands.runAtCompletion(rig.follower, Double.NaN, () -> {}));
        assertThrows(IllegalArgumentException.class,
                () -> DrivetrainCommands.followWithTimeout(rig.follower, FollowerTestRig::path, -1));
        assertThrows(IllegalArgumentException.class,
                () -> DrivetrainCommands.turnToHeadingWithTimeout(rig.follower, 0, Double.NaN));
        assertThrows(IllegalArgumentException.class,
                () -> DrivetrainCommands.followSettledWithTimeout(
                        rig.follower, FollowerTestRig::path, 1000, -1, .1, .1, .1));
    }
}
