package org.firstinspires.ftc.teamcode.planners.commands;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.math.Pose;
import com.rmsftc.utils.math.units.NumericalValue;
import com.rmsftc.utils.math.units.basic.TimeUnit;

import org.firstinspires.ftc.teamcode.pedro.FollowerTestRig;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import org.firstinspires.ftc.teamcode.util.FakeClock;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.*;

public class ParkingCommandTest {
    private static final long MS = 1_000_000;

    private static final class Rig {
        final FollowerTestRig drive = new FollowerTestRig();
        final FakeClock clock = new FakeClock();
        final List<String> warnings = new ArrayList<>();
        final Pose target = Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED);
        final ParkingCommand command = new ParkingCommand(drive.follower,
                new Field(AllianceColor.RED, 17, 17), target, clock, warnings::add);

        Rig() {
            drive.pose = new Pose(target.x(), target.y(), Math.PI / 2);
        }

        void settleHold() {
            drive.pose = drive.follower.holdPose;
            drive.follower.update(0.02);
            assertTrue(command.execute().isRunning());
            clock.add((long) Constants.Robot.Park.SETTLE_DWELL_MS * MS);
            drive.follower.update(0.02);
            command.execute();
        }
    }

    @Test public void wrongHeadingAtTheTargetMovesClearBeforeTurningAndApproaching() {
        Rig rig = new Rig();
        assertTrue(rig.command.execute().isRunning());
        assertTrue(rig.drive.follower.holding());
        assertEquals(Math.PI / 2, rig.drive.follower.holdPose.heading(), 1e-9);
        // Staging insets the centre one turning-clearance radius (half the
        // 17x17 body diagonal plus transit clearance) from the west wall,
        // east of the park target, at the target's y: clear to turn, then
        // straight back in. Derived, not pinned to the target's x.
        double clearanceRadius = Math.hypot(17, 17) / 2
                + Constants.Field.TRANSIT_CLEARANCE_INCHES;
        assertEquals(clearanceRadius, rig.drive.follower.holdPose.x(), 1e-9);
        assertTrue(rig.drive.follower.holdPose.x() > rig.target.x());
        assertEquals(rig.target.y(), rig.drive.follower.holdPose.y(), 1e-9);
        rig.settleHold();
        assertTrue(rig.drive.follower.holding());
        assertEquals(0, rig.drive.follower.holdPose.heading(), 1e-9);
        rig.settleHold();
        assertTrue(rig.drive.follower.following());
        assertEquals(rig.target.x(), rig.drive.follower.currentPath().endPose().x(), 1e-9);
        assertEquals(0, rig.drive.follower.currentPath().endPose().heading(), 1e-9);
        assertFalse(rig.command.failed());
    }

    @Test public void aStalledClearanceMoveTimesOutWithoutStartingTheReturn() {
        Rig rig = new Rig();
        rig.command.execute();
        rig.clock.add((long) Constants.Robot.Park.CLEARANCE_TIMEOUT_MS * MS);
        assertFalse(rig.command.execute().isRunning());
        assertTrue(rig.command.failed());
        assertTrue(rig.drive.follower.idle());
        assertFalse(rig.warnings.isEmpty());
    }

    @Test public void replacedStagingControlSurvivesAbortWithoutPretendingToPark() {
        Rig rig = new Rig();
        rig.command.execute();
        rig.drive.follower.manual(0.5, 0, 0);
        assertFalse(rig.command.execute().isRunning());
        assertTrue(rig.command.failed());
        // The replacement owner (manual drive) must not be stopped by the
        // park aborting over losing the follower.
        assertTrue(rig.drive.follower.manual());
        assertFalse(rig.warnings.isEmpty());
    }

    @Test public void replacementHoldDuringStagingSurvivesAbort() {
        Rig rig = new Rig();
        rig.command.execute();
        Pose replacement = new Pose(48, 72, 0);
        rig.drive.follower.hold(replacement);
        assertFalse(rig.command.execute().isRunning());
        assertTrue(rig.command.failed());
        assertTrue(rig.drive.follower.holding());
        assertSame(replacement, rig.drive.follower.holdPose);
    }

    @Test public void replacementPathDuringApproachSurvivesAbort() {
        Rig rig = new Rig();
        rig.command.execute();
        rig.settleHold();
        rig.settleHold();
        assertTrue(rig.drive.follower.following());
        rig.drive.follower.follow(FollowerTestRig.path());
        long replacementRun = rig.drive.follower.pathRunId();
        assertFalse(rig.command.execute().isRunning());
        assertTrue(rig.command.failed());
        assertTrue(rig.drive.follower.following());
        assertEquals(replacementRun, rig.drive.follower.pathRunId());
    }

    @Test public void startFailureAfterTakingStagingHoldStopsTheFollower() {
        // The clock is read after the staging hold starts, so a clock
        // failure is a start failure after parking took ownership: the
        // partial staging hold must not keep running.
        FollowerTestRig drive = new FollowerTestRig();
        Pose target = Constants.ParkPoses.poseFor(ParkPosition.UPPER, AllianceColor.RED);
        drive.pose = new Pose(target.x(), target.y(), Math.PI / 2);
        Clock brokenClock = new Clock() {
            @Override public NumericalValue<TimeUnit> get() {
                throw new IllegalStateException("clock unavailable");
            }

            @Override public long nowNanos() {
                throw new IllegalStateException("clock unavailable");
            }
        };
        List<String> warnings = new ArrayList<>();
        ParkingCommand command = new ParkingCommand(drive.follower,
                new Field(AllianceColor.RED, 17, 17), target, brokenClock, warnings::add);
        assertFalse(command.execute().isRunning());
        assertTrue(command.failed());
        assertTrue(drive.follower.idle());
        assertFalse(warnings.isEmpty());
    }

    @Test public void cancellationDuringStagingStopsImmediately() {
        Rig rig = new Rig();
        rig.command.execute();
        rig.command.invalidate();
        assertTrue(rig.drive.follower.idle());
    }

    @Test public void anAlreadyParkedRobotHoldsInsteadOfMovingOutAgain() {
        Rig rig = new Rig();
        rig.drive.pose = rig.target;
        assertFalse(rig.command.execute().isRunning());
        assertTrue(rig.drive.follower.holding());
        assertEquals(rig.target.x(), rig.drive.follower.holdPose.x(), 0);
        assertFalse(rig.command.failed());
    }

    @Test public void unavailableGeometryReportsFailureAndDoesNotReplaceAnExistingPath() {
        Rig rig = new Rig();
        rig.drive.pose = new Pose(48, 72, 0);
        rig.drive.follower.follow(FollowerTestRig.path());
        long run = rig.drive.follower.pathRunId();
        assertFalse(rig.command.execute().isRunning());
        assertTrue(rig.command.failed());
        assertFalse(rig.warnings.isEmpty());
        assertTrue(rig.drive.follower.following());
        assertEquals(run, rig.drive.follower.pathRunId());
    }
}
