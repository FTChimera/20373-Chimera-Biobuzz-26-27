package org.firstinspires.ftc.teamcode.planners.commands;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.math.Pose;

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
        assertTrue(rig.drive.follower.holdPose.x() > rig.target.x() + 4);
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

    @Test public void replacedStagingControlStopsWithoutPretendingToPark() {
        Rig rig = new Rig();
        rig.command.execute();
        rig.drive.follower.manual(0.5, 0, 0);
        assertFalse(rig.command.execute().isRunning());
        assertTrue(rig.command.failed());
        assertTrue(rig.drive.follower.idle());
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
