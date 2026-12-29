package org.firstinspires.ftc.teamcode.planners.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.rmsftc.cmd1.cmd.Command;
import org.firstinspires.ftc.teamcode.pedro.FollowerTestRig;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.FakeClock;
import org.junit.Test;

import java.util.List;

/**
 * Flower motion redesign (2026-12-28, Shlok): turn in place most of
 * the way, drive in while finishing the turn, jiggle +/-30 deg x3
 * right after driving finishes, drive back turning to the shoot
 * heading with a heading-finish gate. Deployer commanded down with
 * no stationary wait (travel overlaps turn + drive-in), fully down
 * before contact, raised only back at the shoot pose.
 */
public class FlowerMotionTest {

    @Test public void jiggleTunablesAre30DegTimes3() {
        assertEquals(30.0, Math.toDegrees(
                Constants.Values.flowerJiggleAmplitudeRad), 0.1);
        assertEquals(3, Constants.Values.flowerJiggleCount);
        assertEquals(30.0, Math.toDegrees(
                Constants.Values.flowerTurnMostRemainingRad), 0.1);
        // Exit gate is wider than the remainder (finding 5) and
        // the jiggle advance gate is half the amplitude (finding 9).
        assertEquals(38.0, Math.toDegrees(
                Constants.Values.flowerTurnMostExitGateRad), 0.1);
        assertEquals(15.0, Math.toDegrees(
                Constants.Values.flowerJiggleAdvanceToleranceRad), 0.1);
    }

    @Test public void turnMostLeaves30DegRemainder() {
        double remaining = Constants.Values.flowerTurnMostRemainingRad;
        // North flower from loading: -90 -> 90 (180 turn) leaves
        // the intermediate 30 deg short of north.
        double intermediate = DrivetrainCommands.turnMostHeading(
                -Math.PI / 2, Math.PI / 2, remaining);
        assertEquals(remaining, Math.abs(DrivetrainCommands.wrapAngle(
                Math.PI / 2 - intermediate)), 1e-9);
        // West flower from garden: 65 -> 180 leaves 150.
        assertEquals(Math.toRadians(150), DrivetrainCommands.turnMostHeading(
                Math.toRadians(65), Math.PI, remaining), 1e-4);
        // Already within the remainder: no in-place turn.
        assertEquals(0.2, DrivetrainCommands.turnMostHeading(
                0.2, 0.2 + remaining / 2, remaining), 1e-9);
        // Kotlin path-blend helper agrees with the Java command.
        assertEquals(intermediate, CommonKt.flowerTurnMostHeading(
                -Math.PI / 2, Math.PI / 2), 1e-9);
    }

    @Test public void jiggleTargetsArePlusMinusCyclesThenCenter() {
        double amp = Constants.Values.flowerJiggleAmplitudeRad;
        List<Double> targets = DrivetrainCommands.jiggleTargets(
                Math.PI / 2, amp, Constants.Values.flowerJiggleCount);
        assertEquals(7, targets.size());
        for (int cycle = 0; cycle < 3; cycle++) {
            assertEquals(Math.PI / 2 + amp, targets.get(2 * cycle), 1e-9);
            assertEquals(Math.PI / 2 - amp, targets.get(2 * cycle + 1), 1e-9);
        }
        assertEquals(Math.PI / 2, targets.get(6), 1e-9);
    }

    @Test public void turnMostEndsAtRemainderWithoutSettleWait() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        rig.pose = new Pose(58.75, 120, -Math.PI / 2);
        Command turn = new DrivetrainCommands.TurnMostCommand(
                rig.follower, Math.PI / 2,
                Constants.Values.flowerTurnMostRemainingRad,
                Constants.Values.flowerTurnMostExitGateRad,
                Constants.Timings.flowerTurnTimeoutMs, clock, "test", null);
        assertTrue(turn.execute());
        // Still 90 deg out: keep turning in place.
        rig.pose = new Pose(58.75, 120, 0);
        assertTrue(turn.execute());
        // 40 deg out: outside the 38 deg exit gate, keep turning.
        rig.pose = new Pose(58.75, 120, Math.PI / 2 - Math.toRadians(40));
        assertTrue(turn.execute());
        // 35 deg out: inside the exit gate (but still outside the
        // 30 deg remainder the old gate required overshooting) --
        // drive-in may start now, no settle/velocity gate.
        rig.pose = new Pose(58.75, 120, Math.PI / 2 - Math.toRadians(35));
        assertFalse(turn.execute());
    }

    @Test public void turnMostTimeoutDegradesToDriveIn() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        rig.pose = new Pose(0, 0, 0);
        Command turn = new DrivetrainCommands.TurnMostCommand(
                rig.follower, Math.PI,
                Constants.Values.flowerTurnMostRemainingRad,
                Constants.Values.flowerTurnMostExitGateRad,
                1000, clock, "test", null);
        assertTrue(turn.execute());
        clock.set(1_001_000_000);
        assertFalse(turn.execute());
    }

    @Test public void jiggleRunsAllSwingsAndEndsAtCenter() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        double center = Math.PI / 2;
        double amp = Constants.Values.flowerJiggleAmplitudeRad;
        rig.pose = new Pose(44, 121, center);
        Command jiggle = new DrivetrainCommands.JiggleCommand(
                rig.follower, center, amp, Constants.Values.flowerJiggleCount,
                Constants.Values.flowerHeadingGateToleranceRad,
                Constants.Values.flowerJiggleSwingTimeoutMs,
                Constants.Values.flowerJiggleMaxMs,
                clock, "test", null);
        assertTrue(jiggle.execute());
        List<Double> targets = DrivetrainCommands.jiggleTargets(
                center, amp, Constants.Values.flowerJiggleCount);
        for (int i = 0; i < targets.size(); i++) {
            rig.pose = new Pose(44, 121, targets.get(i));
            boolean running = jiggle.execute();
            if (i < targets.size() - 1) {
                assertTrue("swing " + i + " should advance, not end", running);
            } else {
                assertFalse("final center swing ends the jiggle", running);
            }
        }
        assertEquals(center, rig.pose.heading(), 1e-9);
    }

    @Test public void jiggleSwingTimeoutCannotHang() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        rig.pose = new Pose(44, 121, Math.PI / 2);
        Command jiggle = new DrivetrainCommands.JiggleCommand(
                rig.follower, Math.PI / 2,
                Constants.Values.flowerJiggleAmplitudeRad, 1,
                Constants.Values.flowerHeadingGateToleranceRad,
                100, Constants.Values.flowerJiggleMaxMs, clock, "test", null);
        assertTrue(jiggle.execute());
        // Wedged at center: each swing times out and advances.
        for (int i = 0; i < 3; i++) {
            clock.set((i + 1) * 101_000_000L);
            boolean running = jiggle.execute();
            assertEquals(i < 2, running);
        }
    }

    @Test public void jiggleTotalTimeBoundedAtMaxMs() {
        FollowerTestRig rig = new FollowerTestRig();
        FakeClock clock = new FakeClock();
        rig.pose = new Pose(44, 121, Math.PI / 2);
        Command jiggle = new DrivetrainCommands.JiggleCommand(
                rig.follower, Math.PI / 2,
                Constants.Values.flowerJiggleAmplitudeRad,
                Constants.Values.flowerJiggleCount,
                Constants.Values.flowerHeadingGateToleranceRad,
                Constants.Values.flowerJiggleSwingTimeoutMs,
                Constants.Values.flowerJiggleMaxMs,
                clock, "test", null);
        assertTrue(jiggle.execute());
        // Wedged at center the whole time: distance-scaled swing
        // timeouts (100/200/.../100 ms) advance every swing, and
        // the jiggle is done by the 1.2 s bound, not 7 x 700 ms.
        boolean running = true;
        for (int ms = 100; ms <= 1200 && running; ms += 100) {
            clock.set(ms * 1_000_000L);
            running = jiggle.execute();
        }
        assertFalse("jiggle must end within flowerJiggleMaxMs", running);
        assertEquals(1200, Constants.Values.flowerJiggleMaxMs);
    }

    @Test public void jiggleSwingTimeoutsScaleByDistanceWithinBound() {
        double center = Math.PI / 2;
        List<Double> targets = DrivetrainCommands.jiggleTargets(
                center, Constants.Values.flowerJiggleAmplitudeRad,
                Constants.Values.flowerJiggleCount);
        List<Double> timeouts = DrivetrainCommands.jiggleSwingTimeoutsMs(
                center, targets,
                Constants.Values.flowerJiggleSwingTimeoutMs,
                Constants.Values.flowerJiggleMaxMs);
        // 30/60/60/60/60/60/30 deg swings in 1200 ms.
        double[] expected = {100, 200, 200, 200, 200, 200, 100};
        double sum = 0;
        for (int i = 0; i < expected.length; i++) {
            assertEquals(expected[i], timeouts.get(i), 1.0);
            sum += timeouts.get(i);
        }
        assertTrue(sum <= Constants.Values.flowerJiggleMaxMs + 1e-9);
    }

    @Test public void headingFinishUsesTreeSettleTolerances() {
        double[] tolerances = DrivetrainCommands.treeSettleTolerances();
        assertEquals(Math.toRadians(3.0), tolerances[0], 1e-12);
        assertEquals(2.0, tolerances[1], 1e-12);
        assertEquals(Math.toRadians(5.0), tolerances[2], 1e-12);
    }
}
