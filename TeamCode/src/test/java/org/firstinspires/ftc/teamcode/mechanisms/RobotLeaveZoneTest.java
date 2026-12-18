package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

/**
 * Leave (3 points when the robot does not park): {@link Robot#moveToLeaveZone}
 * starts a straight leave path only when the robot is not parked and is
 * touching a wall. Park wins over leave, and an already-clear robot moves
 * nowhere.
 */
public class RobotLeaveZoneTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    @Test public void invalidLeavePoseIsReportedWithoutReplacingCurrentControl() {
        RecordingTelemetry telemetry = new RecordingTelemetry();
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(telemetry, AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(9, 25, 0));
            robot.follower.follow(org.firstinspires.ftc.teamcode.pedro.FollowerTestRig.path());
            long run = robot.follower.pathRunId();
            robot.autoAimerCalculator.initializeCorrectedPose(new Pose(Double.NaN, 25, 0));
            assertFalse(robot.moveToLeaveZone());
            assertTrue(robot.follower.following());
            org.junit.Assert.assertEquals(run, robot.follower.pathRunId());
            robot.telemetry.update();
            assertTrue(telemetry.latest().values().containsKey("Leave path unavailable"));
        }
    }

    @Test
    public void leaveStartsWhenNotParkedAndTouching() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(9, 25, 0));
            robot.start();
            assertTrue("Garden start touches the west wall and is not parked",
                    robot.moveToLeaveZone());
            assertTrue(robot.follower.following());
        }
    }

    @Test
    public void leaveDoesNotStartWhenParked() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            // Inside the loading zone (parked) and touching the west wall:
            // the park wins, so no leave path starts.
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(6, 108, 0));
            robot.start();
            assertTrue(robot.inParkZone());
            assertFalse(robot.isClearOfWalls());
            assertFalse(robot.moveToLeaveZone());
            assertFalse(robot.follower.following());
        }
    }

    @Test
    public void leaveAfterParkStartsInParkZoneAndKeepsPark() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            // Settled on the red Upper park pose: in the loading zone and
            // still touching by the 3 in margin (body edge 1.5 in out).
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(10, 111.5, 0));
            robot.start();
            assertTrue(robot.inParkZone());
            assertFalse(robot.isClearOfWalls());
            // The plain leave refuses (park wins); the after-park leave
            // must take effect anyway.
            assertFalse(robot.moveToLeaveZone());
            assertTrue(robot.moveToLeaveZoneAfterPark());
            assertTrue(robot.follower.following());
            for (int i = 0; i < 500 && robot.follower.following(); i++) {
                rig.advance(0.02);
                simulation.clock.add(20_000_000);
                robot.update();
            }
            assertFalse("Leave path must finish", robot.follower.following());
            for (int i = 0; i < 250
                    && robot.getVelocity().toVector2D().magnitude() > 2; i++) {
                rig.advance(0.02);
                simulation.clock.add(20_000_000);
                robot.update();
            }
            assertTrue("Robot must end clear of the walls", robot.isClearOfWalls());
            assertTrue("Leave must not give up PARK: still in the zone at "
                    + robot.getPose(), robot.inParkZone());
        }
    }

    @Test
    public void leaveDoesNotStartWhenAlreadyClear() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(72, 72, 0));
            robot.start();
            assertFalse(robot.inParkZone());
            assertTrue(robot.isClearOfWalls());
            assertFalse(robot.moveToLeaveZone());
            assertFalse(robot.follower.following());
        }
    }

    @Test
    public void leaveDrivesTheRobotClearOfTheWall() {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(9, 25, 0));
            robot.start();
            assertTrue(robot.moveToLeaveZone());
            for (int i = 0; i < 500 && robot.follower.following(); i++) {
                rig.advance(0.02);
                simulation.clock.add(20_000_000);
                robot.update();
            }
            assertFalse("Leave path must finish", robot.follower.following());
            // Float mode: no endpoint hold, so the chassis coasts past the
            // target and stops on friction. Judge it stopped and clear,
            // not on the target pose — the leave only needs clear of the
            // wall, and the coast carries it well past the target.
            for (int i = 0; i < 250
                    && robot.getVelocity().toVector2D().magnitude() > 2; i++) {
                rig.advance(0.02);
                simulation.clock.add(20_000_000);
                robot.update();
            }
            assertTrue("Robot must stop after coasting",
                    robot.getVelocity().toVector2D().magnitude() <= 2);
            assertTrue("Robot must end clear of the walls", robot.isClearOfWalls());
            assertTrue("Robot must have moved away from the wall: " + robot.getPose(),
                    robot.getPose().x() > 11.5);
        }
    }
}
