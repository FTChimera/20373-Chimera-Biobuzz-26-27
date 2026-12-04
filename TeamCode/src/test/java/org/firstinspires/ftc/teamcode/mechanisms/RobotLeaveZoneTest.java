package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertEquals;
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
            // The short path finishes while the chassis is still moving, so
            // it overshoots and the endpoint hold pulls it back: judge the
            // pose only once it is near the target and settled, not at the
            // turnaround point where the velocity briefly dips near zero.
            Pose target = new Pose(11.5, 25, 0);
            for (int i = 0; i < 250
                    && (robot.getPose().distance(target) > 0.5
                    || robot.getVelocity().toVector2D().magnitude() > 2); i++) {
                rig.advance(0.02);
                simulation.clock.add(20_000_000);
                robot.update();
            }
            assertTrue("Robot must end clear of the walls", robot.isClearOfWalls());
            assertEquals("Leave target is the nearest clear centre (11.5, 25): " + robot.getPose(),
                    11.5, robot.getPose().x(), 1.0);
            assertEquals(25, robot.getPose().y(), 1.0);
        }
    }
}
