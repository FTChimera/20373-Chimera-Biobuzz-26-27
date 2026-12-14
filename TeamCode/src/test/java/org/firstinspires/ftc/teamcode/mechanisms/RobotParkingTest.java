package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.Paths;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

public class RobotParkingTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    @Test
    public void automaticParkingBeginsWhenEstimateReachesTimeRemaining() {
        assertTrue(Robot.shouldAutomaticallyPark(4.25, 4.25));
        assertTrue(Robot.shouldAutomaticallyPark(3.0, 4.25));
    }

    @Test
    public void automaticParkingDoesNotStartBeforeEstimate() {
        assertFalse(Robot.shouldAutomaticallyPark(4.26, 4.25));
    }

    @Test
    public void automaticParkingStopsAtMatchEnd() {
        assertFalse(Robot.shouldAutomaticallyPark(0.0, 4.25));
    }

    @Test
    public void straightPathEstimateUsesTrapezoidalProfilePlusSafety() {
        Robot.ParkTimeEstimate estimate = Robot.estimateParkPath(
                Paths.line(new Pose(0, 0, 0), new Pose(100, 0, 0)).constant(0),
                80.0, 60.0, 20.0, 20.0, 5.0, 0.0);

        assertEquals(100.0, estimate.distanceInches, 1e-9);
        assertEquals(0.0, estimate.headingChangeRadians, 1e-9);
        // Triangular profile: peak sqrt(20 * 100) in/s, up and back down.
        assertEquals(2.0 * Math.sqrt(2000.0) / 20.0,
                estimate.translationalSeconds, 1e-9);
        assertEquals(estimate.translationalSeconds + 0.7, estimate.seconds, 1e-9);
    }

    @Test
    public void headingHeavyPathEstimateTracksHeadingInterpolation() {
        Robot.ParkTimeEstimate estimate = Robot.estimateParkPath(
                Paths.line(new Pose(0, 0, 0), new Pose(10, 0, Math.PI))
                        .linear(0.0, Math.PI),
                80.0, 60.0, 20.0, 20.0, 1.0, 0.0);

        assertEquals(Math.PI, estimate.headingChangeRadians, 1e-6);
        assertEquals(Math.PI, estimate.rotationalSeconds, 1e-6);
        assertTrue(estimate.rotationalSeconds > estimate.translationalSeconds);
        assertEquals(estimate.rotationalSeconds + 0.7, estimate.seconds, 1e-6);
    }

    @Test
    public void currentSpeedTowardParkShortensTrapezoidalProfile() {
        double fromRest = Robot.trapezoidalSeconds(100.0, 80.0, 20.0, 0.0);
        double alreadyMoving = Robot.trapezoidalSeconds(100.0, 80.0, 20.0, 40.0);
        assertTrue(alreadyMoving < fromRest);
    }

    @Test
    public void playoffsAutoParksFromGardenShootPose() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.matchMode.set(MatchMode.PLAYOFFS);
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS,
                    new Pose(40.0, 10.0, Math.toRadians(65.0)));
            robot.start();
            simulation.clock.add(20_000_000_000L); // 10 s remaining
            assertFalse(robot.shouldPark());
            simulation.clock.add(6_000_000_000L); // 4 s remaining
            assertTrue(robot.shouldPark());
        }
    }

    @Test
    public void estimateFallsBackWhenVelocityConfigIsInvalid() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        double previous = Constants.FORESIGHT_CONFIG.maxAchievableForwardVelocity.get();
        Constants.FORESIGHT_CONFIG.maxAchievableForwardVelocity.set(0.0);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS,
                    new Pose(40.0, 10.0, Math.toRadians(65.0)));
            robot.start();
            simulation.clock.add(26_000_000_000L);
            assertEquals(5.0, robot.parkTimeEstimateSeconds(), 1e-9);
        } finally {
            Constants.FORESIGHT_CONFIG.maxAchievableForwardVelocity.set(previous);
        }
    }

    @Test
    public void feedingSignalFollowsTransferMode() throws Exception {
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(40.0, 10.0, 0.0));
            assertFalse(robot.isFeeding());
            robot.transfer.shootAll();
            assertTrue(robot.isFeeding());
            robot.transfer.slow();
            assertTrue(robot.isFeeding());
            robot.transfer.stop();
            assertFalse(robot.isFeeding());
            robot.transfer.reverse();
            assertFalse(robot.isFeeding());
        }
    }

    @Test
    public void overlappingZoneIsNotArrivalAndParkDrivesToPose() throws Exception {
        // Centre (16, 111.5): the 17 in body spans x 7.5..24.5, so it
        // overlaps the red loading zone (x 0..12) while sitting 7.5 in
        // east of the Upper pose. Overlap must not count as parked:
        // moveToParkZone has to drive to (10, 111.5), not hold here.
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.TELEOP, new Pose(16.0, 111.5, 0.0));
            assertTrue(robot.inParkZone());
            assertFalse(robot.atSelectedParkPose());
            assertTrue(robot.moveToParkZone());
            assertTrue(robot.follower.following());
            Pose end = Pose.fromPedro(robot.follower.currentPath().endPose());
            assertEquals(10.0, end.x(), 1e-9);
            assertEquals(111.5, end.y(), 1e-9);
        }
    }

    @Test
    public void atSelectedParkPoseOnlyOnThePose() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.TELEOP, new Pose(10.0, 111.5, 0.0));
            assertTrue(robot.atSelectedParkPose());
            assertTrue(robot.moveToParkZone());
            assertTrue(robot.follower.holding());
        }
    }

    @Test
    public void moveToParkZoneTargetsSelectedParkPosition() throws Exception {
        // LOWER proves selection: the default is UPPER, so a path ending
        // on (10, 104.5) can only come from the stored position.
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.LOWER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(58.75, 120, -Math.PI / 2));
            assertTrue(robot.moveToParkZone());
            Pose end = Pose.fromPedro(robot.follower.currentPath().endPose());
            assertEquals(10.0, end.x(), 1e-9);
            assertEquals(104.5, end.y(), 1e-9);
        }
    }
}
