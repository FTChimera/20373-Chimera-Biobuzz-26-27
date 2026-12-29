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

    @Test public void parkingDiagnosticDoesNotCancelStagingOrTreatOverlapAsArrival() throws Exception {
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        Pose target = org.firstinspires.ftc.teamcode.planners.Constants.ParkPoses
                .poseFor(ParkPosition.UPPER, AllianceColor.RED);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS,
                    new Pose(target.x(), target.y(), target.heading() + Math.PI / 2));
            robot.start();
            org.firstinspires.ftc.teamcode.robotDev.drivetrain.ParkingTest diagnostic =
                    new org.firstinspires.ftc.teamcode.robotDev.drivetrain.ParkingTest();
            java.lang.reflect.Field robotField = diagnostic.getClass().getDeclaredField("robot");
            robotField.setAccessible(true);
            robotField.set(diagnostic, robot);
            java.lang.reflect.Field timer = diagnostic.getClass().getDeclaredField("parkTimer");
            timer.setAccessible(true);
            timer.set(diagnostic, new org.firstinspires.ftc.teamcode.util.Timer(
                    java.util.concurrent.TimeUnit.SECONDS, simulation.clock));
            java.lang.reflect.Field state = diagnostic.getClass().getDeclaredField("parkState");
            state.setAccessible(true);
            java.lang.reflect.Method request = diagnostic.getClass().getDeclaredMethod("requestParking", String.class);
            request.setAccessible(true);
            java.lang.reflect.Method evaluate = diagnostic.getClass().getDeclaredMethod("evaluateParkingProgress");
            evaluate.setAccessible(true);
            request.invoke(diagnostic, "test");
            assertTrue("The diagnostic must retain the clearance hold", robot.follower.holding());
            assertEquals("FOLLOWING", state.get(diagnostic).toString());
            for (int tick = 0; tick < 1000 && state.get(diagnostic).toString().equals("FOLLOWING"); tick++) {
                simulation.clock.add(20_000_000);
                rig.advance(0.02);
                robot.update();
                evaluate.invoke(diagnostic);
            }
            assertEquals("ARRIVED", state.get(diagnostic).toString());
            assertTrue(robot.settledAtSelectedParkPose());
        }
    }

    @Test
    public void parkPathAvailableBuildsRouteWithoutTakingControl() {
        // Finding 2 pre-cancel check: from the west flower pose
        // (inside the inflated flower footprint) a park route
        // exists via escape routing; from inside a hive base it
        // does not. The check itself must not drive.
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(16.044, 40.0, Math.PI));
            assertTrue(robot.parkPathAvailable());
            assertFalse(robot.follower.following());
            rig.localizer.setPose(new Pose(46.75, 72.0, 0.0));
            assertFalse(robot.parkPathAvailable());
        }
    }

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
    public void testModeNeverTimeParksPastThirtySeconds() throws Exception {
        // PathPlannerTestSim, 2026-12-29: "still goes to park after
        // 30 secs, bug as robotMode is test". TEST must never park
        // on elapsed time, at 30 s or any later time; AUTONOMOUS at
        // the same pose/time does (playoffsAutoParksFromGardenShootPose).
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.TEST,
                    new Pose(40.0, 10.0, Math.toRadians(65.0)));
            robot.start();
            simulation.clock.add(31_000_000_000L); // past the 30 s match clock
            assertFalse("TEST must not time-park at 31 s", robot.shouldPark());
            simulation.clock.add(60_000_000_000L); // 91 s elapsed
            assertFalse("TEST must not time-park at 91 s", robot.shouldPark());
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

    @Test public void stagedParkEstimateIncludesBothStopsTheTurnAndMeasuredDwells() {
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        // Start on the selected park pose turned 90 degrees from its
        // heading, so parking stages out to the turning-clearance radius
        // and back: each leg is that radius minus the target's x.
        Pose target = org.firstinspires.ftc.teamcode.planners.Constants.ParkPoses
                .poseFor(ParkPosition.UPPER, AllianceColor.RED);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS,
                    new Pose(target.x(), target.y(), target.heading() + Math.PI / 2));
            robot.start();
            simulation.clock.add(26_000_000_000L);
            double distance = Math.hypot(17, 17) / 2
                    + org.firstinspires.ftc.teamcode.planners.Constants.Field.TRANSIT_CLEARANCE_INCHES
                    - target.x();
            double outbound = 2 * Math.sqrt(distance / Constants.FORESIGHT_CONFIG.naturalStrafeDeceleration.get());
            double inbound = 2 * Math.sqrt(distance / Constants.FORESIGHT_CONFIG.naturalForwardDeceleration.get());
            double turn = (Math.PI / 2) / (Constants.FORESIGHT_CONFIG.maxPathSpeed.get()
                    * Constants.FORESIGHT_CONFIG.maxAchievableForwardVelocity.get() / 17);
            double expected = outbound + inbound + turn
                    + 2 * org.firstinspires.ftc.teamcode.planners.Constants.Robot.Park.SETTLE_DWELL_MS / 1000
                    + org.firstinspires.ftc.teamcode.planners.Constants.Robot.AutoPark.SAFETY_SEC;
            assertEquals(expected, robot.parkTimeEstimateSeconds(), 1e-6);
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
        // on (10, 90.5) can only come from the stored position.
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.LOWER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(58.75, 120, -Math.PI / 2));
            assertTrue(robot.moveToParkZone());
            Pose end = Pose.fromPedro(robot.follower.currentPath().endPose());
            assertEquals(10.0, end.x(), 1e-9);
            assertEquals(90.5, end.y(), 1e-9);
        }
    }

    @Test
    public void parkingPhysicallySettlesAtBothTargetsInBothAlliances() {
        for (AllianceColor color : new AllianceColor[]{AllianceColor.RED, AllianceColor.BLUE}) {
            for (ParkPosition position : ParkPosition.values()) {
                OpModeStorage.parkPosition.set(position);
                Pose target = org.firstinspires.ftc.teamcode.planners.Constants.ParkPoses.poseFor(position, color);
                for (int nearTarget = 0; nearTarget < 3; nearTarget++) {
                    Pose start = nearTarget > 0
                            ? new Pose(target.x() + (nearTarget == 2 ? (color.isRed() ? 0.2 : -0.2) : 0),
                            target.y() + (nearTarget == 2 ? 0.3 : 0), target.heading() + Math.PI / 2)
                            : (color.isRed() ? new Pose(58.75, 120, -Math.PI / 2)
                                    : new Pose(82.75, 21.5, Math.PI / 2));
                    try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
                        Robot robot = rig.createRobot(new RecordingTelemetry(), color,
                                RobotMode.AUTONOMOUS, start);
                        robot.start();
                        assertTrue("Park must start from " + start, robot.moveToParkZone());
                        for (int tick = 0; tick < 1000; tick++) {
                            simulation.clock.add(20_000_000);
                            rig.advance(0.02);
                            robot.update();
                            if (robot.atSelectedParkPose()
                                    && robot.getVelocity().linSpeed() <= 2) break;
                        }
                        assertTrue(color + " " + position + " from " + start
                                + " stopped at " + robot.getPose(), robot.atSelectedParkPose());
                        assertTrue(robot.getVelocity().linSpeed() <= 2);
                    }
                }
            }
        }
    }
}
