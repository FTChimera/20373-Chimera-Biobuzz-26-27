package org.firstinspires.ftc.teamcode.util.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.game.BallFollowController.Config;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController.Output;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController.State;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController.StopReason;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Ball follow v2: IntakeBallPath most-balls planning, no manual
 * turn servo (follower handles heading), stop at pose, deployer up.
 * Legacy planning fixtures opt into calibration and wider limits; default
 * configuration must never start motion.
 */
public class BallFollowControllerTest {
    private static final double EPS = 1e-9;
    private static final Pose ORIGIN = new Pose(70.75, 70.75, 0.0);

    private static BallDetection pollen(double conf, double area, double tx) {
        return new BallDetection(conf, area, tx, 0.0, "yellow_pollen");
    }

    private static BallFollowController controller() {
        return new BallFollowController(calibratedConfig());
    }

    private static Config calibratedConfig() {
        Config config = new Config();
        config.reachedToleranceInches = 2.0;
        config.timeoutSeconds = 20.0;
        config.path.distanceCalibrated = true;
        config.path.areaDistanceScale = 18.0;
        config.path.minTargetArea = 0.15;
        config.path.maxForwardDistanceInches = 48.0;
        config.path.maxLateralOffsetInches = 10.0;
        config.path.numBalls = 4;
        return config;
    }

    private static Output searching(BallFollowController c, List<BallDetection> d) {
        return c.update(d, ORIGIN, 1.0, false, false, Double.NaN);
    }

    @Test
    public void noBallsSitsStillIntakeOffDeployerUp() {
        Output out = searching(controller(), Collections.emptyList());
        assertEquals(State.SEARCHING, out.state);
        assertFalse(out.intakeOn);
        assertTrue(out.deployerUp);
        assertNull(out.startPath);
    }

    @Test
    public void visibleBallOutsideGatesSitsStillNoManualTurn() {
        // Area 2% is below v1 minTargetArea 15%: no path, no servo.
        Output out = searching(controller(),
                Collections.singletonList(pollen(90, 2.0, 10.0)));
        assertEquals(State.SEARCHING, out.state);
        assertNull(out.startPath);
        assertFalse(out.intakeOn);
        assertTrue(out.deployerUp);
    }

    @Test
    public void plansPathThroughMostBallsNotSingleBest() {
        List<BallDetection> detections = Arrays.asList(
                pollen(90, 36.0, 0.0),
                pollen(90, 25.0, 0.0),
                pollen(90, 20.25, 0.0),
                pollen(99, 40.0, 15.0));
        Output out = searching(controller(), detections);
        assertEquals(State.FOLLOWING, out.state);
        assertNotNull(out.startPath);
        assertTrue("path should collect multiple balls, got " + out.plannedBalls,
                out.plannedBalls >= 3);
        assertTrue(out.intakeOn);
        assertTrue(out.deployerUp);
        assertNotNull(out.endPose);
    }

    @Test
    public void wrongClassIgnored() {
        Output out = searching(controller(), Collections.singletonList(
                new BallDetection(99, 40.0, 0.0, 0.0, "red_nectar")));
        assertEquals(State.SEARCHING, out.state);
        assertNull(out.startPath);
        assertFalse(out.intakeOn);
    }

    @Test
    public void stopsWhenFollowerReachesPose() {
        BallFollowController c = controller();
        Output planned = searching(c,
                Collections.singletonList(pollen(90, 36.0, 0.0)));
        assertEquals(State.FOLLOWING, planned.state);

        Output following = c.update(Collections.emptyList(), ORIGIN,
                2.0, false, true, 20.0);
        assertEquals(State.FOLLOWING, following.state);
        assertNull(following.startPath);
        assertTrue(following.intakeOn);

        Output reached = c.update(Collections.emptyList(), ORIGIN,
                3.0, false, false, 1.0);
        assertEquals(State.STOPPED, reached.state);
        assertEquals(StopReason.REACHED_POSE, reached.stopReason);
        assertTrue(reached.intakeOn);
        assertTrue(reached.deployerUp);
    }

    @Test
    public void followerEndingFarStopsPathEnded() {
        BallFollowController c = controller();
        searching(c, Collections.singletonList(pollen(90, 36.0, 0.0)));
        c.update(Collections.emptyList(), ORIGIN, 2.0, false, true, 20.0);
        Output ended = c.update(Collections.emptyList(), ORIGIN,
                3.0, false, false, 15.0);
        assertEquals(State.STOPPED, ended.state);
        assertEquals(StopReason.PATH_ENDED, ended.stopReason);
        assertFalse(ended.intakeOn);
    }

    @Test
    public void abortAndTimeoutStop() {
        BallFollowController c = controller();
        Output aborted = c.update(Collections.emptyList(), ORIGIN,
                1.0, true, false, Double.NaN);
        assertEquals(StopReason.ABORT, aborted.stopReason);
        assertFalse(aborted.intakeOn);

        BallFollowController c2 = controller();
        Output timedOut = c2.update(Collections.emptyList(), ORIGIN,
                20.0, false, false, Double.NaN);
        assertEquals(StopReason.TIMEOUT, timedOut.stopReason);
    }

    @Test
    public void resetAllowsReplan() {
        BallFollowController c = controller();
        searching(c, Collections.singletonList(pollen(90, 36.0, 0.0)));
        c.update(Collections.emptyList(), ORIGIN, 2.0, false, true, 1.0);
        c.reset();
        Output again = searching(c,
                Collections.singletonList(pollen(90, 36.0, 0.0)));
        assertEquals(State.FOLLOWING, again.state);
        assertNotNull(again.startPath);
    }

    @Test
    public void calibrationLockNeedsConfirmationAndExplicitReset() {
        Config config = calibratedConfig();
        config.path.distanceCalibrated = false;
        BallFollowController c = new BallFollowController(config);
        List<BallDetection> detections = Collections.singletonList(pollen(90, 36, 0));
        Output locked = searching(c, detections);
        assertEquals(State.STOPPED, locked.state);
        assertEquals(StopReason.CALIBRATION_REQUIRED, locked.stopReason);
        assertNull(locked.startPath);
        assertFalse(locked.intakeOn);
        assertTrue(locked.planningStatus.contains("Driving locked"));

        config.path.distanceCalibrated = true;
        assertNull(searching(c, detections).startPath);
        c.reset();
        assertNotNull(searching(c, detections).startPath);
    }

    @Test
    public void revokingCalibrationWhileFollowingStopsDriveRequestAndIntake() {
        Config config = calibratedConfig();
        BallFollowController c = new BallFollowController(config);
        assertNotNull(searching(c, Collections.singletonList(pollen(90, 36, 0))).startPath);
        config.path.distanceCalibrated = false;
        Output locked = c.update(Collections.emptyList(), ORIGIN, 2, false, true, 10);
        assertEquals(State.STOPPED, locked.state);
        assertEquals(StopReason.CALIBRATION_REQUIRED, locked.stopReason);
        assertNull(locked.startPath);
        assertFalse(locked.intakeOn);
    }

    @Test
    public void defaultsStayLockedWithVisibleBalls() {
        Output locked = searching(new BallFollowController(new Config()),
                Collections.singletonList(pollen(90, 25, 0)));
        assertEquals(StopReason.CALIBRATION_REQUIRED, locked.stopReason);
        assertNull(locked.startPath);
        assertFalse(locked.intakeOn);
    }

    @Test
    public void shortTimeoutStopsEvenIfFollowerIsStillBusy() {
        Config config = new Config();
        config.path.distanceCalibrated = true;
        config.path.areaDistanceScale = 4;
        BallFollowController c = new BallFollowController(config);
        assertNotNull(searching(c, Collections.singletonList(pollen(90, 25, 0))).startPath);
        Output timedOut = c.update(Collections.emptyList(), ORIGIN, 5, false, true, 8);
        assertEquals(State.STOPPED, timedOut.state);
        assertEquals(StopReason.TIMEOUT, timedOut.stopReason);
        assertFalse(timedOut.intakeOn);
    }

    @Test
    public void revokingCalibrationAlsoCutsReachedPoseIntakeRunOn() {
        Config config = calibratedConfig();
        BallFollowController c = new BallFollowController(config);
        searching(c, Collections.singletonList(pollen(90, 36, 0)));
        Output reached = c.update(Collections.emptyList(), ORIGIN, 2, false, false, 1);
        assertTrue(reached.intakeOn);
        config.path.distanceCalibrated = false;
        assertFalse(c.update(Collections.emptyList(), ORIGIN, 2.1, false, false, 1).intakeOn);
    }
}
