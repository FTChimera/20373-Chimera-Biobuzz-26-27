package org.firstinspires.ftc.teamcode.util.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.util.game.BallFollowController.Config;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController.Output;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController.State;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController.StopReason;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Ball Follow Test logic: selection (class/confidence/largest area),
 * servo signs and scaling, and every stop rule. Confidence/area are
 * percentages, tx degrees (+ = ball right), strafe + = robot left.
 */
public class BallFollowControllerTest {
    private static final double EPS = 1e-9;

    private static BallDetection pollen(double conf, double area, double tx) {
        return new BallDetection(conf, area, tx, 0.0, "yellow_pollen");
    }

    private static BallFollowController controller() {
        return new BallFollowController(new Config());
    }

    // ---- selection ----

    @Test
    public void selectsLargestAreaAboveConfidence() {
        BallDetection small = pollen(90, 1.0, 0);
        BallDetection large = pollen(60, 3.0, 5);
        assertSame(large, BallFollowController.selectTarget(
                Arrays.asList(small, large), new Config()));
    }

    @Test
    public void confidenceMustBeStrictlyAboveHalf() {
        assertNull(BallFollowController.selectTarget(
                Collections.singletonList(pollen(50, 3.0, 0)), new Config()));
        assertNull(BallFollowController.selectTarget(
                Collections.singletonList(pollen(49, 3.0, 0)), new Config()));
        BallDetection ok = pollen(51, 3.0, 0);
        assertSame(ok, BallFollowController.selectTarget(
                Collections.singletonList(ok), new Config()));
    }

    @Test
    public void wrongClassAndUnlabeledIgnored() {
        List<BallDetection> detections = Arrays.asList(
                new BallDetection(99, 10.0, 0, 0, "red_nectar"),
                new BallDetection(99, 9.0, 0, 0, "blue_nectar"),
                new BallDetection(99, 8.0, 0, 0, null));
        assertNull(BallFollowController.selectTarget(detections, new Config()));
    }

    @Test
    public void nonFiniteDetectionsIgnored() {
        List<BallDetection> detections = Arrays.asList(
                pollen(Double.NaN, 10.0, 0),
                pollen(90, Double.POSITIVE_INFINITY, 0),
                pollen(90, 5.0, Double.NaN));
        assertNull(BallFollowController.selectTarget(detections, new Config()));
    }

    // ---- servo ----

    @Test
    public void ballRightStrafesRightBallLeftStrafesLeft() {
        Output right = controller().update(
                Collections.singletonList(pollen(90, 1.0, 10.0)), 0.0, false);
        assertEquals(State.TRACKING, right.state);
        assertTrue("tx>0 must strafe right (negative)", right.strafe < 0);
        assertTrue(right.forward > 0);
        assertTrue(right.intakeOn);

        Output left = controller().update(
                Collections.singletonList(pollen(90, 1.0, -10.0)), 0.0, false);
        assertTrue("tx<0 must strafe left (positive)", left.strafe > 0);
    }

    @Test
    public void txInsideDeadbandCommandsNoStrafe() {
        Output out = controller().update(
                Collections.singletonList(pollen(90, 1.0, 1.5)), 0.0, false);
        assertEquals(0.0, out.strafe, EPS);
    }

    @Test
    public void forwardScalesDownAsAreaGrowsAndCaps() {
        BallFollowController c = controller();
        Output far = c.update(Collections.singletonList(pollen(90, 0.0, 0)), 0.0, false);
        Output mid = c.update(Collections.singletonList(pollen(90, 4.0, 0)), 0.1, false);
        Output near = c.update(Collections.singletonList(pollen(90, 7.9, 0)), 0.2, false);
        assertEquals(0.4, far.forward, EPS);
        assertEquals(0.2, mid.forward, EPS);
        assertEquals(0.1, near.forward, EPS); // creep floor 0.25 * 0.4
        assertTrue(far.forward > mid.forward && mid.forward >= near.forward);
    }

    @Test
    public void strafeCappedAtMaxDrivePower() {
        Output out = controller().update(
                Collections.singletonList(pollen(90, 1.0, 60.0)), 0.0, false);
        assertEquals(-0.4, out.strafe, EPS);
    }

    // ---- searching / lost ----

    @Test
    public void noneSeenSitsStillIntakeOff() {
        Output out = controller().update(Collections.emptyList(), 1.0, false);
        assertEquals(State.SEARCHING, out.state);
        assertEquals(0.0, out.forward, EPS);
        assertEquals(0.0, out.strafe, EPS);
        assertFalse(out.intakeOn);
        assertNull(out.target);
    }

    @Test
    public void lostWhileFarReturnsToSearching() {
        BallFollowController c = controller();
        c.update(Collections.singletonList(pollen(90, 1.0, 0)), 0.0, false);
        Output out = c.update(Collections.emptyList(), 0.5, false);
        assertEquals(State.SEARCHING, out.state);
        assertEquals(0.0, out.forward, EPS);
        assertFalse(out.intakeOn);
    }

    @Test
    public void lostAtCloseStopsAfterGraceIntakeStaysOn() {
        BallFollowController c = controller();
        c.update(Collections.singletonList(pollen(90, 5.0, 0)), 0.0, false);
        // One flickered frame: still tracking, sitting still, intake on.
        Output grace = c.update(Collections.emptyList(), 0.1, false);
        assertEquals(State.TRACKING, grace.state);
        assertEquals(0.0, grace.forward, EPS);
        assertTrue(grace.intakeOn);
        // Missing past the 0.3 s grace: stop as taken in.
        Output stopped = c.update(Collections.emptyList(), 0.45, false);
        assertEquals(State.STOPPED, stopped.state);
        assertEquals(StopReason.LOST_AT_CLOSE, stopped.stopReason);
        assertEquals(0.0, stopped.forward, EPS);
        assertTrue(stopped.intakeOn);
    }

    @Test
    public void reacquiredDuringGraceKeepsTracking() {
        BallFollowController c = controller();
        c.update(Collections.singletonList(pollen(90, 5.0, 0)), 0.0, false);
        c.update(Collections.emptyList(), 0.1, false);
        Output out = c.update(
                Collections.singletonList(pollen(90, 5.5, 0)), 0.2, false);
        assertEquals(State.TRACKING, out.state);
        assertTrue(out.forward > 0);
    }

    // ---- stops ----

    @Test
    public void areaThresholdStopsIntakeStaysOn() {
        Output out = controller().update(
                Collections.singletonList(pollen(90, 8.0, 0)), 1.0, false);
        assertEquals(State.STOPPED, out.state);
        assertEquals(StopReason.AREA, out.stopReason);
        assertEquals(0.0, out.forward, EPS);
        assertTrue(out.intakeOn);
    }

    @Test
    public void abortStopsEverythingAndLatches() {
        BallFollowController c = controller();
        c.update(Collections.singletonList(pollen(90, 1.0, 0)), 0.0, false);
        Output aborted = c.update(
                Collections.singletonList(pollen(90, 1.0, 0)), 0.1, true);
        assertEquals(State.STOPPED, aborted.state);
        assertEquals(StopReason.ABORT, aborted.stopReason);
        assertFalse(aborted.intakeOn);
        // Latched: a fresh target does not restart it.
        Output still = c.update(
                Collections.singletonList(pollen(90, 1.0, 0)), 0.2, false);
        assertEquals(State.STOPPED, still.state);
        assertEquals(0.0, still.forward, EPS);
        // Reset re-arms.
        c.reset();
        Output again = c.update(
                Collections.singletonList(pollen(90, 1.0, 0)), 0.0, false);
        assertEquals(State.TRACKING, again.state);
    }

    @Test
    public void timeoutStopsIntakeOff() {
        Output out = controller().update(
                Collections.singletonList(pollen(90, 1.0, 0)), 20.0, false);
        assertEquals(State.STOPPED, out.state);
        assertEquals(StopReason.TIMEOUT, out.stopReason);
        assertFalse(out.intakeOn);
    }
}
