package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.opmodes.auto.ParkLeaveEndgame.Action;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.junit.Test;

/**
 * Park-then-leave sequencing: the OpMode must not end when the park
 * settles if the robot is still touching a wall; it ends when the leave
 * is done, or at once if parked clear, or on the bounded timeout. The
 * match clock is the caller's separate backstop.
 */
public class ParkLeaveEndgameTest {

    @Test
    public void notParkedNeverEndsOrLeaves() {
        ParkLeaveEndgame gate = new ParkLeaveEndgame();
        assertEquals(Action.NONE, gate.update(10, false, true, false, 0));
        assertEquals(Action.NONE, gate.update(20, false, false, false, 0));
        assertFalse(gate.parkDone());
    }

    @Test
    public void parkedClearOfWallsEndsImmediately() {
        ParkLeaveEndgame gate = new ParkLeaveEndgame();
        assertEquals(Action.STOP, gate.update(25, true, true, false, 0));
        assertTrue(gate.parkDone());
    }

    @Test
    public void parkedTouchingWallStartsLeaveInsteadOfEnding() {
        ParkLeaveEndgame gate = new ParkLeaveEndgame();
        // Settled on the park pose, holding the endpoint (not following,
        // not idle), still touching: leave, do not end.
        assertEquals(Action.START_LEAVE,
                gate.update(25, true, false, false, 0));
        // Leave path running: wait, even though parkSettled is now false
        // (the leave moves the robot off the park pose).
        assertEquals(Action.NONE, gate.update(25.5, false, false, true, 0));
        // Clear of the wall but leave path still running: not done yet.
        assertEquals(Action.NONE, gate.update(26, false, true, true, 0));
        // Path finished but robot still moving: not settled yet.
        assertEquals(Action.NONE, gate.update(26.2, false, true, false, 5));
        // Clear, path finished, settled: leave done, end.
        assertEquals(Action.STOP, gate.update(26.5, false, true, false, 0));
    }

    @Test
    public void leaveEndingShortIsRetried() {
        ParkLeaveEndgame gate = new ParkLeaveEndgame();
        assertEquals(Action.START_LEAVE,
                gate.update(25, true, false, false, 0));
        // Leave ended idle but still touching, before the retry interval.
        assertEquals(Action.NONE, gate.update(25.2, false, false, false, 0));
        // Retry interval reached: start the leave again.
        double retry = 25 + Constants.Robot.Park.RETRY_INTERVAL_SEC;
        assertEquals(Action.START_LEAVE,
                gate.update(retry, false, false, false, 0));
        assertEquals(Action.STOP, gate.update(retry + 1, false, true, false, 0));
    }

    @Test
    public void stalledLeaveEndsOnTimeout() {
        ParkLeaveEndgame gate = new ParkLeaveEndgame();
        assertEquals(Action.START_LEAVE,
                gate.update(25, true, false, false, 0));
        double timeout = 25 + Constants.Robot.Park.LEAVE_AFTER_PARK_TIMEOUT_SEC;
        // Still touching and still following right up to the bound.
        assertEquals(Action.NONE, gate.update(timeout - 0.1, false, false, true, 0));
        assertEquals(Action.STOP, gate.update(timeout, false, false, true, 0));
    }
}
