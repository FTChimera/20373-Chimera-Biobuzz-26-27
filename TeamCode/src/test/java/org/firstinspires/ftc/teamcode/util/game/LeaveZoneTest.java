package org.firstinspires.ftc.teamcode.util.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.rmsftc.utils.math.Pose;
import org.junit.Test;

/**
 * Prototype tests for the Leave system (3 points for leaving the wall
 * when not parked): wall-touch detection on the buffered field boundary
 * and the shortest exit point.
 */
public class LeaveZoneTest {

    private static final double EPSILON = 1e-9;
    private final LeaveZone leave = new LeaveZone();

    @Test
    public void midFieldIsNotTouchingAndTargetIsUnchanged() {
        // The trap the check must not fall into: every pose is inside the
        // 144x144 rectangle, so a bare "inside the rectangle" test would
        // call everything touching.
        Pose mid = new Pose(72, 72, 0);
        assertFalse(leave.isTouchingWall(mid));
        assertPoseEquals(mid, leave.leaveTarget(mid));
    }

    @Test
    public void westWallTouchAndShortestExit() {
        // Centre 8.5 in from the west wall: footprint edge on the wall.
        Pose against = new Pose(8.5, 72, 0);
        assertTrue(leave.isTouchingWall(against));
        // Half-width 8.5 + margin 3.0 = 11.5 in from the wall.
        assertPoseEquals(new Pose(11.5, 72, 0), leave.leaveTarget(against));
    }

    @Test
    public void eastWallTouchAndShortestExit() {
        Pose against = new Pose(135.5, 72, 0);
        assertTrue(leave.isTouchingWall(against));
        assertPoseEquals(new Pose(132.5, 72, 0), leave.leaveTarget(against));
    }

    @Test
    public void southAndNorthWallTouchAndShortestExit() {
        assertTrue(leave.isTouchingWall(new Pose(72, 8.5, 0)));
        assertPoseEquals(new Pose(72, 11.5, 0), leave.leaveTarget(new Pose(72, 8.5, 0)));
        assertTrue(leave.isTouchingWall(new Pose(72, 135.5, 0)));
        assertPoseEquals(new Pose(72, 132.5, 0), leave.leaveTarget(new Pose(72, 135.5, 0)));
    }

    @Test
    public void justOutsideTheBandIsNotTouching() {
        // Footprint edge 3.1 in clear of the wall: outside the 3.0 in margin.
        assertFalse(leave.isTouchingWall(new Pose(11.6, 72, 0)));
        assertFalse(leave.isTouchingWall(new Pose(72, 11.6, 0)));
        // Footprint edge 2.9 in clear: inside the margin, still touching.
        assertTrue(leave.isTouchingWall(new Pose(11.4, 72, 0)));
    }

    @Test
    public void cornerMovesDiagonallyToClearBothWalls() {
        // Touching west and south: sliding straight out from one wall would
        // still leave it touching the other, so the exit is the diagonal
        // to the corner of the clear region.
        Pose corner = new Pose(5, 5, 0);
        assertTrue(leave.isTouchingWall(corner));
        Pose target = leave.leaveTarget(corner);
        assertPoseEquals(new Pose(11.5, 11.5, 0), target);
        assertFalse(leave.isTouchingWall(target));
    }

    @Test
    public void gardenStartPoseIsTouchingAndNeedsTwoAndAHalfInches() {
        // The garden start (9, 25) sits 2.5 in inside the touch band, so
        // "leave" from there is a 2.5 in move — worth knowing before the
        // rule is relied on: if a bigger leave is wanted, raise the margin.
        Pose start = new Pose(9, 25, 0);
        assertTrue(leave.isTouchingWall(start));
        assertEquals(0.5, leave.distanceToNearestWall(start), EPSILON);
        assertPoseEquals(new Pose(11.5, 25, 0), leave.leaveTarget(start));
    }

    @Test
    public void exitPointIsNotTouching() {
        // Every exit point sits exactly MARGIN clear, which counts as not
        // touching (the test is strictly within the margin).
        Pose[] starts = {
                new Pose(0, 72, 0), new Pose(144, 72, 0),
                new Pose(72, 0, 0), new Pose(72, 144, 0),
                new Pose(0, 0, 0), new Pose(144, 144, 0)
        };
        for (Pose start : starts) {
            assertFalse("exit from " + start + " still touching",
                    leave.isTouchingWall(leave.leaveTarget(start)));
        }
    }

    private static void assertPoseEquals(Pose expected, Pose actual) {
        assertEquals(expected.x(), actual.x(), EPSILON);
        assertEquals(expected.y(), actual.y(), EPSILON);
        assertEquals(expected.heading(), actual.heading(), EPSILON);
    }
}
