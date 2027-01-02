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
        // 141.5x141.5 rectangle, so a bare "inside the rectangle" test would
        // call everything touching.
        Pose mid = new Pose(70.75, 70.75, 0);
        assertFalse(leave.isTouchingWall(mid));
        assertPoseEquals(mid, leave.leaveTarget(mid));
    }

    @Test
    public void westWallTouchAndShortestExit() {
        // Centre 8.5 in from the west wall: footprint edge on the wall.
        Pose against = new Pose(8.5, 70.75, 0);
        assertTrue(leave.isTouchingWall(against));
        // Half-width 8.5 + margin 5.0 = 13.5 in from the wall.
        assertPoseEquals(new Pose(13.5, 70.75, 0), leave.leaveTarget(against));
    }

    @Test
    public void eastWallTouchAndShortestExit() {
        Pose against = new Pose(135.5, 70.75, 0);
        assertTrue(leave.isTouchingWall(against));
        // East clear edge is 141.5 - 8.5 - 5.0 = 128.0 in.
        assertPoseEquals(new Pose(128.0, 70.75, 0), leave.leaveTarget(against));
    }

    @Test
    public void southAndNorthWallTouchAndShortestExit() {
        assertTrue(leave.isTouchingWall(new Pose(70.75, 8.5, 0)));
        assertPoseEquals(new Pose(70.75, 13.5, 0), leave.leaveTarget(new Pose(70.75, 8.5, 0)));
        assertTrue(leave.isTouchingWall(new Pose(70.75, 135.5, 0)));
        assertPoseEquals(new Pose(70.75, 128.0, 0), leave.leaveTarget(new Pose(70.75, 135.5, 0)));
    }

    @Test
    public void justOutsideTheBandIsNotTouching() {
        // Footprint edge 5.1 in clear of the wall: outside the 5.0 in margin.
        assertFalse(leave.isTouchingWall(new Pose(13.6, 70.75, 0)));
        assertFalse(leave.isTouchingWall(new Pose(70.75, 13.6, 0)));
        // Footprint edge 4.9 in clear: inside the margin, still touching.
        assertTrue(leave.isTouchingWall(new Pose(13.4, 70.75, 0)));
    }

    @Test
    public void cornerMovesDiagonallyToClearBothWalls() {
        // Touching west and south: sliding straight out from one wall would
        // still leave it touching the other, so the exit is the diagonal
        // to the corner of the clear region.
        Pose corner = new Pose(5, 5, 0);
        assertTrue(leave.isTouchingWall(corner));
        Pose target = leave.leaveTarget(corner);
        assertPoseEquals(new Pose(13.5, 13.5, 0), target);
        assertFalse(leave.isTouchingWall(target));
    }

    @Test
    public void gardenStartPoseIsTouchingAndNeedsFourAndAHalfInches() {
        // The garden start (9, 25) sits 4.5 in inside the touch band, so
        // "leave" from there is a 4.5 in move — worth knowing before the
        // rule is relied on: if a bigger leave is wanted, raise the margin.
        Pose start = new Pose(9, 25, 0);
        assertTrue(leave.isTouchingWall(start));
        assertEquals(0.5, leave.distanceToNearestWall(start), EPSILON);
        assertPoseEquals(new Pose(13.5, 25, 0), leave.leaveTarget(start));
    }

    @Test
    public void exitPointIsNotTouching() {
        // Every exit point sits exactly MARGIN clear, which counts as not
        // touching (the test is strictly within the margin).
        Pose[] starts = {
                new Pose(0, 70.75, 0), new Pose(141.5, 70.75, 0),
                new Pose(70.75, 0, 0), new Pose(70.75, 141.5, 0),
                new Pose(0, 0, 0), new Pose(141.5, 141.5, 0)
        };
        for (Pose start : starts) {
            assertFalse("exit from " + start + " still touching",
                    leave.isTouchingWall(leave.leaveTarget(start)));
        }
    }

    @Test public void angledFootprintsUseTheirRotatedExtentRatherThanHalfTheWidth() {
        Pose angled = new Pose(12, 70.75, Math.PI / 4);
        assertEquals(12 - 8.5 * Math.sqrt(2), leave.distanceToNearestWall(angled), EPSILON);
        assertTrue(leave.isTouchingWall(angled));
        Pose target = leave.leaveTarget(angled);
        assertEquals(8.5 * Math.sqrt(2) + LeaveZone.WALL_MARGIN_IN, target.x(), EPSILON);
        assertFalse(leave.isTouchingWall(target));
    }

    @Test public void exitTargetsClearAllFourWallsAtEveryHeading() {
        Field field = new Field(com.rmsftc.utils.AllianceColor.RED, 17, 17);
        for (int degrees = 0; degrees < 360; degrees++) {
            for (Pose start : new Pose[]{new Pose(5, 5, Math.toRadians(degrees)),
                    new Pose(136.5, 136.5, Math.toRadians(degrees))}) {
                Pose target = leave.leaveTarget(start);
                org.locationtech.jts.geom.Envelope bounds = field.createRobotGeom(target).getEnvelopeInternal();
                assertTrue(bounds.getMinX() >= LeaveZone.WALL_MARGIN_IN - EPSILON);
                assertTrue(bounds.getMinY() >= LeaveZone.WALL_MARGIN_IN - EPSILON);
                assertTrue(bounds.getMaxX() <= LeaveZone.FIELD_SIZE_IN - LeaveZone.WALL_MARGIN_IN + EPSILON);
                assertTrue(bounds.getMaxY() <= LeaveZone.FIELD_SIZE_IN - LeaveZone.WALL_MARGIN_IN + EPSILON);
                assertFalse("Target still touching at heading " + degrees, leave.isTouchingWall(target));
            }
        }
    }

    private static void assertPoseEquals(Pose expected, Pose actual) {
        assertEquals(expected.x(), actual.x(), EPSILON);
        assertEquals(expected.y(), actual.y(), EPSILON);
        assertEquals(expected.heading(), actual.heading(), EPSILON);
    }
}
