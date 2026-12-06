package org.firstinspires.ftc.teamcode.util.game;

import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.planners.Constants;

/**
 * "Leave" (3 points when the robot does not park): the robot scores by
 * moving away from the field wall it started against.
 *
 * <p>The field is the 141.5x141.5 in square (0,0)-(141.5,141.5). The robot counts
 * as touching a wall when its footprint comes within {@link #WALL_MARGIN_IN}
 * of that wall. The footprint is the axis-aligned botWidth x botLength
 * rectangle centred on the pose — the same footprint {@link Field} uses —
 * so a robot whose centre is less than half its width from a wall is
 * touching it. The margin is a small extra buffer on top of the half
 * size: the check is on the robot's EXTERIOR (the footprint edge), not on
 * the field rectangle itself. Testing the centre against the bare 141.5x141.5
 * rectangle would call everything touching, since every pose is inside it.
 * The four touch bands are the four strips between each wall and the
 * clear region below.
 *
 * <p>The clear region is the field shrunk by half the robot size plus the
 * margin on every side (11.5 to 130.0 in for the 17x17 robot). {@link
 * #leaveTarget} is the shortest move that stops touching: it projects the
 * centre into that clear region (a clamp per axis), so a robot against one
 * wall slides straight out from it, and a robot in a corner moves
 * diagonally to the corner of the clear region. Heading is preserved;
 * only the centre moves. If the robot is already clear, the input pose is
 * returned unchanged.
 */
public class LeaveZone {

    /** Field size (in) — the single source of truth, Constants.Field.SIZE_IN. */
    public static final double FIELD_SIZE_IN = Constants.Field.SIZE_IN;

    /** Extra buffer (in) on top of the robot's half-width/length: the robot
     * counts as touching a wall while its footprint edge is strictly within
     * this far of the wall. Tune this if the leave call needs more or less
     * clearance. With the 17x17 robot the touch band is 8.5 + 3.0 = 11.5 in
     * from each wall. */
    public static final double WALL_MARGIN_IN = 3.0;

    /** Default robot size (in), matching the Field(botWidth, botLength)
     * call sites. */
    public static final double DEFAULT_BOT_WIDTH_IN = 17.0;
    public static final double DEFAULT_BOT_LENGTH_IN = 17.0;

    private final double botWidth;
    private final double botLength;

    public LeaveZone() {
        this(DEFAULT_BOT_WIDTH_IN, DEFAULT_BOT_LENGTH_IN);
    }

    public LeaveZone(double botWidth, double botLength) {
        this.botWidth = botWidth;
        this.botLength = botLength;
    }

    /** Distance (in) from the robot's footprint edge to the nearest wall.
     * Positive while clear, 0 with the edge on the wall, negative if the
     * footprint crosses the wall. */
    public double distanceToNearestWall(Pose robotPose) {
        double halfWidth = botWidth / 2.0;
        double halfLength = botLength / 2.0;
        double west = robotPose.x() - halfWidth;
        double east = FIELD_SIZE_IN - (robotPose.x() + halfWidth);
        double south = robotPose.y() - halfLength;
        double north = FIELD_SIZE_IN - (robotPose.y() + halfLength);
        return Math.min(Math.min(west, east), Math.min(south, north));
    }

    /** True when the robot's footprint is strictly within WALL_MARGIN_IN of
     * any wall. */
    public boolean isTouchingWall(Pose robotPose) {
        return distanceToNearestWall(robotPose) < WALL_MARGIN_IN;
    }

    /** Nearest centre pose that is not touching any wall (same heading):
     * the centre projected into the clear region. If already clear, returns
     * the input pose unchanged. */
    public Pose leaveTarget(Pose robotPose) {
        double minX = botWidth / 2.0 + WALL_MARGIN_IN;
        double maxX = FIELD_SIZE_IN - botWidth / 2.0 - WALL_MARGIN_IN;
        double minY = botLength / 2.0 + WALL_MARGIN_IN;
        double maxY = FIELD_SIZE_IN - botLength / 2.0 - WALL_MARGIN_IN;
        double x = Math.max(minX, Math.min(maxX, robotPose.x()));
        double y = Math.max(minY, Math.min(maxY, robotPose.y()));
        return new Pose(x, y, robotPose.heading());
    }
}
