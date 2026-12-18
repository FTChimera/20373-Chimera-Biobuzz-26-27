package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.planners.Constants;

/**
 * End-of-auto park/leave sequencing for {@link PathPlannerOpMode}.
 *
 * <p>Parking settles on the selected pose, but that pose's body edge is
 * 1.5 in from the wall, inside {@code LeaveZone}'s 3 in touch margin, so
 * a correctly parked robot still counts as touching the wall. Ending the
 * OpMode the moment the park settles would skip the leave entirely. This
 * gate latches "park done" once the robot settles, then requires the
 * leave to finish before the OpMode may end:
 *
 * <ul>
 *   <li>parked and already clear of the walls: end immediately;</li>
 *   <li>parked but touching: start the leave (retried on the park retry
 *       interval if it ends short), end once clear, the leave path has
 *       finished, and the robot has settled (the after-park leave holds
 *       its endpoint, so finished means holding, not idle);</li>
 *   <li>leave never completes: end anyway after
 *       {@link Constants.Robot.Park#LEAVE_AFTER_PARK_TIMEOUT_SEC} so a
 *       stalled leave cannot hold the OpMode open. The match clock is
 *       the caller's separate backstop and ends the OpMode regardless.</li>
 * </ul>
 *
 * <p>The leave target is the nearest non-touching pose, 1.5 in off the
 * park pose toward the field centre; the body still overlaps the loading
 * zone by 9 in there, so leaving does not give up PARK.
 */
public final class ParkLeaveEndgame {
    public enum Action {
        /** Keep running; nothing to do this tick. */
        NONE,
        /** Park is done and the robot is touching a wall: start (or
         * retry) the leave now. */
        START_LEAVE,
        /** Park is done and the leave is done (or was never needed, or
         * timed out): the OpMode may end. */
        STOP
    }

    private boolean parkDone;
    private double parkDoneTimeSec = Double.NaN;
    private double lastLeaveAttemptTimeSec = Double.NEGATIVE_INFINITY;

    /**
     * Advance the gate one tick.
     *
     * @param nowSec OpMode elapsed time
     * @param parkSettled robot settled on the selected park pose; only
     *        consulted until park latches done, because the leave
     *        deliberately moves the robot off that pose
     * @param clearOfWalls footprint clear of every wall
     * @param followerFollowing a path follow is running; a parked or
     *        leave-finished robot holding its endpoint is not following
     * @param speedInPerSec robot linear speed; the leave is only done
     *        once it settles under the park speed tolerance, so the
     *        OpMode does not end while the robot is still moving
     */
    public Action update(double nowSec, boolean parkSettled, boolean clearOfWalls,
                         boolean followerFollowing, double speedInPerSec) {
        if (!parkDone) {
            if (!parkSettled) {
                return Action.NONE;
            }
            parkDone = true;
            parkDoneTimeSec = nowSec;
        }
        // Leave done, or never needed: parked clear ends at once; after a
        // leave, wait for the leave path to finish so the OpMode does not
        // end while the robot is still driving off the wall.
        if (clearOfWalls && !followerFollowing
                && speedInPerSec
                        <= Constants.Robot.Park.LINEAR_SPEED_TOLERANCE_IN_PER_SEC) {
            return Action.STOP;
        }
        if (nowSec - parkDoneTimeSec
                >= Constants.Robot.Park.LEAVE_AFTER_PARK_TIMEOUT_SEC) {
            return Action.STOP;
        }
        if (!clearOfWalls && !followerFollowing
                && nowSec - lastLeaveAttemptTimeSec
                        >= Constants.Robot.Park.RETRY_INTERVAL_SEC) {
            lastLeaveAttemptTimeSec = nowSec;
            return Action.START_LEAVE;
        }
        return Action.NONE;
    }

    /** True once the park has settled and latched done. */
    public boolean parkDone() {
        return parkDone;
    }
}
