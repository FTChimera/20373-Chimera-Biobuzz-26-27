package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.teamcode.planners.Constants;

/**
 * Live driver trims for teleop: small offsets the drive team dials in
 * mid-match when shots are consistently long/short or left/right and there
 * is no time to edit the shot tables (pattern from kleongf's TuningTeleop
 * and FatDragon 16095's TeleOpBase).
 *
 * <p>State lives on the Robot, which is constructed fresh in every OpMode's
 * init — so trims always start at 0, autos never see a teleop trim, and a
 * stale trim cannot leak into the next match. Heading trim additionally
 * resets on re-zero (relocalization): a trim that was compensating for a
 * wrong pose belief should not survive the pose being corrected. Speed
 * trim survives re-zero — it compensates for the shooter/balls, not pose.
 */
public class DriverTrims {
    private int speedTrimPercent;
    private int headingTrimDegrees;

    public void stepSpeedTrim(int steps) {
        speedTrimPercent = clamp(speedTrimPercent
                + steps * Constants.TeleOp.Trims.SPEED_STEP_PERCENT,
                Constants.TeleOp.Trims.SPEED_MAX_PERCENT);
    }

    public void stepHeadingTrim(int steps) {
        headingTrimDegrees = clamp(headingTrimDegrees
                + steps * Constants.TeleOp.Trims.HEADING_STEP_DEG,
                Constants.TeleOp.Trims.HEADING_MAX_DEG);
    }

    public void resetHeadingTrim() {
        headingTrimDegrees = 0;
    }

    public void reset() {
        speedTrimPercent = 0;
        headingTrimDegrees = 0;
    }

    public int speedTrimPercent() {
        return speedTrimPercent;
    }

    public int headingTrimDegrees() {
        return headingTrimDegrees;
    }

    /** Applies the speed trim to a shot-table target in ticks/sec. Identity at trim 0. */
    public int applySpeedTrim(int ticksPerSecond) {
        return applySpeedTrim(ticksPerSecond, speedTrimPercent);
    }

    public static int applySpeedTrim(int ticksPerSecond, int trimPercent) {
        return (int) Math.round(ticksPerSecond * (100.0 + trimPercent) / 100.0);
    }

    /** Applies the heading trim to an aim heading in radians. Identity at trim 0. */
    public double applyHeadingTrim(double headingRadians) {
        return headingRadians + Math.toRadians(headingTrimDegrees);
    }

    public String telemetryString() {
        return String.format("speed %+d%%, heading %+d deg", speedTrimPercent, headingTrimDegrees);
    }

    private static int clamp(int value, int maxAbs) {
        return Math.max(-maxAbs, Math.min(maxAbs, value));
    }
}
