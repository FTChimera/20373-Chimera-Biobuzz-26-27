package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.teamcode.planners.Constants;

import java.util.Locale;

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

    public int applySpeedTrim(int ticksPerSecond) {
        return applySpeedTrim(ticksPerSecond, speedTrimPercent);
    }

    public static int applySpeedTrim(int ticksPerSecond, int trimPercent) {
        return (int) Math.round(ticksPerSecond * (100.0 + trimPercent) / 100.0);
    }

    public double applyHeadingTrim(double headingRadians) {
        return headingRadians + Math.toRadians(headingTrimDegrees);
    }

    public String telemetryString() {
        return String.format(Locale.getDefault(), "speed %+d%%, heading %+d deg", speedTrimPercent, headingTrimDegrees);
    }

    private static int clamp(int value, int maxAbs) {
        return Math.max(-maxAbs, Math.min(maxAbs, value));
    }
}
