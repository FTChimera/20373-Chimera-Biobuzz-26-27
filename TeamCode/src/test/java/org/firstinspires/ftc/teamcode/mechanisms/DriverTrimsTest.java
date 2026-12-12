package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.junit.Test;

/** Live driver trims: step, clamp, reset, and application to both motors. */
public class DriverTrimsTest {

    @Test
    public void startsAtZeroAndZeroTrimIsIdentity() {
        DriverTrims trims = new DriverTrims();
        assertEquals(0, trims.speedTrimPercent());
        assertEquals(0, trims.headingTrimDegrees());
        assertEquals(2000, trims.applySpeedTrim(2000));
        assertEquals(0, trims.applySpeedTrim(0));
        assertEquals(1.25, trims.applyHeadingTrim(1.25), 0.0);
    }

    @Test
    public void stepsAccumulateOnePressAtATime() {
        DriverTrims trims = new DriverTrims();
        trims.stepSpeedTrim(1);
        trims.stepSpeedTrim(1);
        trims.stepSpeedTrim(-1);
        assertEquals(Constants.TeleOp.Trims.SPEED_STEP_PERCENT, trims.speedTrimPercent());
        trims.stepHeadingTrim(-1);
        trims.stepHeadingTrim(-1);
        assertEquals(-2 * Constants.TeleOp.Trims.HEADING_STEP_DEG, trims.headingTrimDegrees());
    }

    @Test
    public void trimsClampAtConfiguredMaxima() {
        DriverTrims trims = new DriverTrims();
        for (int i = 0; i < 50; i++) {
            trims.stepSpeedTrim(1);
            trims.stepHeadingTrim(-1);
        }
        assertEquals(Constants.TeleOp.Trims.SPEED_MAX_PERCENT, trims.speedTrimPercent());
        assertEquals(-Constants.TeleOp.Trims.HEADING_MAX_DEG, trims.headingTrimDegrees());
        for (int i = 0; i < 100; i++) {
            trims.stepSpeedTrim(-1);
            trims.stepHeadingTrim(1);
        }
        assertEquals(-Constants.TeleOp.Trims.SPEED_MAX_PERCENT, trims.speedTrimPercent());
        assertEquals(Constants.TeleOp.Trims.HEADING_MAX_DEG, trims.headingTrimDegrees());
    }

    @Test
    public void speedTrimScalesBothMotorTargetsBySamePercent() {
        DriverTrims trims = new DriverTrims();
        trims.stepSpeedTrim(1);
        trims.stepSpeedTrim(1);
        // Main and counter table targets scale by the same percent: ratio
        // preserved. Expected values derive from the configured step so
        // retuning SPEED_STEP_PERCENT does not break this test.
        int step = Constants.TeleOp.Trims.SPEED_STEP_PERCENT;
        assertEquals(2000 * (100 + 2 * step) / 100, trims.applySpeedTrim(2000));
        assertEquals(1000 * (100 + 2 * step) / 100, trims.applySpeedTrim(1000));
        trims.stepSpeedTrim(-5);
        assertEquals(2000 * (100 - 3 * step) / 100, trims.applySpeedTrim(2000));
        assertEquals(1000 * (100 - 3 * step) / 100, trims.applySpeedTrim(1000));
    }

    @Test
    public void headingTrimOffsetsAimHeadingInRadians() {
        DriverTrims trims = new DriverTrims();
        trims.stepHeadingTrim(1);
        trims.stepHeadingTrim(1);
        trims.stepHeadingTrim(1);
        assertEquals(Math.toRadians(93), trims.applyHeadingTrim(Math.toRadians(90)), 1e-12);
    }

    @Test
    public void headingResetKeepsSpeedTrimAndFullResetClearsBoth() {
        DriverTrims trims = new DriverTrims();
        trims.stepSpeedTrim(1);
        trims.stepHeadingTrim(1);
        trims.resetHeadingTrim();
        assertEquals(0, trims.headingTrimDegrees());
        assertEquals(Constants.TeleOp.Trims.SPEED_STEP_PERCENT, trims.speedTrimPercent());
        trims.stepHeadingTrim(1);
        trims.reset();
        assertEquals(0, trims.speedTrimPercent());
        assertEquals(0, trims.headingTrimDegrees());
    }
}
