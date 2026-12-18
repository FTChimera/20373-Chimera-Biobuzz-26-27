package org.firstinspires.ftc.teamcode.util.shotcalc;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Velocity;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * Pins SOTM velocity conditioning: EMA smoothing, stationary deadband
 * (stationary aim untouched), shooter-offset tangential term, and
 * bad-sample rejection.
 */
public class SotmVelocityFilterTest {
    private static final double EPSILON = 1e-9;
    private double alpha;
    private double deadband;
    private double offsetForward;
    private double offsetLeft;

    @Before
    public void saveTuning() {
        alpha = SotmTuning.VELOCITY_FILTER_ALPHA.get();
        deadband = SotmTuning.VELOCITY_DEADBAND_IN_PER_SEC.get();
        offsetForward = SotmTuning.SHOOTER_OFFSET_FORWARD_IN.get();
        offsetLeft = SotmTuning.SHOOTER_OFFSET_LEFT_IN.get();
        SotmTuning.SHOOTER_OFFSET_FORWARD_IN.set(0.0);
        SotmTuning.SHOOTER_OFFSET_LEFT_IN.set(0.0);
    }

    @After
    public void restoreTuning() {
        SotmTuning.VELOCITY_FILTER_ALPHA.set(alpha);
        SotmTuning.VELOCITY_DEADBAND_IN_PER_SEC.set(deadband);
        SotmTuning.SHOOTER_OFFSET_FORWARD_IN.set(offsetForward);
        SotmTuning.SHOOTER_OFFSET_LEFT_IN.set(offsetLeft);
    }

    @Test
    public void deadbandZeroesStationaryNoise() {
        SotmTuning.VELOCITY_FILTER_ALPHA.set(1.0);
        SotmTuning.VELOCITY_DEADBAND_IN_PER_SEC.set(2.0);
        SotmVelocityFilter filter = new SotmVelocityFilter();

        Velocity out = filter.update(new Velocity(1.0, -1.0, 0.01), 0.0);

        assertEquals(0.0, out.vx, EPSILON);
        assertEquals(0.0, out.vy, EPSILON);
    }

    @Test
    public void emaSmoothsSteps() {
        SotmTuning.VELOCITY_FILTER_ALPHA.set(0.5);
        SotmTuning.VELOCITY_DEADBAND_IN_PER_SEC.set(0.0);
        SotmVelocityFilter filter = new SotmVelocityFilter();

        filter.update(new Velocity(0.0, 0.0, 0.0), 0.0);
        Velocity out = filter.update(new Velocity(40.0, 0.0, 0.0), 0.0);

        assertEquals(20.0, out.vx, EPSILON);
        out = filter.update(new Velocity(40.0, 0.0, 0.0), 0.0);
        assertEquals(30.0, out.vx, EPSILON);
    }

    @Test
    public void shooterOffsetAddsTangentialVelocity() {
        SotmTuning.VELOCITY_FILTER_ALPHA.set(1.0);
        SotmTuning.VELOCITY_DEADBAND_IN_PER_SEC.set(0.0);
        // Exit 10 in forward of center, heading 0 (+x): rotating CCW at
        // 1 rad/s swings the exit toward +y at 10 in/s.
        SotmTuning.SHOOTER_OFFSET_FORWARD_IN.set(10.0);
        SotmVelocityFilter filter = new SotmVelocityFilter();

        Velocity out = filter.update(new Velocity(0.0, 0.0, 1.0), 0.0);

        assertEquals(0.0, out.vx, EPSILON);
        assertEquals(10.0, out.vy, EPSILON);
    }

    @Test
    public void nonFiniteSampleKeepsLastGood() {
        SotmTuning.VELOCITY_FILTER_ALPHA.set(1.0);
        SotmTuning.VELOCITY_DEADBAND_IN_PER_SEC.set(0.0);
        SotmVelocityFilter filter = new SotmVelocityFilter();
        filter.update(new Velocity(30.0, 0.0, 0.0), 0.0);

        Velocity out = filter.update(new Velocity(Double.NaN, 0.0, 0.0), 0.0);

        assertEquals(30.0, out.vx, EPSILON);
    }
}
