package org.firstinspires.ftc.teamcode.util.shotcalc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.junit.Test;

/**
 * Pins the stationary projectile model in {@link ProjectileShotCalc}.
 * Moving-shot compensation is {@link SotmSolver}'s coupled solve,
 * pinned in {@link SotmSolverTest}.
 */
public class ProjectileShotCalcTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void launchSpeedMatchesFixedAngleModel() {
        // d=60, c=64 deg, h0=12, h1=59.55:
        // u^2 = g d^2 / (2 cos^2 c (d tan c - 47.55)).
        double u = ProjectileShotCalc.launchSpeed(60.0,
                Constants.Shooter.ShotCalc.LAUNCH_ANGLE_DEG,
                Constants.Shooter.ShotCalc.LAUNCH_HEIGHT_IN,
                Constants.Shooter.ShotCalc.GOAL_HEIGHT_IN);
        double c = Math.toRadians(64.0);
        double expected = Math.sqrt(386.09 * 3600.0
                / (2.0 * Math.cos(c) * Math.cos(c) * (60.0 * Math.tan(c) - 47.55)));
        assertEquals(expected, u, EPSILON);
        // Flight time is distance over horizontal speed.
        assertEquals(60.0 / (u * Math.cos(c)),
                ProjectileShotCalc.flightTime(60.0, u, 64.0), EPSILON);
    }

    @Test
    public void launchSpeedIsNaNTooCloseForFixedAngle() {
        // d * tan(64 deg) <= rise 47.55 in: no speed reaches goal height.
        assertTrue(Double.isNaN(ProjectileShotCalc.launchSpeed(15.0,
                Constants.Shooter.ShotCalc.LAUNCH_ANGLE_DEG,
                Constants.Shooter.ShotCalc.LAUNCH_HEIGHT_IN,
                Constants.Shooter.ShotCalc.GOAL_HEIGHT_IN)));
    }

    @Test
    public void ticksConversionRoundTrips() {
        double ticks = ProjectileShotCalc.ticksPerSecond(200.0, 2.83);
        assertEquals(200.0, ProjectileShotCalc.linearSpeed(ticks, 2.83), EPSILON);
    }
}
