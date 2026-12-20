package org.firstinspires.ftc.teamcode.util.shotcalc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.junit.Test;

/**
 * Pins the coupled fixed-angle SOTM solve: direction and goal-height
 * equations hold together, angular velocity leads the predicted
 * heading at exit, and infeasible shots degrade to ratio 0.
 */
public class SotmSolverTest {
    private static final double EPS = 1e-6;
    private static final double GAIN = 0.9;
    private static final double DELAY = 0.15;
    private static final double MAX_RATIO = 1.25;

    private static SotmSolver.Solution solve(double d, double bearing,
                                             double vx, double vy, double omega,
                                             double heading, double gain) {
        return SotmSolver.solve(d, bearing, vx, vy, omega, heading, gain, DELAY, MAX_RATIO);
    }

    /**
     * Independent check: fly the ball the solution commands (launch
     * horizontal speed = ratio * stationary, direction = bearing +
     * offset, plus gained robot velocity) and verify it crosses the
     * goal plane at goal height with no sideways velocity.
     */
    private static void assertBallArrivesAtGoal(SotmSolver.Solution s, double d,
                                                double bearing, double vx, double vy,
                                                double gain) {
        assertTrue(s.feasible);
        double angle = Math.toRadians(Constants.Shooter.ShotCalc.LAUNCH_ANGLE_DEG);
        double stationary = ProjectileShotCalc.launchSpeed(d,
                Constants.Shooter.ShotCalc.LAUNCH_ANGLE_DEG,
                Constants.Shooter.ShotCalc.LAUNCH_HEIGHT_IN,
                Constants.Shooter.ShotCalc.GOAL_HEIGHT_IN);
        double horizontal = s.launchSpeedRatio * stationary * Math.cos(angle);
        double dir = bearing + s.headingOffsetRad;
        double ballVx = horizontal * Math.cos(dir) + gain * vx;
        double ballVy = horizontal * Math.sin(dir) + gain * vy;
        double along = ballVx * Math.cos(bearing) + ballVy * Math.sin(bearing);
        double sideways = -ballVx * Math.sin(bearing) + ballVy * Math.cos(bearing);
        assertEquals(0.0, sideways, 1e-6);
        double tof = d / along;
        assertEquals(tof, s.flightTimeSec, 1e-6);
        double height = Constants.Shooter.ShotCalc.LAUNCH_HEIGHT_IN
                + horizontal * Math.tan(angle) * tof
                - 0.5 * Constants.Shooter.ShotCalc.GRAVITY_IN_PER_S2 * tof * tof;
        assertEquals(Constants.Shooter.ShotCalc.GOAL_HEIGHT_IN, height, 1e-4);
    }

    @Test
    public void stationaryIsIdentity() {
        SotmSolver.Solution s = solve(60.0, 0.0, 0.0, 0.0, 0.0, 0.0, GAIN);
        assertEquals(1.0, s.launchSpeedRatio, 1e-9);
        assertEquals(0.0, s.headingOffsetRad, EPS);
        assertEquals(0.0, s.targetHeadingRad, EPS);
        assertEquals(0.0, s.desiredHeadingRateRadPerSec, EPS);
        assertBallArrivesAtGoal(s, 60.0, 0.0, 0.0, 0.0, GAIN);
    }

    @Test
    public void strafeRotatesAimAgainstDriftAndStillArrivesAtHeight() {
        // +y drift while shooting +x: aim rotates negative (against).
        SotmSolver.Solution s = solve(60.0, 0.0, 0.0, 30.0, 0.0, 0.0, GAIN);
        assertEquals(0.0, s.radialVelocity, EPS);
        assertEquals(30.0, s.tangentialVelocity, EPS);
        assertTrue(s.headingOffsetRad < 0.0);
        // Bearing itself rotates clockwise as the robot strafes left.
        assertEquals(-30.0 / 60.0, s.desiredHeadingRateRadPerSec, EPS);
        assertBallArrivesAtGoal(s, 60.0, 0.0, 0.0, 30.0, GAIN);

        SotmSolver.Solution mirror = solve(60.0, 0.0, 0.0, -30.0, 0.0, 0.0, GAIN);
        assertEquals(-s.headingOffsetRad, mirror.headingOffsetRad, EPS);
        assertEquals(s.launchSpeedRatio, mirror.launchSpeedRatio, EPS);
        assertBallArrivesAtGoal(mirror, 60.0, 0.0, 0.0, -30.0, GAIN);
    }

    @Test
    public void approachAndRecedeChangeWheelSpeedThroughFlightTime() {
        // At 60 in, closing at 30 in/s shortens flight: less wheel.
        SotmSolver.Solution toward = solve(60.0, 0.0, 30.0, 0.0, 0.0, 0.0, GAIN);
        assertTrue(toward.launchSpeedRatio < 1.0);
        assertEquals(0.0, toward.headingOffsetRad, EPS);
        assertBallArrivesAtGoal(toward, 60.0, 0.0, 30.0, 0.0, GAIN);

        // Receding lengthens flight: more wheel.
        SotmSolver.Solution away = solve(60.0, 0.0, -30.0, 0.0, 0.0, 0.0, GAIN);
        assertTrue(away.launchSpeedRatio > 1.0);
        assertBallArrivesAtGoal(away, 60.0, 0.0, -30.0, 0.0, GAIN);

        // Close + closing is the counterintuitive fixed-angle case:
        // flight gets so short the ball needs MORE vertical speed to
        // rise to the goal in time, so the wheel spins up, not down.
        SotmSolver.Solution closeToward = solve(40.0, 0.0, 30.0, 0.0, 0.0, 0.0, GAIN);
        assertTrue(closeToward.launchSpeedRatio > 1.0);
        assertBallArrivesAtGoal(closeToward, 40.0, 0.0, 30.0, 0.0, GAIN);
    }

    @Test
    public void decompositionUsesCosSinOfBearing() {
        // Bearing +y (90 deg): field +x velocity is purely tangential
        // (right of the shot line, so tangential is negative), field
        // +y is purely radial.
        SotmSolver.Solution s = solve(60.0, Math.PI / 2.0, 30.0, 10.0, 0.0, Math.PI / 2.0, GAIN);
        assertEquals(10.0, s.radialVelocity, EPS);
        assertEquals(-30.0, s.tangentialVelocity, EPS);
        assertTrue(s.headingOffsetRad > 0.0);
        assertBallArrivesAtGoal(s, 60.0, Math.PI / 2.0, 30.0, 10.0, GAIN);

        // Blue-side bearing (pi): driving -x is toward the goal.
        SotmSolver.Solution blue = solve(60.0, Math.PI, -30.0, 0.0, 0.0, Math.PI, GAIN);
        assertEquals(30.0, blue.radialVelocity, EPS);
        assertEquals(0.0, blue.tangentialVelocity, EPS);
        assertBallArrivesAtGoal(blue, 60.0, Math.PI, -30.0, 0.0, GAIN);
    }

    @Test
    public void rotatingInPlaceLeadsPredictedHeadingError() {
        // No translation: launch unchanged, but at omega = 0.5 rad/s
        // the chassis rotates 0.075 rad before exit, so a heading that
        // reads on-target now will be past it at exit.
        SotmSolver.Solution s = solve(60.0, 0.0, 0.0, 0.0, 0.5, 0.0, GAIN);
        assertEquals(1.0, s.launchSpeedRatio, 1e-9);
        assertEquals(-0.5 * DELAY, s.predictedHeadingErrorRad, EPS);

        // Heading behind target by exactly omega*delay: predicted
        // error zero — this is the feed-gate condition.
        SotmSolver.Solution led = solve(60.0, 0.0, 0.0, 0.0, 0.5, -0.5 * DELAY, GAIN);
        assertEquals(0.0, led.predictedHeadingErrorRad, EPS);
    }

    @Test
    public void combinedTranslationAndRotation() {
        SotmSolver.Solution s = solve(55.0, 0.7, 18.0, -24.0, -0.4, 0.5, GAIN);
        assertBallArrivesAtGoal(s, 55.0, 0.7, 18.0, -24.0, GAIN);
        double expectedError = Math.atan2(
                Math.sin(s.targetHeadingRad - (0.5 - 0.4 * DELAY)),
                Math.cos(s.targetHeadingRad - (0.5 - 0.4 * DELAY)));
        assertEquals(expectedError, s.predictedHeadingErrorRad, EPS);
    }

    @Test
    public void gainZeroIsStationaryLaunchGainOneCompensatesMore() {
        SotmSolver.Solution zero = solve(60.0, 0.0, 20.0, 30.0, 0.0, 0.0, 0.0);
        assertEquals(1.0, zero.launchSpeedRatio, 1e-9);
        assertEquals(0.0, zero.headingOffsetRad, EPS);

        SotmSolver.Solution full = solve(60.0, 0.0, 0.0, 30.0, 0.0, 0.0, 1.0);
        SotmSolver.Solution partial = solve(60.0, 0.0, 0.0, 30.0, 0.0, 0.0, GAIN);
        assertTrue(Math.abs(full.headingOffsetRad) > Math.abs(partial.headingOffsetRad));
        assertBallArrivesAtGoal(full, 60.0, 0.0, 0.0, 30.0, 1.0);
    }

    @Test
    public void infeasibleDegradesToNoShot() {
        // Too close for the fixed angle.
        SotmSolver.Solution close = solve(15.0, 0.0, 0.0, 0.0, 0.0, 0.0, GAIN);
        assertFalse(close.feasible);
        assertEquals(0.0, close.launchSpeedRatio, EPS);
        assertEquals(0.0, close.targetHeadingRad, EPS);

        // Extreme closing speed: exact solve needs absurd wheel
        // speed, past the ratio cap.
        SotmSolver.Solution fast = solve(26.25, 0.0, 250.0, 0.0, 0.0, 0.0, GAIN);
        assertFalse(fast.feasible);
        assertEquals(0.0, fast.launchSpeedRatio, EPS);

        // Non-finite input never throws.
        assertFalse(solve(60.0, 0.0, Double.NaN, 0.0, 0.0, 0.0, GAIN).feasible);
    }
}
