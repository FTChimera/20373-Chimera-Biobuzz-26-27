package org.firstinspires.ftc.teamcode.util.shotcalc;

import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.planners.Constants;

/**
 * Coupled shoot-on-the-move solve for a fixed-angle, chassis-aim shooter.
 *
 * <p>BeepBot99's CodeBloodedBiobuzzV1 SOTM (read 2026-12-20, HEAD
 * 8551bbc) is a virtual-robot iteration: displace the pose by
 * {@code v * airTime} from a bilinear air-time table, re-evaluate air
 * time at the displaced pose, repeat, then read flywheel speed and
 * turret angle off the virtual pose. It has no caller in their teleop
 * or auto yet; the live part is a turret target lead of
 * {@code -turningGain * omega}. Two ideas transfer to a fixed shooter:
 * flight time and aim must be solved together (their iteration), and
 * angular velocity must lead the aim target (their turning gain).
 *
 * <p>This solver does both exactly instead of iteratively. Decompose
 * the field-frame robot velocity against the goal bearing {@code b}
 * with cos/sin:
 * <pre>
 *   radial     =  vx*cos(b) + vy*sin(b)   (+ toward the goal)
 *   tangential = -vx*sin(b) + vy*cos(b)   (+ left of the shot line)
 * </pre>
 * The ball inherits {@code gain * v} (drag decays the rest; gain is
 * the existing tunable). Let {@code L} be the horizontal launch speed
 * the wheel must produce and {@code phi} the heading offset from the
 * bearing. A fixed launch angle {@code c} couples them — the old
 * compensation solved direction only and let vertical speed scale
 * with {@code |L|}, so driving at the goal arrived low and strafing
 * arrived high. Here both equations hold at once:
 * <pre>
 *   direction:  L*sin(phi) + gain*tangential = 0
 *   height:     h0 + (L*tan(c))*tof - g*tof^2/2 = h1,
 *               tof = d / (sqrt(L^2 - (gain*tangential)^2) + gain*radial)
 * </pre>
 * The height equation is solved for {@code L} numerically (scan +
 * bisection; it is monotone over the bracket in every regime the
 * robot can reach, and the scan finds the first crossing regardless).
 * {@code phi = asin(-gain*tangential / L)}.
 *
 * <p>Wheel speed comes out as a <em>ratio</em> to the stationary
 * launch speed at the same distance, so callers scale their
 * calibrated table ticks by it. That deletes the old
 * ticks-to-launch-speed conversion, whose effective wheel radius
 * (2.83 in physical vs ~1.1 in table-fit) made wheel compensation
 * roughly 2.3x too weak while heading compensation used the ideal
 * model — the two disagreed. Ratio form keeps table and heading on
 * one scale, and scaling both motors by one ratio preserves the
 * main/counter ratio (spin) instead of drifting it with velocity.
 *
 * <p>Angular velocity: the target heading is the desired chassis
 * heading <em>at ball exit</em>. {@code predictedHeadingErrorRad}
 * compares it against {@code heading + omega * releaseDelay} — the
 * heading the chassis will actually have when the ball leaves if the
 * current turn rate holds — which is what feed gates should check
 * (at the 30 deg/s gate limit and 0.15 s delay, rotation before exit
 * is 4.5 deg, larger than the 3 deg heading tolerance).
 * {@code desiredHeadingRateRadPerSec} is the bearing rate
 * {@code -tangential / d}: how fast the aim point itself rotates as
 * the robot translates, for heading-controller feedforward. The
 * shooter-offset tangential velocity ({@code omega x r}) is already
 * inside {@code vx/vy} via {@link SotmVelocityFilter}.
 *
 * <p>Degrade, don't throw: too close for the fixed angle, tangential
 * speed beyond any launch speed that also satisfies height, or
 * non-finite input all return {@code feasible = false} with ratio 0
 * ("do not shoot") and the raw bearing as target.
 */
public final class SotmSolver {
    private SotmSolver() {
    }

    public static final class Solution {
        public final boolean feasible;
        /** Robot velocity toward the goal (in/s), ungained. */
        public final double radialVelocity;
        /** Robot velocity left of the shot line (in/s), ungained. */
        public final double tangentialVelocity;
        /** Aim rotation from the raw bearing (rad); against the drift. */
        public final double headingOffsetRad;
        /** Desired chassis heading at ball exit (rad, [0, 2pi)). */
        public final double targetHeadingRad;
        /** Multiply stationary wheel ticks by this; 0 when infeasible. */
        public final double launchSpeedRatio;
        /** Solved projectile flight time (s); NaN when infeasible. */
        public final double flightTimeSec;
        /** Bearing rate from translation (rad/s), for turn feedforward. */
        public final double desiredHeadingRateRadPerSec;
        /** Target minus predicted heading at exit (rad, signed). */
        public final double predictedHeadingErrorRad;

        private Solution(boolean feasible, double radialVelocity, double tangentialVelocity,
                         double headingOffsetRad, double targetHeadingRad,
                         double launchSpeedRatio, double flightTimeSec,
                         double desiredHeadingRateRadPerSec,
                         double predictedHeadingErrorRad) {
            this.feasible = feasible;
            this.radialVelocity = radialVelocity;
            this.tangentialVelocity = tangentialVelocity;
            this.headingOffsetRad = headingOffsetRad;
            this.targetHeadingRad = targetHeadingRad;
            this.launchSpeedRatio = launchSpeedRatio;
            this.flightTimeSec = flightTimeSec;
            this.desiredHeadingRateRadPerSec = desiredHeadingRateRadPerSec;
            this.predictedHeadingErrorRad = predictedHeadingErrorRad;
        }
    }

    /**
     * Solves one moving shot. {@code distance} and {@code bearingRad}
     * are from the predicted release pose to the goal; {@code vx/vy}
     * are field-frame robot velocity (in/s, shooter-offset corrected);
     * {@code omega} is heading rate (rad/s); {@code headingRad} is the
     * current chassis heading. Gain and release delay are the live
     * tunables, passed in so this stays pure and testable.
     */
    public static Solution solve(double distance, double bearingRad,
                                 double vx, double vy, double omega, double headingRad,
                                 double inheritanceGain, double releaseDelaySec,
                                 double maxLaunchSpeedRatio) {
        double cosB = Math.cos(bearingRad);
        double sinB = Math.sin(bearingRad);
        double radial = vx * cosB + vy * sinB;
        double tangential = -vx * sinB + vy * cosB;
        double desiredRate = distance > 0.0 ? -tangential / distance : 0.0;
        double predictedHeading = headingRad + omega * releaseDelaySec;

        double angleDeg = Constants.Shooter.ShotCalc.LAUNCH_ANGLE_DEG;
        double stationaryLaunch = ProjectileShotCalc.launchSpeed(
                distance, angleDeg,
                Constants.Shooter.ShotCalc.LAUNCH_HEIGHT_IN,
                Constants.Shooter.ShotCalc.GOAL_HEIGHT_IN);
        if (!Double.isFinite(stationaryLaunch) || !Double.isFinite(vx)
                || !Double.isFinite(vy) || !Double.isFinite(omega)
                || !Double.isFinite(headingRad) || !Double.isFinite(inheritanceGain)) {
            return infeasible(radial, tangential, bearingRad, desiredRate, predictedHeading);
        }

        double cosC = Math.cos(Math.toRadians(angleDeg));
        double stationaryHorizontal = stationaryLaunch * cosC;
        double vRadial = inheritanceGain * radial;
        double vTangential = inheritanceGain * tangential;

        Double horizontal = solveHorizontalLaunchSpeed(distance, vRadial, vTangential, angleDeg);
        if (horizontal == null) {
            return infeasible(radial, tangential, bearingRad, desiredRate, predictedHeading);
        }
        double ratio = horizontal / stationaryHorizontal;
        if (!(ratio <= maxLaunchSpeedRatio)) {
            return infeasible(radial, tangential, bearingRad, desiredRate, predictedHeading);
        }
        double headingOffset = Math.asin(clamp(-vTangential / horizontal, -1.0, 1.0));
        double targetHeading = Angle.normalize(bearingRad + headingOffset);
        double alongSpeed = Math.sqrt(Math.max(
                horizontal * horizontal - vTangential * vTangential, 0.0)) + vRadial;
        return new Solution(true, radial, tangential, headingOffset, targetHeading,
                ratio, distance / alongSpeed,
                desiredRate, Angle.normalizeSigned(targetHeading - predictedHeading));
    }

    private static Solution infeasible(double radial, double tangential, double bearingRad,
                                       double desiredRate, double predictedHeading) {
        double target = Angle.normalize(bearingRad);
        return new Solution(false, radial, tangential, 0.0, target, 0.0, Double.NaN,
                desiredRate, Angle.normalizeSigned(target - predictedHeading));
    }

    /**
     * Horizontal launch speed L satisfying the height equation, or
     * null when no L does. L must exceed |vTangential| for the
     * direction equation to have a solution at all.
     */
    private static Double solveHorizontalLaunchSpeed(double distance, double vRadial,
                                                     double vTangential, double angleDeg) {
        double lo = Math.abs(vTangential) + 0.01;
        double hi = Math.max(400.0, lo * 2.0);
        // Scan for the first upward crossing of heightError, then bisect.
        // A closed form is a quartic; this is deterministic and cheap
        // (96 evaluations of a few flops, twice per loop tick).
        int steps = 96;
        double prevL = lo;
        double prevError = heightError(prevL, distance, vRadial, vTangential, angleDeg);
        if (prevError >= 0.0) {
            // Even the slowest launch that cancels tangential drift
            // overshoots the goal height; no exact shot exists.
            return null;
        }
        for (int i = 1; i <= steps; i++) {
            double l = lo + (hi - lo) * i / steps;
            double error = heightError(l, distance, vRadial, vTangential, angleDeg);
            if (error >= 0.0) {
                double a = prevL;
                double b = l;
                for (int j = 0; j < 60; j++) {
                    double mid = 0.5 * (a + b);
                    if (heightError(mid, distance, vRadial, vTangential, angleDeg) < 0.0) {
                        a = mid;
                    } else {
                        b = mid;
                    }
                }
                return 0.5 * (a + b);
            }
            prevL = l;
            prevError = error;
        }
        return null;
    }

    /** Ball height at the goal plane minus goal height, for launch L. */
    private static double heightError(double horizontalLaunch, double distance,
                                      double vRadial, double vTangential, double angleDeg) {
        double alongSpeed = Math.sqrt(Math.max(
                horizontalLaunch * horizontalLaunch - vTangential * vTangential, 0.0)) + vRadial;
        if (!(alongSpeed > 1.0)) {
            return Double.NEGATIVE_INFINITY;
        }
        double tof = distance / alongSpeed;
        double verticalSpeed = horizontalLaunch * Math.tan(Math.toRadians(angleDeg));
        double height = Constants.Shooter.ShotCalc.LAUNCH_HEIGHT_IN
                + verticalSpeed * tof
                - 0.5 * Constants.Shooter.ShotCalc.GRAVITY_IN_PER_S2 * tof * tof;
        return height - Constants.Shooter.ShotCalc.GOAL_HEIGHT_IN;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
