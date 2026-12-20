package org.firstinspires.ftc.teamcode.util.shotcalc;

import org.firstinspires.ftc.teamcode.planners.Constants;

/**
 * Constant-angle projectile model shared by the ideal and table shot paths
 * (Desmos form, consistent inches) + robot-velocity compensation.
 *
 * <p>Model: fixed launch angle {@code c}, launch height {@code h0}, goal height
 * {@code h1} (BIOBUZZ hive opening center, 59.55 in above the tiles — manual
 * Fig 9-10: opening 53.5–65.6 in), horizontal distance {@code d},
 * {@code g = 386.09 in/s^2}. The ball must pass through the goal, so
 * {@code u^2 = g d^2 / (2 cos^2(c) (d tan(c) - (h1 - h0)))} and
 * {@code tof = d / (u cos(c))}. Wheel ticks/s = {@code u / (2 pi r) * 28}.
 *
 * <p>The Desmos model this comes from is Shlok's own (co-authored with ChatGPT).
 * Its angle 62.7 deg sits inside the fit family (c = 60–69 deg, h0 = 7–25 in,
 * r = 1.05–1.2 in, max error ~0.5% against the 3-point main table). The same
 * formula with the entry angle fixed instead of the launch angle is what 11329
 * ICE Robotics runs as PHYSICAL and what 23435 Gyrobotic Droids derives in
 * "Hood Angle and Velocity Calcs" — three teams, one equation.
 *
 * <p>Velocity compensation lives in {@link SotmSolver}: radial robot
 * velocity changes flight time (and therefore the launch speed that
 * still arrives at goal height at a fixed launch angle), tangential
 * velocity rotates the aim heading. This class is the stationary
 * model both paths anchor to.
 *
 * <p>Degrade, don't throw: {@link #launchSpeed} returns {@code NaN} when the
 * fixed angle cannot reach the goal from this distance (too close — the rise
 * exceeds {@code d tan(c)}), and the compensation returns a non-positive
 * launch speed when the robot is already moving faster than the ball needs to
 * go. Callers turn those into "do not shoot" (0 ticks) or keep the raw
 * bearing — never an exception. The shooter loop and the aimer update call
 * into here with no guard, and the shooter's up-to-speed gate is false at a
 * zero target, so an infeasible shot times out instead of firing a wrong ball
 * or killing the OpMode.
 */
public final class ProjectileShotCalc {
    private ProjectileShotCalc() {
    }

    // Model constants live in Constants.Shooter.ShotCalc (gravity, launch
    // angle/height, goal height, wheel radius, counter-roller ratio); the
    // ticks/rev lives in Constants.Shooter.SmartFlywheel.
    // MEASURE — replace with the robot's real numbers before trusting this.
    // Starting point from the table fit (see shotcalc-model-draft/README.md):
    // (62.7 deg, 19 in, 1.1 in) with H = 59.55 in.
    // TODO: tune — the counter-roller table is non-monotonic (940 at 40 in,
    // 880 at 69.5 in) and needs re-measuring before the ratio means anything.
    // 23435's flywheel calibration (range inversion + line fit) is a concrete
    // method for pinning it.

    /**
     * Launch speed (in/s) for a stationary shot at horizontal distance
     * {@code d}. Returns {@code NaN} when the fixed angle cannot reach the
     * goal from this distance (needs {@code d * tan(c) > h1 - h0}).
     */
    public static double launchSpeed(double distance, double angleDeg, double launchHeight, double goalHeight) {
        double c = Math.toRadians(angleDeg);
        double rise = goalHeight - launchHeight;
        double denom = 2.0 * Math.cos(c) * Math.cos(c) * (distance * Math.tan(c) - rise);
        if (!(denom > 0.0)) {
            return Double.NaN;
        }
        return Math.sqrt(Constants.Shooter.ShotCalc.GRAVITY_IN_PER_S2 * distance * distance / denom);
    }

    /** Projectile flight time (s) for a shot at horizontal distance {@code d}. */
    public static double flightTime(double distance, double launchSpeed, double angleDeg) {
        return distance / (launchSpeed * Math.cos(Math.toRadians(angleDeg)));
    }

    public static double ticksPerSecond(double linearSpeedInPerS, double wheelRadiusIn) {
        return linearSpeedInPerS / (2.0 * Math.PI * wheelRadiusIn) * Constants.Shooter.SmartFlywheel.TICKS_PER_REV;
    }

    public static double linearSpeed(double ticksPerSecond, double wheelRadiusIn) {
        return ticksPerSecond / Constants.Shooter.SmartFlywheel.TICKS_PER_REV * 2.0 * Math.PI * wheelRadiusIn;
    }

}
