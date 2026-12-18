package org.firstinspires.ftc.teamcode.util.shotcalc;

import com.pedropathing.math.Velocity;

/**
 * Velocity conditioning for shoot-on-the-move: EMA filter, stationary
 * deadband, and the shooter-offset tangential term.
 *
 * <p>Raw localizer velocity noise fed straight into the aim heading is a
 * known stationary-jitter amplifier, so SOTM reads this filtered copy
 * instead of {@code follower.localizer.velocity()} directly. The EMA
 * weight and deadband are live tunables ({@link SotmTuning}); alpha 1.0
 * is raw velocity. Below the deadband the filtered velocity reads
 * exactly zero, so stationary aim and wheel speed are untouched.
 *
 * <p>The tangential term adds {@code omega x r_shooter}: chassis-aim
 * rotates deliberately, and an off-center shooter exit swings with
 * velocity {@code omega * (-rY, rX)} in the field frame, where
 * {@code r} is the exit offset rotated from the robot frame by the
 * current heading. Offsets default to 0 until tape-measured, which
 * disables the term.
 *
 * <p>One instance per Robot, updated once per loop tick before the
 * aimer and shooter read it. Not thread-safe; loop thread only.
 */
public final class SotmVelocityFilter {
    private double filteredVx;
    private double filteredVy;
    private double filteredOmega;
    private boolean initialized;
    private Velocity latest = Velocity.zero();

    /**
     * Feeds one raw velocity sample and returns the conditioned velocity
     * (filtered, deadbanded, offset-corrected), field frame in/s and
     * rad/s. Non-finite samples are ignored — the last good value stands,
     * so one bad localizer tick cannot poison the EMA.
     */
    public Velocity update(Velocity raw, double headingRad) {
        if (raw == null || !Double.isFinite(raw.vx) || !Double.isFinite(raw.vy)
                || !Double.isFinite(raw.omega) || !Double.isFinite(headingRad)) {
            return latest;
        }
        double alpha = SotmTuning.VELOCITY_FILTER_ALPHA.get();
        if (!initialized) {
            filteredVx = raw.vx;
            filteredVy = raw.vy;
            filteredOmega = raw.omega;
            initialized = true;
        } else {
            filteredVx += alpha * (raw.vx - filteredVx);
            filteredVy += alpha * (raw.vy - filteredVy);
            filteredOmega += alpha * (raw.omega - filteredOmega);
        }
        double vx = filteredVx;
        double vy = filteredVy;
        if (Math.hypot(vx, vy) < SotmTuning.VELOCITY_DEADBAND_IN_PER_SEC.get()) {
            vx = 0.0;
            vy = 0.0;
        }
        // omega x r, r rotated robot->field by heading.
        double rForward = SotmTuning.SHOOTER_OFFSET_FORWARD_IN.get();
        double rLeft = SotmTuning.SHOOTER_OFFSET_LEFT_IN.get();
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double rFieldX = rForward * cos - rLeft * sin;
        double rFieldY = rForward * sin + rLeft * cos;
        vx += -filteredOmega * rFieldY;
        vy += filteredOmega * rFieldX;
        latest = new Velocity(vx, vy, filteredOmega);
        return latest;
    }

    /** Last conditioned velocity; zero before the first good sample. */
    public Velocity latest() {
        return latest;
    }

    /** Clears filter state; next sample re-initializes the EMA. */
    public void reset() {
        initialized = false;
        filteredVx = 0.0;
        filteredVy = 0.0;
        filteredOmega = 0.0;
        latest = Velocity.zero();
    }
}
