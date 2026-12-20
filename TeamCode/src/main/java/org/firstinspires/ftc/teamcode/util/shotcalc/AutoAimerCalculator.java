package org.firstinspires.ftc.teamcode.util.shotcalc;

import static org.firstinspires.ftc.teamcode.util.math.MathUtils.DEG_TO_RAD;


import androidx.annotation.NonNull;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.limelightvision.LLResult;

import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;
import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.teamcode.planners.Constants;

public class AutoAimerCalculator {
    public boolean useFollowerHold;
    public boolean pedro = true;
    com.rmsftc.utils.math.Pose correctedPose;
    public Field.HiveState hiveState;

    double targetHeading = 0;
    public double turningpower = 0;
    AllianceColor color;
    // Last SOTM solve (null until the first SOTM-on update) and the
    // horizons/flag it was computed with, for feed gates and turn
    // feedforward. Target heading is desired at ball exit, not now.
    private SotmSolver.Solution lastSolution;
    private double lastReleaseDelaySec;
    private boolean lastSotm;

    public AutoAimerCalculator(AllianceColor allianceColor) {
        this.color = allianceColor;
        this.hiveState = Field.HiveState.UNTIPPED;
    }

    /**
     * Pedro auto-aim with the shoot-on-the-move flag. When {@code sotm} is
     * false the robot is treated as stationary: the heading is the raw
     * bearing from the current pose, with no latency pose prediction and no
     * velocity compensation. When true, the pose is predicted forward by
     * the latency and the heading is rotated against the robot's sideways
     * drift (same vector equation the shot calculators use). This is the
     * heading third of the single SOTM master flag ({@code Shooter.useSotm});
     * the other two thirds (wheel-speed compensation, pose-at-release) live
     * in the shot calculators and read the same flag.
     */
    public void updatePedro(Pose robotPose, Velocity velocity, double latencySeconds, boolean sotm) {
        updatePedro(robotPose, velocity, latencySeconds, latencySeconds, sotm);
    }

    /**
     * As {@link #updatePedro(Pose, Velocity, double, boolean)}, with the
     * two horizons separated. {@code latencySeconds} (one loop dt) drives
     * {@code correctedPose}, which park/leave/end-pose code reads as
     * "where the robot is" — predicting that by the release delay would
     * corrupt those. {@code releaseDelaySeconds} (feed command to ball
     * exit) drives only the aim: the bearing is taken from the predicted
     * release pose, with full (ungained) velocity, because the robot
     * really travels that far before the ball leaves.
     */
    public void updatePedro(Pose robotPose, Velocity velocity, double latencySeconds,
                            double releaseDelaySeconds, boolean sotm) {
        updatePedro(robotPose, velocity, velocity, latencySeconds, releaseDelaySeconds, sotm);
    }

    /**
     * As above, with raw and conditioned velocity separated:
     * {@code velocity} (raw localizer) predicts {@code correctedPose};
     * {@code sotmVelocity} (filtered/deadbanded/offset-corrected) drives
     * the release-pose aim and heading compensation, where noise would
     * otherwise wander the target heading.
     */
    public void updatePedro(Pose robotPose, Velocity velocity, Velocity sotmVelocity,
                            double latencySeconds, double releaseDelaySeconds, boolean sotm) {
        if (robotPose == null || velocity == null || sotmVelocity == null) {
            throw new IllegalArgumentException("Robot pose and velocity are required for Pedro auto-aim.");
        }
        if (!Double.isFinite(latencySeconds) || latencySeconds < 0.0
                || !Double.isFinite(releaseDelaySeconds) || releaseDelaySeconds < 0.0) {
            throw new IllegalArgumentException("Auto-aim latency must be finite and nonnegative.");
        }
        this.pedro = true;
        this.lastSotm = sotm;
        this.lastReleaseDelaySec = releaseDelaySeconds;
        correctedPose = sotm
                ? PoseFactory.of(robotPose).exp(velocity, latencySeconds)
                : PoseFactory.of(robotPose);
        com.rmsftc.utils.math.Pose aimPose = sotm
                ? PoseFactory.of(robotPose).exp(sotmVelocity, releaseDelaySeconds)
                : correctedPose;
        Pose hivePose = hiveState.goalPose(color);
        targetHeading = Angle.normalize(Math.atan2(
                hivePose.y() - aimPose.y(),
                hivePose.x() - aimPose.x()
        ));
        if (!sotm) {
            lastSolution = null;
            return;
        }
        // Shoot-on-the-move: coupled fixed-angle solve (SotmSolver) —
        // radial velocity changes flight time and therefore the launch
        // speed that still arrives at goal height, tangential velocity
        // rotates the aim heading against the drift, and omega leads
        // the predicted heading at exit. Infeasible keeps the raw
        // bearing: this runs every tick and must never throw. The
        // wheel-speed third of the same solve lives in the shot
        // calculators, which scale table ticks by launchSpeedRatio.
        double distance = Math.hypot(
                hivePose.x() - aimPose.x(),
                hivePose.y() - aimPose.y());
        lastSolution = SotmSolver.solve(distance, targetHeading,
                sotmVelocity.vx, sotmVelocity.vy, sotmVelocity.omega,
                robotPose.heading(), SotmTuning.INHERITANCE_GAIN.get(),
                releaseDelaySeconds,
                SotmTuning.MAX_LAUNCH_SPEED_RATIO.get());
        if (lastSolution.feasible) {
            targetHeading = lastSolution.targetHeadingRad;
        }
    }

    /** SOTM off: stationary aim (raw bearing, no pose prediction). */
    public void updatePedro(Pose robotPose, Velocity velocity, double latencySeconds) {
        updatePedro(robotPose, velocity, latencySeconds, false);
    }

    public void updatePedro(Pose robotPose, Velocity velocity) {
        updatePedro(robotPose, velocity, 0.0);
    }

    public void setHiveState(Field.HiveState newHiveState) {
        this.hiveState = newHiveState;
    }
    public void updateLimelight(LLResult llResult, Velocity velocity, double latencySeconds) {
        this.updateLimelight(llResult, velocity, hiveState, latencySeconds);
    }

    public void updateLimelight(LLResult llResult, Velocity velocity, Field.HiveState hiveState) {
        updateLimelight(llResult, velocity, hiveState, 0.0);
    }

    public void updateLimelight(LLResult llResult, Velocity velocity, Field.HiveState hiveState,
                                double latencySeconds) {
        if (llResult == null || velocity == null || hiveState == null) {
            throw new IllegalArgumentException("Limelight result, velocity, and hive state are required for auto-aim.");
        }
        if (!Double.isFinite(latencySeconds) || latencySeconds < 0.0) {
            throw new IllegalArgumentException("Auto-aim latency must be finite and nonnegative.");
        }
        this.pedro = false;
        this.hiveState = hiveState;
        this.turningpower = Math.toRadians(llResult.getTx()) - velocity.omega * latencySeconds;
    }

    public double getTargetHeading() {
        return targetHeading;
    }

    /** Last coupled SOTM solve, or null when SOTM is off / not yet run. */
    public SotmSolver.Solution getLastSolution() {
        return lastSolution;
    }

    /**
     * How fast the aim heading itself is rotating from translation
     * (rad/s); 0 when SOTM is off. Heading-controller feedforward.
     */
    public double getDesiredHeadingRate() {
        return lastSolution != null ? lastSolution.desiredHeadingRateRadPerSec : 0.0;
    }

    /**
     * Heading the chassis will have at ball exit if the current turn
     * rate holds: {@code heading + omega * releaseDelay} with SOTM on,
     * the heading itself with SOTM off. Feed gates compare the target
     * (desired at exit) against this, not against the heading now.
     */
    public double predictedHeadingAtRelease(double currentHeading, double omega) {
        return lastSotm ? currentHeading + omega * lastReleaseDelaySec : currentHeading;
    }

    public void initializeCorrectedPose(Pose robotPose) {
        if (robotPose == null) {
            throw new IllegalArgumentException("Robot pose is required to initialize corrected pose.");
        }
        correctedPose = PoseFactory.of(robotPose);
    }

    public com.rmsftc.utils.math.Pose getCorrectedPose() {
        return correctedPose;
    }

    public com.rmsftc.utils.math.Pose getCorrectedPoseOrFallback(Pose fallbackPose) {
        if (correctedPose == null) {
            initializeCorrectedPose(fallbackPose);
        }
        return correctedPose;
    }

    @NonNull
    public String getDebugString() {return "namaste. Your mode is "+ (pedro ? "Pedro Heading" : "Limelight") +" \nyour target heading is "+ getTargetHeading()/DEG_TO_RAD;}

    public double calculateTurningPower(double currentHeading) {
        return calculateTurningPower(currentHeading, targetHeading);
    }

    /** Same, against an explicit target (e.g. with live heading trim applied). */
    public double calculateTurningPower(double currentHeading, double targetHeading) {
        return calculateTurningPower(currentHeading, targetHeading, 0.0, 0.0);
    }

    /**
     * Turning power with angular-velocity lead and aim-rate
     * feedforward (the fixed-shooter form of BeepBot99's turret
     * {@code -turningGain * omega} lead). The proportional term acts
     * on the predicted heading error at ball exit —
     * {@code target - (heading + omega * releaseDelay)} — so a chassis
     * already rotating onto the target is not driven past it, and the
     * feedforward term ({@code SotmTuning.HEADING_RATE_FEEDFORWARD},
     * power per rad/s, default 0 until swept) supplies the steady
     * turn power to track an aim point that rotates as the robot
     * translates. SOTM off: plain proportional on current error.
     */
    public double calculateTurningPower(double currentHeading, double targetHeading,
                                        double omega, double desiredHeadingRate) {
        if (!pedro) {
            return clamp(turningpower * Constants.Shooter.Aimer.TURNING_POWER_GAIN);
        }
        // normalizeSigned, not normalize: the error must keep its sign, or a
        // heading above the target reads as a large positive error and the
        // robot turns the wrong way (clamped to full power).
        double error = Angle.normalizeSigned(
                targetHeading - predictedHeadingAtRelease(currentHeading, omega));
        double result = error * Constants.Shooter.Aimer.TURNING_POWER_GAIN
                + (lastSotm ? SotmTuning.HEADING_RATE_FEEDFORWARD.get() * desiredHeadingRate : 0.0);
        return clamp(result);
    }

    private double clamp(double value) {
        return Math.max(-Constants.Shooter.Aimer.TURNING_POWER_MAX, Math.min(Constants.Shooter.Aimer.TURNING_POWER_MAX, value));
    }
}
