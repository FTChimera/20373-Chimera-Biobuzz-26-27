package org.firstinspires.ftc.teamcode.util.shotcalc;



import com.pedropathing.math.Velocity;

import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;

import java.util.Objects;

public class ShotContext {
    public Pose robotPose;
    public Velocity velocity;
    public double dt;

    public Field.HiveState hiveState;
    public AllianceColor allianceColor;
    public boolean sotm;
    /**
     * Optional SOTM solve already computed this loop (AutoAimerCalculator
     * solves for heading; the shot calculator needs the same solution's
     * launch-speed ratio). When set, calculators reuse it instead of
     * solving a second time per loop. Null = solve in the calculator.
     * Caller must only pass a solution from the same tick/inputs.
     */
    public SotmSolver.Solution sotmSolution;

    public double distanceToTarget() {
        validate();
        return robotPose.distance(targetPose());
    }

    public double angleToTarget() {
        validate();
        return Math.atan2(targetPose().y() - robotPose.y(), targetPose().x() - robotPose.x());
    }

    public Pose targetPose() {
        validateBaseFields();
        return hiveState.goalPose(allianceColor);
    }

    /**
     * Predicts the pose at ball release. The horizon ({@code dt}) is the
     * release delay — feed command to ball exit, transfer included
     * ({@code SotmTuning.RELEASE_DELAY_SEC}) — not one loop period and
     * not projectile flight time. Full velocity: the robot really
     * travels this far before the ball leaves; the inheritance gain
     * applies only to the launch-vector compensation.
     */
    public Pose poseAtRelease() {
        validate();
        return sotm ? robotPose.exp(velocity, dt) : Pose.fromPedro(robotPose);
    }

    public void validate() {
        validateBaseFields();
        if (!Double.isFinite(dt) || dt < 0.0) {
            throw new IllegalArgumentException("Shot calculation latency must be finite and nonnegative.");
        }
        if (sotm) {
            Objects.requireNonNull(velocity, "Velocity is required when shoot-on-move is enabled.");
            if (!Double.isFinite(velocity.vx) || !Double.isFinite(velocity.vy)
                    || !Double.isFinite(velocity.omega)) {
                throw new IllegalArgumentException("Shoot-on-move velocity must be finite.");
            }
        }
    }

    private void validateBaseFields() {
        Objects.requireNonNull(robotPose, "Robot pose is required for shot calculation.");
        Objects.requireNonNull(hiveState, "Hive state is required for shot calculation.");
        Objects.requireNonNull(allianceColor, "Alliance color is required for shot calculation.");
        if (!Double.isFinite(robotPose.x()) || !Double.isFinite(robotPose.y())
                || !Double.isFinite(robotPose.heading())) {
            throw new IllegalArgumentException("Shot calculation pose must be finite.");
        }
        if (allianceColor.isUnknown()) {
            throw new IllegalArgumentException("Shot calculation requires RED or BLUE alliance.");
        }
    }

    public ShotContext copy() {
        ShotContext copy = new ShotContext();
        copy.robotPose = robotPose;
        copy.velocity = velocity;
        copy.hiveState = hiveState;
        copy.allianceColor = allianceColor;
        copy.sotm = sotm;
        copy.dt = dt;
        copy.sotmSolution = sotmSolution;
        return copy;
    }
}
