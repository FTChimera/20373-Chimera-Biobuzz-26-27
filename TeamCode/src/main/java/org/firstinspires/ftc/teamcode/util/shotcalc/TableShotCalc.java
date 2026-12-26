package org.firstinspires.ftc.teamcode.util.shotcalc;

import org.firstinspires.ftc.teamcode.planners.Constants;

import org.firstinspires.ftc.teamcode.util.interpolation.Interpolate;
import org.firstinspires.ftc.teamcode.util.math.MathUtils;

import java.util.List;
import java.util.Locale;

public class TableShotCalc implements ShotCalculator {
    String debug = "";
    // Shot tables live in Constants.Shooter.Table (read-only listOf).
    // interpolate() only reads them; nothing mutates them.

    @Override
    public ShotSolution calculateShot(ShotContext context) {
        if (context == null) {
            throw new IllegalArgumentException("Shot context is required.");
        }
        debug = "";
        ShotContext ctx = context.copy();
        ctx.validate();
        debug+= ("SOTM: "); debug+=(ctx.sotm);
        if (ctx.sotm) {
            ctx.robotPose = ctx.poseAtRelease();
        }
        double distanceToTarget = ctx.distanceToTarget();
        debug+=("\ndistanceToTarget: ");debug+=(String.format(Locale.US, "(%.2f)", distanceToTarget));
        if (ctx.sotm && !inTableRange(distanceToTarget)) {
            // Motion feed gate: outside the calibrated table range the
            // clamped speed is a guess, and on the move a guessed speed
            // plus compensation is a miss. 0 ticks = do not shoot (the
            // up-to-speed gate stays false, so auto-fire never feeds).
            // Stationary shots keep the old clamping behavior — auto
            // poses are known and may sit outside the table.
            debug+=("\noutside table range: no shot");
            return recordSolution(new ShotSolution(0.0, 0.0));
        }
        double mainVelocity = interpolate(Constants.Shooter.Table.shooterMap, distanceToTarget);
        double counterRollerVelocity = interpolate(Constants.Shooter.Table.counterRollerMap, distanceToTarget);
        if (ctx.sotm && ctx.velocity != null) {
            // Shoot-on-the-move: coupled fixed-angle solve (SotmSolver).
            // Both table speeds scale by the one launch-speed ratio, so
            // the main/counter ratio (spin) is preserved and no
            // ticks-to-launch-speed radius conversion is needed. A shot
            // that cannot be made degrades to 0 ticks ("do not shoot")
            // instead of throwing — the shooter loop calls this with
            // no guard. Heading third: AutoAimerCalculator.updatePedro.
            // Reuse the auto-aimer's same-tick solve when provided:
            // heading and wheel speed then come from one solve, not two.
            SotmSolver.Solution solution = ctx.sotmSolution != null
                    ? ctx.sotmSolution
                    : SotmSolver.solve(
                            distanceToTarget, ctx.angleToTarget(),
                            ctx.velocity.vx, ctx.velocity.vy, ctx.velocity.omega,
                            ctx.robotPose.heading(), SotmTuning.INHERITANCE_GAIN.get(),
                            ctx.dt, SotmTuning.MAX_LAUNCH_SPEED_RATIO.get());
            debug += ("\nsotm ratio: ") + (solution.launchSpeedRatio)
                    + (" tof: ") + (solution.flightTimeSec);
            mainVelocity *= solution.launchSpeedRatio;
            counterRollerVelocity *= solution.launchSpeedRatio;
        }
        return recordSolution(new ShotSolution(mainVelocity, counterRollerVelocity));
    }

    /**
     * True when {@code distance} is inside both tables' calibrated range
     * (the overlap of shooterMap and counterRollerMap spans).
     */
    static boolean inTableRange(double distance) {
        double min = Math.max(Constants.Shooter.Table.shooterMap.get(0).distance,
                Constants.Shooter.Table.counterRollerMap.get(0).distance);
        double max = Math.min(
                Constants.Shooter.Table.shooterMap.get(Constants.Shooter.Table.shooterMap.size() - 1).distance,
                Constants.Shooter.Table.counterRollerMap.get(Constants.Shooter.Table.counterRollerMap.size() - 1).distance);
        return distance >= min && distance <= max;
    }

    /** Interpolates a distance -> velocity table, clamping outside its range. */
    private double interpolate(List<TableEntry> map, double distanceToTarget) {
        if (distanceToTarget <= map.get(0).distance) {
            return map.get(0).flywheelTicksPerSecond;
        }
        for (int i = 1; i < map.size(); i++) {
            TableEntry entry = map.get(i);
            if (distanceToTarget <= entry.distance) {
                TableEntry last = map.get(i - 1);
                double d0 = last.distance;
                double d1 = entry.distance;
                double r0 = last.flywheelTicksPerSecond;
                double r1 = entry.flywheelTicksPerSecond;
                double ratio = (distanceToTarget - d0) / (d1 - d0);

                return Interpolate.func(ratio, r0, r1, MathUtils.func.smoothFunc());
            }
        }

        TableEntry last = map.get(map.size() - 1);
        return last.flywheelTicksPerSecond;
    }

    private ShotSolution recordSolution(ShotSolution solution) {
        debug+=("\nsolution ticks/sec: main=");debug+=(solution.flywheelTicksPerSecond);
        debug+=(" counter=");debug+=(solution.counterRollerTicksPerSecond);
        return solution;
    }

    @Override
    public String getDebugString() {
        return debug;
    }

    public static class TableEntry {
        public double distance;
        public double flywheelTicksPerSecond;

        public TableEntry(double distance, double flywheelTicksPerSecond) {
            if (!Double.isFinite(distance) || distance < 0.0
                    || !Double.isFinite(flywheelTicksPerSecond) || flywheelTicksPerSecond < 0.0) {
                throw new IllegalArgumentException("Shot-table distance and velocities must be finite and nonnegative.");
            }
            this.distance = distance;
            this.flywheelTicksPerSecond = flywheelTicksPerSecond;
        }
    }
}
