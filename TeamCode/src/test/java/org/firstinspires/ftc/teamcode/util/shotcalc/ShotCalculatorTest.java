package org.firstinspires.ftc.teamcode.util.shotcalc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Velocity;

import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;
import org.junit.Test;

import java.util.List;

public class ShotCalculatorTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void calculatesTargetDistanceAndHeading() {
        ShotContext context = pollenContext(new Pose(30, 60, 0));

        // Red untipped goal moved to (58.75, 60) with the hive bases.
        assertEquals(28.75, context.distanceToTarget(), EPSILON);
        assertEquals(0.0, context.angleToTarget(), EPSILON);
    }

    @Test
    public void interpolatesPollenShotInEncoderTicksPerSecond() {
        ShotContext context = pollenContext(new Pose(20, 60, 0));
        double distance = context.distanceToTarget();
        // Premise: the shot distance lands inside both calibrated tables,
        // so both speeds are interpolated, not clamped. Expectations are
        // derived from the live tables (tableSpeed below), so retuning
        // table values does not break this test; it pins the smoothstep
        // interpolation and the distance, not today's numbers.
        assertTrue(distance > Constants.Shooter.Table.shooterMap.get(0).distance
                && distance < lastEntry(Constants.Shooter.Table.shooterMap).distance);
        assertTrue(distance > Constants.Shooter.Table.counterRollerMap.get(0).distance
                && distance < lastEntry(Constants.Shooter.Table.counterRollerMap).distance);

        ShotSolution solution = ShotCalculator.table().calculateShot(context);

        assertEquals(tableSpeed(Constants.Shooter.Table.shooterMap, distance),
                solution.flywheelTicksPerSecond, EPSILON);
        assertEquals(tableSpeed(Constants.Shooter.Table.counterRollerMap, distance),
                solution.counterRollerTicksPerSecond, EPSILON);
    }

    @Test
    public void idealCalculatorUsesProjectileModel() {
        ShotContext context = pollenContext(new Pose(20, 60, 0));

        ShotSolution solution = ShotCalculator.ideal().calculateShot(context);

        // Distance to the red untipped goal (58.75, 60) is 38.75 in. Fixed-angle
        // projectile (c = 64.0 deg, h0 = 12.0 in, H = 59.55 in, r = 2.83 in):
        // u = sqrt(g d^2 / (2 cos^2(c) (d tan(c) - (H - h0)))) = 217.455 in/s,
        // ticks = u / (2 pi r) * 28 = 342.421. Counter roller is the main
        // speed times COUNTER_ROLLER_RATIO (0.9 until it is re-measured).
        assertEquals(342.4209698540066, solution.flywheelTicksPerSecond, EPSILON);
        assertEquals(308.17887286860594, solution.counterRollerTicksPerSecond, EPSILON);
    }

    @Test
    public void compensatesShotOnMoveForLatencyAndRobotVelocity() {
        ShotContext context = pollenContext(new Pose(20, 60, 0));
        context.sotm = true;
        context.dt = 0.05;
        context.velocity = new Velocity(30, 0, 0);

        ShotSolution solution = ShotCalculator.table().calculateShot(context);

        // Release pose is (20 + 30 * 0.05, 60) = (21.5, 60); the tables are
        // read at the release distance, then each table speed is compensated
        // for the robot velocity the ball inherits (compensatedTicks below,
        // derived from the live tables and shot constants so table retunes
        // do not break this). Driving straight at the goal, the wheels spin
        // slower than the stationary table speed.
        Pose release = context.poseAtRelease();
        double releaseDistance = release.distance(context.targetPose());
        double stationaryMain = tableSpeed(Constants.Shooter.Table.shooterMap, releaseDistance);
        double stationaryCounter = tableSpeed(Constants.Shooter.Table.counterRollerMap, releaseDistance);
        assertEquals(compensatedTicks(stationaryMain, context, release),
                solution.flywheelTicksPerSecond, EPSILON);
        assertEquals(compensatedTicks(stationaryCounter, context, release),
                solution.counterRollerTicksPerSecond, EPSILON);
        assertTrue(solution.flywheelTicksPerSecond < stationaryMain);
        assertTrue(solution.counterRollerTicksPerSecond < stationaryCounter);
    }

    @Test
    public void infeasibleShotOnMoveReturnsZeroVelocity() {
        ShotContext context = pollenContext(new Pose(20, 60, 0));
        context.sotm = true;
        context.dt = 0.05;
        context.velocity = new Velocity(250, 0, 0);

        ShotSolution solution = ShotCalculator.table().calculateShot(context);

        // Release pose is (32.5, 60), 26.25 in from the goal, inside both
        // tables' first entries, so both clamp to their first calibrated
        // speeds. Those speeds imply less horizontal launch speed than the
        // 250 in/s the robot is already moving toward the goal — no wheel
        // speed can make that shot. It degrades to 0 ticks ("do not shoot")
        // instead of throwing; the shooter's up-to-speed gate is false at a
        // zero target, so the attempt times out.
        assertEquals(0.0, solution.flywheelTicksPerSecond, EPSILON);
        assertEquals(0.0, solution.counterRollerTicksPerSecond, EPSILON);
    }

    @Test
    public void idealCalculatorReturnsZeroWhenTooCloseForFixedAngle() {
        ShotContext context = pollenContext(new Pose(45, 60, 0));

        ShotSolution solution = ShotCalculator.ideal().calculateShot(context);

        // 13.75 in from the goal: d * tan(64.0 deg) = 28.19 in < rise 47.55 in,
        // so no launch speed at this fixed angle reaches the goal height.
        // Degrades to 0 ticks instead of throwing.
        assertEquals(0.0, solution.flywheelTicksPerSecond, EPSILON);
        assertEquals(0.0, solution.counterRollerTicksPerSecond, EPSILON);
    }

    @Test
    public void clampsCloseShotsToFirstCalibratedSpeed() {
        ShotContext context = pollenContext(new Pose(50, 60, 0));
        // Premise: closer than both tables' first calibrated distances.
        assertTrue(context.distanceToTarget()
                <= Constants.Shooter.Table.shooterMap.get(0).distance);
        assertTrue(context.distanceToTarget()
                <= Constants.Shooter.Table.counterRollerMap.get(0).distance);

        ShotSolution solution = ShotCalculator.table().calculateShot(context);

        assertEquals(Constants.Shooter.Table.shooterMap.get(0).flywheelTicksPerSecond,
                solution.flywheelTicksPerSecond, EPSILON);
        assertEquals(Constants.Shooter.Table.counterRollerMap.get(0).flywheelTicksPerSecond,
                solution.counterRollerTicksPerSecond, EPSILON);
    }

    @Test public void rejectsNonfinitePoseInsteadOfSelectingTheMaximumTableSpeed() {
        for (ShotCalculator calculator : new ShotCalculator[]{ShotCalculator.table(), ShotCalculator.ideal()}) {
            for (double invalid : new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
                for (Pose pose : new Pose[]{new Pose(invalid, 60, 0), new Pose(20, invalid, 0),
                        new Pose(20, 60, invalid)}) {
                    ShotContext context = pollenContext(pose);
                    assertThrows(IllegalArgumentException.class, () -> calculator.calculateShot(context));
                }
            }
        }
    }

    @Test public void rejectsUnknownAllianceRatherThanAimingAtTheFieldOrigin() {
        for (AllianceColor color : AllianceColor.values()) {
            if (!color.isUnknown()) continue;
            ShotContext context = pollenContext(new Pose(20, 60, 0));
            context.allianceColor = color;
            assertThrows(IllegalArgumentException.class, () -> ShotCalculator.table().calculateShot(context));
        }
    }

    private static TableShotCalc.TableEntry lastEntry(List<TableShotCalc.TableEntry> map) {
        return map.get(map.size() - 1);
    }

    /**
     * Independent re-derivation of the table lookup: clamp outside the
     * calibrated range, smoothstep (3t^2 - 2t^3) between entries. Reading
     * the live table keeps expectations correct across table retunes.
     */
    private static double tableSpeed(List<TableShotCalc.TableEntry> map, double distance) {
        if (distance <= map.get(0).distance) return map.get(0).flywheelTicksPerSecond;
        for (int i = 1; i < map.size(); i++) {
            TableShotCalc.TableEntry entry = map.get(i);
            if (distance <= entry.distance) {
                TableShotCalc.TableEntry last = map.get(i - 1);
                double t = (distance - last.distance) / (entry.distance - last.distance);
                double smoothstep = t * t * (3.0 - 2.0 * t);
                return last.flywheelTicksPerSecond
                        + smoothstep * (entry.flywheelTicksPerSecond - last.flywheelTicksPerSecond);
            }
        }
        return lastEntry(map).flywheelTicksPerSecond;
    }

    /**
     * Independent re-derivation of shoot-on-the-move compensation: the ball
     * leaves with wheel launch velocity plus robot velocity, so the wheel
     * must produce L = Vreq * s - v_robot (s = unit vector release -> goal);
     * |L| at the fixed launch angle sets the compensated wheel speed.
     */
    private static double compensatedTicks(double tableTicks, ShotContext context, Pose release) {
        double angle = Math.toRadians(Constants.Shooter.ShotCalc.LAUNCH_ANGLE_DEG);
        double wheelRadius = SotmTuning.EFFECTIVE_WHEEL_RADIUS_IN.get();
        int ticksPerRev = Constants.Shooter.SmartFlywheel.TICKS_PER_REV;
        double launchSpeed = tableTicks / ticksPerRev * 2.0 * Math.PI * wheelRadius;
        Pose target = context.targetPose();
        double shotAngle = Math.atan2(target.y() - release.y(), target.x() - release.x());
        double shotDirX = Math.cos(shotAngle);
        double shotDirY = Math.sin(shotAngle);
        double gain = SotmTuning.INHERITANCE_GAIN.get();
        double vParallel = gain * (context.velocity.vx * shotDirX + context.velocity.vy * shotDirY);
        double vPerp = gain * (-context.velocity.vx * shotDirY + context.velocity.vy * shotDirX);
        double launchHorizontal = launchSpeed * Math.cos(angle) - vParallel;
        double compensatedSpeed = Math.hypot(launchHorizontal, vPerp) / Math.cos(angle);
        return compensatedSpeed / (2.0 * Math.PI * wheelRadius) * ticksPerRev;
    }

    @Test
    public void sotmRejectsOutsideTableRangeStationaryClamps() {
        // Far outside the table (goal at 58.75, robot at x=-40): SOTM
        // returns 0 ticks (do not shoot); stationary keeps clamping.
        ShotContext moving = pollenContext(new Pose(-40, 60, 0));
        moving.sotm = true;
        moving.velocity = new Velocity(30, 0, 0);
        ShotSolution rejected = ShotCalculator.table().calculateShot(moving);
        assertEquals(0.0, rejected.flywheelTicksPerSecond, EPSILON);
        assertEquals(0.0, rejected.counterRollerTicksPerSecond, EPSILON);

        ShotContext still = pollenContext(new Pose(-40, 60, 0));
        ShotSolution clamped = ShotCalculator.table().calculateShot(still);
        assertTrue(clamped.flywheelTicksPerSecond > 0.0);
    }

    private ShotContext pollenContext(Pose robotPose) {
        ShotContext context = new ShotContext();
        context.robotPose = robotPose;
        context.dt = 0.0;
        context.hiveState = Field.HiveState.UNTIPPED;
        context.allianceColor = AllianceColor.RED;
        return context;
    }
}