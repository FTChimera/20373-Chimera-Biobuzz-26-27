package org.firstinspires.ftc.teamcode.util.shotcalc;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;

import com.pedropathing.math.Velocity;

import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.util.game.Field;
import com.rmsftc.utils.math.Pose;
import org.junit.Test;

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

        ShotSolution solution = ShotCalculator.table().calculateShot(context);

        // Distance to the red untipped goal (58.75, 60) is 38.75 in. Main table
        // segment (36.9, 800) -> (49.5, 820): ratio = 1.85/12.6, smoothstep
        // 3t^2 - 2t^3, so 800 + smoothstep(1.85/12.6) * 20.
        assertEquals(801.1668531316112, solution.flywheelTicksPerSecond, EPSILON);
        // CounterRoller table has its own points; 38.75 in is on its first
        // segment (30, 600) -> (40, 940): ratio 0.875, smoothstep gives
        // 600 + smoothstep(0.875) * 340 = 925.391.
        assertEquals(925.390625, solution.counterRollerTicksPerSecond, EPSILON);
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

        // Release pose is (20 + 30 * 0.05, 60) = (21.5, 60), 37.25 in from the
        // goal. Main table at 37.25 in interpolates to 800.045 ticks/s; the
        // counter table to 877.004. Driving 30 in/s straight at the goal, the
        // ball inherits that velocity, so the wheels spin slower: the
        // horizontal launch speed needed is Vreq - 30, giving 692.282
        // (main) and 769.241 (counter) ticks/s at the current 64.0 deg angle
        // and 2.83 in wheel radius.
        assertEquals(692.2821045969492, solution.flywheelTicksPerSecond, EPSILON);
        assertEquals(769.2410406394733, solution.counterRollerTicksPerSecond, EPSILON);
    }

    @Test
    public void infeasibleShotOnMoveReturnsZeroVelocity() {
        ShotContext context = pollenContext(new Pose(20, 60, 0));
        context.sotm = true;
        context.dt = 0.05;
        context.velocity = new Velocity(250, 0, 0);

        ShotSolution solution = ShotCalculator.table().calculateShot(context);

        // Release pose is (32.5, 60), 26.25 in from the goal. Both tables
        // clamp there (main 800, counter 600 ticks/s); at the 2.83 in wheel
        // radius the main table speed needs ~222.7 in/s of horizontal launch
        // speed, but the robot is already moving 250 in/s toward the goal —
        // no wheel speed can make that shot. It degrades to 0 ticks
        // ("do not shoot") instead of throwing; the shooter's up-to-speed
        // gate is false at a zero target, so the attempt times out.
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

        ShotSolution solution = ShotCalculator.table().calculateShot(context);

        assertEquals(800.0, solution.flywheelTicksPerSecond, EPSILON);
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

    private ShotContext pollenContext(Pose robotPose) {
        ShotContext context = new ShotContext();
        context.robotPose = robotPose;
        context.dt = 0.0;
        context.hiveState = Field.HiveState.UNTIPPED;
        context.allianceColor = AllianceColor.RED;
        return context;
    }
}
