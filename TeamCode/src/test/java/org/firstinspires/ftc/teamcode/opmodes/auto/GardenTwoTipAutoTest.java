package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Plan;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;

/**
 * GardenTwoTipAuto mixes a plain preload leg with runtime
 * TreeState legs. Regression for 2026-12-28: the plain preload
 * leg never wrote the state, so it stayed GARDEN_START, the
 * garden and west-flower legs threw unsupported-pair and degraded
 * to no-ops, and the plain north-flower leg then followed a path
 * declared from loading shoot while the robot was physically at
 * garden shoot — straight through the hive. The preload leg now
 * carries the state for a position write-back; this test starts
 * every leg in sequence order, applying each leg's state
 * transition between starts, and asserts none degrades.
 */
public class GardenTwoTipAutoTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();
    private Robot robot;
    private TreeState state;

    @Before
    public void setUp() throws Exception {
        robot = mock(Robot.class);
        // Final field, null on a mock; follow/wait command
        // construction requires a clock.
        java.lang.reflect.Field clock = Robot.class.getField("clock");
        clock.setAccessible(true);
        clock.set(robot, com.rmsftc.utils.Clock.SYSTEM);
        robot.follower = mock(Follower.class);
        robot.intake = mock(Intake.class);
        robot.transfer = mock(Transfer.class);
        robot.shooter = mock(Shooter.class);
        robot.vision = mock(Vision.class);
        robot.telemetry = mock(MultipleTelemetry.class);
        state = new TreeState();
        state.initialize();
        state.setPosition(Position.GARDEN_START);
    }

    @Test
    public void everyLegBuildsInSequence() {
        PathPlanner[] legs = GardenTwoTipAuto.legs(robot, state);
        assertEquals(4, legs.length);
        // Validates the declared Position chain and threads start
        // poses exactly as the OpMode's sequence() does.
        Plan.sequence(Position.GARDEN_START, Constants.StartPoses.gardenArea, legs);

        // Plain preloads: builds from garden start, and its
        // write-back (exercised directly in FromStartGardenPoseTest)
        // records the garden shoot side, position only.
        legs[0].start();
        assertEquals("", legs[0].pathFailure());
        state.recordPlainPreloadShot();
        assertEquals(Position.GARDEN_SHOOT, state.position());
        assertEquals(0, state.attemptedBatches());

        // Garden intake + tree shoot back at garden: delegate pair
        // GARDEN_SHOOT -> GARDEN_SHOOT must resolve. The tree shoot
        // records the side it shot from, so the state stays
        // GARDEN_SHOOT for the next leg either way.
        legs[1].start();
        assertEquals("", legs[1].pathFailure());

        // West flower to loading: GARDEN_SHOOT -> LOADING_SHOOT.
        legs[2].start();
        assertEquals("", legs[2].pathFailure());
        // FromShootAnyPosition write-back on natural finish.
        state.setPosition(Position.LOADING_SHOOT);
        state.markIntakeDone(TreeState.IntakeArea.WEST_FLOWER);

        // North flower from loading shoot (runtime leg, L->L delegate).
        legs[3].start();
        assertEquals("", legs[3].pathFailure());
        assertTrue(legs[3].toString(), legs[3].toString().startsWith("From Shoot Loading Pose"));
    }

    @Test
    public void northFlowerLegBuildsFromTheTrackedSideNotTheDeclaredOne() {
        // The west-flower leg's write-back only runs on a natural
        // finish; interrupted, the state still says GARDEN_SHOOT.
        // The old plain north leg built from the declared loading
        // pose regardless; the runtime leg must build from garden.
        PathPlanner[] legs = GardenTwoTipAuto.legs(robot, state);
        Plan.sequence(Position.GARDEN_START, Constants.StartPoses.gardenArea, legs);
        state.setPosition(Position.GARDEN_SHOOT);
        legs[3].start();
        assertEquals("", legs[3].pathFailure());
        assertTrue(legs[3].toString(), legs[3].toString().startsWith("From Shoot Garden Pose"));
    }
}
