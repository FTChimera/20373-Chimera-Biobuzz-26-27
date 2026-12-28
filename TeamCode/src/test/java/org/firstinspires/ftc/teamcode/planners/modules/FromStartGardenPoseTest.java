package org.firstinspires.ftc.teamcode.planners.modules;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import org.junit.Test;

import java.util.concurrent.atomic.AtomicBoolean;

/**
 * The plain preload leg's optional TreeState write-back, used by
 * GardenTwoTipAuto to chain runtime legs after plain preloads
 * (2026-12-28 hive slam: no write-back, state stranded at
 * GARDEN_START, runtime legs degraded to no-ops). Position only:
 * cycles, tip prediction, and intakes done stay stale, matching
 * the FromShootAnyPosition write-back semantics.
 */
public class FromStartGardenPoseTest {

    @Test
    public void stateWriteBackOnNaturalFinish() {
        TreeState state = new TreeState();
        state.initialize();
        assertEquals(Position.GARDEN_START, state.position());
        AtomicBoolean shotRan = new AtomicBoolean(false);
        com.rmsftc.cmd1.cmd.Command command =
                FromStartGardenPose.ShootPreloads.withStateWriteBack(
                        com.rmsftc.cmd1.cmd.Commands.runOnce(
                                () -> shotRan.set(true)),
                        state);
        assertFalse(command.execute());
        assertTrue(shotRan.get());
        assertEquals(Position.GARDEN_SHOOT, state.position());
        // Plain shoot records no batch: cycles/tip/intakes stale.
        assertEquals(0, state.attemptedBatches());
        assertTrue(state.intakesDone().isEmpty());
    }

    @Test
    public void stateWriteBackNotOnInterrupt() {
        TreeState state = new TreeState();
        state.initialize();
        com.rmsftc.cmd1.cmd.Command command =
                FromStartGardenPose.ShootPreloads.withStateWriteBack(
                        com.rmsftc.cmd1.cmd.Commands.waitUntil(() -> false),
                        state);
        assertTrue(command.execute());
        command.invalidate();
        assertEquals(Position.GARDEN_START, state.position());
    }
}
