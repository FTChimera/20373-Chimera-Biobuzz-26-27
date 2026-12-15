package org.firstinspires.ftc.teamcode.planners;

import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.cmdlib.cmd.Commands;
import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.Assert.*;

public class DynamicCycleCommandTest {
    @Test public void anInstantLegExecutesOnlyOnceBeforeCompletionIsChecked() {
        AtomicInteger runs = new AtomicInteger();
        DynamicCycleCommand cycle = new DynamicCycleCommand(new DynamicCycleCommand.LegSelector() {
            @Override public Command nextLeg() { return Commands.runOnce(runs::incrementAndGet); }
            @Override public boolean complete() { return runs.get() > 0; }
            @Override public boolean legFailed() { return false; }
        }, () -> false);
        for (int tick = 0; tick < 3 && cycle.execute().isRunning(); tick++) {
            assertEquals(1, runs.get());
        }
        assertEquals(1, runs.get());
        assertFalse(cycle.failed());
    }

    @Test public void anInstantFailedLegStopsTheCycleInItsFirstTick() {
        AtomicInteger runs = new AtomicInteger();
        DynamicCycleCommand cycle = new DynamicCycleCommand(new DynamicCycleCommand.LegSelector() {
            @Override public Command nextLeg() { return Commands.runOnce(runs::incrementAndGet); }
            @Override public boolean complete() { return false; }
            @Override public boolean legFailed() { return runs.get() > 0; }
        }, () -> false);
        assertFalse(cycle.execute().isRunning());
        assertTrue(cycle.failed());
        assertEquals(1, runs.get());
    }
}
