package org.firstinspires.ftc.teamcode.planners.tree;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.rmsftc.bttree.BehaviorNode;
import com.rmsftc.bttree.NodeStatus;
import com.rmsftc.bttree.nodes.ConditionNode;
import com.rmsftc.bttree.nodes.ReactiveSelectorNode;
import com.rmsftc.bttree.nodes.SequenceNode;
import com.rmsftc.utils.blackboard.Blackboard;

import org.firstinspires.ftc.teamcode.opmodes.auto.GardenSoloAuto;
import org.junit.Test;

import java.util.Arrays;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

public class ParkNodeTest {
    @Test
    public void parkingStartsOnlyAfterOutgoingLegCleanup() {
        Blackboard board = new Blackboard();
        AtomicBoolean shouldPark = new AtomicBoolean();
        AtomicBoolean driving = new AtomicBoolean();
        AtomicBoolean interrupted = new AtomicBoolean();
        AtomicInteger parkAttempts = new AtomicInteger();
        AtomicInteger leaveAttempts = new AtomicInteger();
        GardenSoloAuto.ParkNode park = new GardenSoloAuto.ParkNode("Park", board, () -> false, () -> {
            parkAttempts.incrementAndGet();
            driving.set(true);
            return true;
        }, () -> 0, () -> {
            leaveAttempts.incrementAndGet();
            return true;
        }, () -> true, () -> false);
        BehaviorNode outgoingLeg = new BehaviorNode("Leg", board) {
            @Override protected NodeStatus onTick() {
                driving.set(true);
                return NodeStatus.RUNNING;
            }

            @Override protected void onEnd() {
                interrupted.set(true);
                driving.set(false);
            }
        };
        BehaviorNode root = new ReactiveSelectorNode("Root", board, Arrays.asList(
                new SequenceNode("Park branch", board, Arrays.asList(
                        new ConditionNode("Should park", board, shouldPark::get), park)),
                outgoingLeg));

        assertEquals(NodeStatus.RUNNING, root.tick());
        assertTrue(driving.get());
        shouldPark.set(true);
        assertEquals(NodeStatus.RUNNING, root.tick());
        assertTrue(interrupted.get());
        assertFalse(driving.get());
        assertEquals(0, parkAttempts.get());

        assertEquals(NodeStatus.RUNNING, root.tick());
        assertTrue(driving.get());
        assertEquals(1, parkAttempts.get());
        root.tick();
        assertTrue(driving.get());
        assertEquals(1, parkAttempts.get());
        // The park succeeded on its first attempt, so the leave fallback
        // is never tried even in the low-time window.
        assertEquals(0, leaveAttempts.get());
    }

    @Test
    public void unsuccessfulParkingRetriesAtHalfSecondIntervals() {
        double[] now = {0};
        AtomicInteger attempts = new AtomicInteger();
        GardenSoloAuto.ParkNode park = new GardenSoloAuto.ParkNode("Park", new Blackboard(), () -> false,
                () -> attempts.incrementAndGet() >= 2, () -> now[0],
                () -> false, () -> false, () -> false);
        park.tick();
        assertEquals(0, attempts.get());
        park.tick();
        assertEquals(1, attempts.get());
        now[0] = 0.49;
        park.tick();
        assertEquals(1, attempts.get());
        now[0] = 0.5;
        park.tick();
        assertEquals(2, attempts.get());
        now[0] = 2;
        park.tick();
        assertEquals(2, attempts.get());
    }

    @Test
    public void zoneOverlapDoesNotReplaceAnExistingParkRoute() {
        AtomicInteger attempts = new AtomicInteger();
        GardenSoloAuto.ParkNode park = new GardenSoloAuto.ParkNode("Park", new Blackboard(), () -> true, () -> {
            attempts.incrementAndGet();
            return true;
        }, () -> 0, () -> false, () -> false, () -> false);
        assertEquals(NodeStatus.RUNNING, park.tick());
        assertEquals(NodeStatus.SUCCESS, park.tick());
        assertEquals(0, attempts.get());
    }

    @Test
    public void leaveStartsWhenParkFailsInTheLowTimeWindow() {
        double[] now = {0};
        AtomicInteger parkAttempts = new AtomicInteger();
        AtomicInteger leaveAttempts = new AtomicInteger();
        AtomicBoolean clear = new AtomicBoolean(false);
        GardenSoloAuto.ParkNode park = new GardenSoloAuto.ParkNode("Park", new Blackboard(), () -> false,
                () -> { parkAttempts.incrementAndGet(); return false; },
                () -> now[0],
                () -> { leaveAttempts.incrementAndGet(); return true; },
                () -> true,
                clear::get);
        assertEquals(NodeStatus.RUNNING, park.tick()); // handoff
        assertEquals(NodeStatus.RUNNING, park.tick());
        assertEquals(1, parkAttempts.get());
        assertEquals(1, leaveAttempts.get());
        // Still touching: the node keeps running, and neither the park nor
        // the leave is re-attempted while the leave is in flight.
        now[0] = 1;
        assertEquals(NodeStatus.RUNNING, park.tick());
        assertEquals(1, parkAttempts.get());
        assertEquals(1, leaveAttempts.get());
        // Once clear of the walls, the leave is done and the node succeeds.
        clear.set(true);
        assertEquals(NodeStatus.SUCCESS, park.tick());
    }

    @Test
    public void leaveWaitsForTheLowTimeWindowWhileParkRetries() {
        double[] now = {0};
        AtomicInteger parkAttempts = new AtomicInteger();
        AtomicInteger leaveAttempts = new AtomicInteger();
        AtomicBoolean shouldPark = new AtomicBoolean(false);
        GardenSoloAuto.ParkNode park = new GardenSoloAuto.ParkNode("Park", new Blackboard(), () -> false,
                () -> { parkAttempts.incrementAndGet(); return false; },
                () -> now[0],
                () -> { leaveAttempts.incrementAndGet(); return true; },
                shouldPark::get,
                () -> false);
        park.tick(); // handoff
        park.tick();
        assertEquals(1, parkAttempts.get());
        assertEquals(0, leaveAttempts.get());
        now[0] = 0.5;
        park.tick();
        assertEquals(2, parkAttempts.get());
        assertEquals(0, leaveAttempts.get());
        now[0] = 1.0;
        park.tick();
        assertEquals(3, parkAttempts.get());
        assertEquals(0, leaveAttempts.get());
        // Low-time window opens: the next retry tries the leave.
        shouldPark.set(true);
        now[0] = 1.5;
        park.tick();
        assertEquals(4, parkAttempts.get());
        assertEquals(1, leaveAttempts.get());
    }

    @Test
    public void leaveNeverStartsWhenParkSucceeds() {
        AtomicInteger leaveAttempts = new AtomicInteger();
        GardenSoloAuto.ParkNode park = new GardenSoloAuto.ParkNode("Park", new Blackboard(), () -> false,
                () -> true,
                () -> 0,
                () -> { leaveAttempts.incrementAndGet(); return true; },
                () -> true,
                () -> false);
        assertEquals(NodeStatus.RUNNING, park.tick()); // handoff
        assertEquals(NodeStatus.RUNNING, park.tick());
        assertEquals(0, leaveAttempts.get());
        assertEquals(NodeStatus.RUNNING, park.tick());
        assertEquals(0, leaveAttempts.get());
    }

    @Test
    public void leaveReturningFalseKeepsTheNodeRunning() {
        // The leave supplier returning false (already clear, or the follow
        // failed to start) must not end the node: the park keeps retrying
        // and the node never claims a leave it did not start.
        double[] now = {0};
        AtomicInteger parkAttempts = new AtomicInteger();
        AtomicInteger leaveAttempts = new AtomicInteger();
        GardenSoloAuto.ParkNode park = new GardenSoloAuto.ParkNode("Park", new Blackboard(), () -> false,
                () -> { parkAttempts.incrementAndGet(); return false; },
                () -> now[0],
                () -> { leaveAttempts.incrementAndGet(); return false; },
                () -> true,
                () -> true);
        assertEquals(NodeStatus.RUNNING, park.tick()); // handoff
        assertEquals(NodeStatus.RUNNING, park.tick());
        assertEquals(1, parkAttempts.get());
        assertEquals(1, leaveAttempts.get());
        now[0] = 1;
        assertEquals(NodeStatus.RUNNING, park.tick());
        assertEquals(2, parkAttempts.get());
        assertEquals(2, leaveAttempts.get());
    }
}
