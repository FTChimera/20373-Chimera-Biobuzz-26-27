package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.junit.Rule;
import org.junit.Test;

/**
 * Regression test for the ftcsim OpModeStorage crash: on a desktop JVM the
 * class's static initializer reads the stored alliance, which used to build
 * FTCUtils Storage (SharedPreferences via AppUtil) and throw, poisoning the
 * class for the whole JVM — every later use then fails with
 * NoClassDefFoundError: Could not initialize class OpModeStorage.
 *
 * <p>The scoped simulation rule enables desktop storage before its first
 * reference and restores values after every test, independently of suite order.
 */
public class OpModeStorageSimTest {

    private static final double EPSILON = 1e-9;

    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    @Test
    public void classLoadsAndDefaultsAreInMemoryValuesInSim() {
        // Merely referencing the class runs its static initializer; without
        // the sim fallback that throw would error this test at load time.
        assertEquals(AllianceColor.BLUE, OpModeStorage.allianceColor.get());
        assertEquals(MatchMode.QUALIFICATIONS, OpModeStorage.matchMode.get());
        assertEquals(ParkPosition.UPPER, OpModeStorage.parkPosition.get());
        assertEquals(OpModeStorage.MatchState.OFF, OpModeStorage.matchState.get());
        assertFalse(OpModeStorage.initialized.get());
        assertPoseEquals(Constants.StartPoses.gardenArea, OpModeStorage.pose.get());
    }

    @Test
    public void storedValuesRoundTripInMemory() {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.matchMode.set(MatchMode.PLAYOFFS);
        OpModeStorage.parkPosition.set(ParkPosition.LOWER);
        OpModeStorage.pose.set(Constants.StartPoses.loadingArea);

        assertEquals(AllianceColor.RED, OpModeStorage.allianceColor.get());
        assertEquals(MatchMode.PLAYOFFS, OpModeStorage.matchMode.get());
        assertEquals(ParkPosition.LOWER, OpModeStorage.parkPosition.get());
        assertPoseEquals(Constants.StartPoses.loadingArea, OpModeStorage.pose.get());

        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.parkPosition.set(ParkPosition.UPPER);
        OpModeStorage.pose.set(Constants.StartPoses.gardenArea);
    }

    @Test
    public void beginAutoSetsPhaseAndStartPose() {
        OpModeStorage.beginAuto(Constants.StartPoses.loadingArea);
        assertEquals(OpModeStorage.MatchState.AUTO, OpModeStorage.matchState.get());
        assertPoseEquals(Constants.StartPoses.loadingArea, OpModeStorage.pose.get());

        OpModeStorage.beginTeleOp();
        assertEquals(OpModeStorage.MatchState.TELEOP, OpModeStorage.matchState.get());
        // TeleOp start does not move the pose — it resumes from the pose
        // the auto left.
        assertPoseEquals(Constants.StartPoses.loadingArea, OpModeStorage.pose.get());
    }

    @Test
    public void beginAutoWhileAlreadyAutoResetsPose() {
        OpModeStorage.beginAuto(Constants.StartPoses.gardenArea);
        assertEquals(OpModeStorage.MatchState.AUTO, OpModeStorage.matchState.get());
        // The robot drove away from the start pose mid-auto.
        OpModeStorage.pose.set(Constants.StartPoses.loadingArea);

        // A second beginAuto (re-init, or another auto straight after one)
        // resets the pose back to the start — beginAuto always takes the
        // caller's start pose, even when the match is already in AUTO.
        OpModeStorage.beginAuto(Constants.StartPoses.gardenArea);
        assertEquals(OpModeStorage.MatchState.AUTO, OpModeStorage.matchState.get());
        assertPoseEquals(Constants.StartPoses.gardenArea, OpModeStorage.pose.get());
    }

    @Test
    public void endMatchResetsPhasePoseAndAllianceButNotMatchMode() {
        // Arrange a mid-match state: blue alliance, playoffs, away from
        // the start pose, teleop running.
        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        OpModeStorage.matchMode.set(MatchMode.PLAYOFFS);
        OpModeStorage.setEndVals(Constants.StartPoses.loadingArea);
        OpModeStorage.beginTeleOp();
        assertTrue(OpModeStorage.initialized.get());

        OpModeStorage.endMatch();

        assertFalse(OpModeStorage.initialized.get());
        assertEquals(OpModeStorage.MatchState.OFF, OpModeStorage.matchState.get());
        assertEquals(AllianceColor.RED, OpModeStorage.allianceColor.get());
        assertPoseEquals(Constants.StartPoses.gardenArea, OpModeStorage.pose.get());
        // Match mode is deliberately untouched by the match-end reset.
        assertEquals(MatchMode.PLAYOFFS, OpModeStorage.matchMode.get());
    }

    private static void assertPoseEquals(Pose expected, Pose actual) {
        assertEquals(expected.x(), actual.x(), EPSILON);
        assertEquals(expected.y(), actual.y(), EPSILON);
        assertEquals(expected.heading(), actual.heading(), EPSILON);
    }
}
