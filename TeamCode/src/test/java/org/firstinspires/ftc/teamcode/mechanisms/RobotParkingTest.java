package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

public class RobotParkingTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    @Test
    public void qualificationParkingBeginsAtEndgameWarning() {
        assertTrue(Robot.shouldAutomaticallyPark(MatchMode.QUALIFICATIONS, 5.0));
    }

    @Test
    public void qualificationParkingDoesNotStartBeforeEndgameWarning() {
        assertFalse(Robot.shouldAutomaticallyPark(MatchMode.QUALIFICATIONS, 5.01));
    }

    @Test
    public void automaticParkingStopsAtMatchEnd() {
        assertFalse(Robot.shouldAutomaticallyPark(MatchMode.QUALIFICATIONS, 0.0));
    }

    @Test
    public void playoffsDoesNotAutomaticallyPark() {
        assertFalse(Robot.shouldAutomaticallyPark(MatchMode.PLAYOFFS, 3.0));
    }

    @Test
    public void moveToParkZoneTargetsSelectedParkPosition() throws Exception {
        // LOWER proves selection: the default is UPPER, so a path ending
        // on (9, 91) can only come from the stored position.
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeStorage.parkPosition.set(ParkPosition.LOWER);
        try (RobotTestRig rig = new RobotTestRig(simulation.clock)) {
            Robot robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.AUTONOMOUS, new Pose(58.75, 120, -Math.PI / 2));
            assertTrue(robot.moveToParkZone());
            Pose end = Pose.fromPedro(robot.follower.currentPath().endPose());
            assertEquals(9.0, end.x(), 1e-9);
            assertEquals(91.0, end.y(), 1e-9);
        }
    }
}
