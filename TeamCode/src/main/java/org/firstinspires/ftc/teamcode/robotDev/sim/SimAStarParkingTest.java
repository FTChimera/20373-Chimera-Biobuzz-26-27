package org.firstinspires.ftc.teamcode.robotDev.sim;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.config.OpModeStorage;

@Autonomous(name = "Sim #5 A* Parking (AFTER #1 PASS)", group = "Sim diagnostics")
public class SimAStarParkingTest extends SimPathPinpointTest {
    @Override
    protected Path buildPath(Pose start) {
        if (Constants.Field.AStar.CELL_SIZE_IN != Constants.Field.SIZE_IN / Constants.Field.AStar.CELLS_PER_SIDE) {
            throw new IllegalStateException("Diagnostic requires production A* cells (141.5 / 24 in)");
        }
        // Same Field/AStarPathfinder transit as Robot.moveToParkZone, to
        // the stored park position. Follow this very Path, not
        // moveToParkZone(), which would generate a second route.
        return robot.field.generateTransitPath(start,
                Constants.ParkPoses.poseFor(OpModeStorage.parkPosition.get(), robot.allianceColor));
    }

    @Override
    protected double timeoutSeconds() {
        return 40;
    }

    @Override
    protected String routeDescription() {
        return "Production Field -> AStarPathfinder; cell size=" + Constants.Field.AStar.CELL_SIZE_IN
                + " in; SINGLE path over the A* legs with tangential heading; run only after #1 PASS";
    }

    @Override
    protected boolean atDestination(Pose measured) {
        // Production park definition is BODY OVERLAP; use measured pose, not velocity compensation.
        return robot.field.isRobotOverlappingLoadingZone(measured);
    }
}
