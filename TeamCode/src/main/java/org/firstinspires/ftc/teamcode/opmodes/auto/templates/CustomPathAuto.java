package org.firstinspires.ftc.teamcode.opmodes.auto.templates;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.opmodes.auto.PathPlannerOpMode;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.Utils;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;

/**
 * Example Custom Path Auto (built for Jan 10 tournament).
 * To use this template, copy it into the custom folder.
 *
 * How to use:
 * 1. Copy it using Android Studio (rename the class/file too).
 * 2. Comment out @Disabled to enable it in the robot controller app.
 * 3. Change the telemetry label in super(...).
 * 4. Change the starting Position if necessary. It must match where
 *    the robot is physically placed: LOADING_START starts at
 *    Constants.StartPoses.loadingArea, GARDEN_START at gardenArea.
 * 5. If shooting preloads, uncomment the ShootPreloads leg AND change
 *    the path start in buildPath() to Constants.ShootPoses.loading,
 *    because that is where the preload leg ends. A path built from a
 *    pose the robot is not at will drive from the wrong place.
 * 6. Modify the poses in buildPath() to your desired path. Write
 *    custom poses in RED coordinates with redPose(...) below: blue
 *    is point-mirrored automatically, like every Constants pose.
 *    A raw PoseFactory.of(...) is NOT mirrored and sends blue to
 *    the red side.
 *
 * Notes: this template only drives. It does not run the intake or
 * feed the shooter (the smart shooter does spin up, as in every
 * PathPlannerOpMode auto). After the plan finishes, the normal
 * park/leave endgame runs.
 */
@Disabled // comment this out
@Autonomous(name = "CustomPathAuto", group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class CustomPathAuto extends PathPlannerOpMode {
    public CustomPathAuto() {
        super("CustomPath", Position.LOADING_START); // CHANGE THIS
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                //new FromStartLoadingPose.ShootPreloads(robot), // optional, see step 5
                new Utils.CustomPath(robot, buildPath())
        );
    }

    // MODIFY PATH HERE
    protected Path buildPath() {
        Pose start = Constants.StartPoses.loadingArea; // or ShootPoses.loading after preloads
        Pose end = redPose(30, 100, 90); // CHANGE THIS (red coords, heading degrees)
        // .linear(...) interpolates heading start -> end; without it
        // the end heading is ignored and the robot follows tangent.
        return Paths.line(start, end).linear(start, end);
    }

    /** Red-alliance pose (heading in degrees), mirrored for blue. */
    protected Pose redPose(double x, double y, double headingDeg) {
        double heading = Math.toRadians(headingDeg);
        if (OpModeStorage.allianceColor.get().isBlue()) {
            return PoseFactory.of(Constants.Field.SIZE_IN - x,
                    Constants.Field.SIZE_IN - y, heading + Math.PI);
        }
        return PoseFactory.of(x, y, heading);
    }
}
