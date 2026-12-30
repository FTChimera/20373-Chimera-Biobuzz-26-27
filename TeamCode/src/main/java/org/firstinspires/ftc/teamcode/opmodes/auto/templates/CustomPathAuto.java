package org.firstinspires.ftc.teamcode.opmodes.auto.templates;


import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.auto.PathPlannerOpMode;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.Utils;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;

/**
 * Example Custom Path Auto (built for jan 10 tournament)
 * To use this template, copy it into the custom folder.
 *
 * How to use:
 * 1. copy it using Android Studio
 * 2. Comment out @Disabled to enable it in the robot controller app
 * 3. Change Telemetry label in super(...)
 * 4. Change Position of starting if neccesary
 * 5. If shoot preloads, uncomment the FromStart....ShootPreloads(robot)
 * 6. Modify the poses in the path at buildPath() to your desired path
 */


@Disabled// comment this out
@Autonomous
public class CustomPathAuto extends PathPlannerOpMode {
    public CustomPathAuto() {
        super("CustomPath", Position.LOADING_START); // CHANGE THIS
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                //new FromStartLoadingPose.ShootPreloads(robot), // optional
                new Utils.CustomPath(robot, buildPath())
        );
    }


    // MODIFY PATH HERE
    protected Path buildPath() {
        return Paths.line(
                Constants.StartPoses.loadingArea, // or ShootPoses.loading
                PoseFactory.of(50, 50, Math.toRadians(90)) // CHANGE THIS
                // or use ParkPoses. ...
        );
    }
}
