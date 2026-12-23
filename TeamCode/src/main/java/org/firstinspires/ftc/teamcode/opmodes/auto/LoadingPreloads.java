package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartLoadingPose;

/**
 * Loading preloads auto: loading start, shoot preloads, then park.
 * Identical to Loading8 without the north flower intake and second shoot.
 * Assumes the alliance partner tips the hive once at the beginning of
 * auto at garden, so the loading shoot (TIPPED) works from the start
 * with no garden cycle needed first.
 */
@Autonomous(name = "Loading Preloads Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class LoadingPreloads extends PathPlannerOpMode {
    public LoadingPreloads() {
        super("Loading", Position.LOADING_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartLoadingPose.ShootPreloads(robot));
    }
}
