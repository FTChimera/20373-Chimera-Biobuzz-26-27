package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartLoadingPose;

/**
 * Loading solo auto, max points. Assumes the alliance partner tips the
 * hive once at the beginning of auto at garden, so the loading shoot
 * (TIPPED) works from the start with no garden cycle needed first.
 * Loading start, shoot preloads, north flower intake (shoot at
 * loading), west flower intake to garden shoot, garden intake and
 * garden shoot, then park. Fastest cycles first so the most points
 * are banked even if the 30 s clock cuts the last cycle short. Uses
 * only existing planners; no new modules.
 */
@Autonomous(name = "Loading Solo Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class LoadingSoloAuto extends PathPlannerOpMode {
    public LoadingSoloAuto() {
        super("LoadingSolo", Position.LOADING_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartLoadingPose.ShootPreloads(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot),
                new FromShootLoadingPose.ToIntakeWestFlowerToGarden(robot),
                new FromShootGardenPose.ToIntakeGarden(robot));
    }
}
