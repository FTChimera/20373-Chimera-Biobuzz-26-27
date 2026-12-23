package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartLoadingPose;

/**
 * Loading 8-ball auto: loading start, shoot preloads, north flower intake
 * and shoot at loading, then park. Assumes the alliance partner tips the
 * hive once at the beginning of auto at garden, so the loading shoot
 * (TIPPED) works from the start with no garden cycle needed first.
 */
@Autonomous(name = "Loading 8 Ball Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class Loading8 extends PathPlannerOpMode {
    public Loading8() {
        super("Loading", Position.LOADING_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartLoadingPose.ShootPreloads(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot));
    }
}
