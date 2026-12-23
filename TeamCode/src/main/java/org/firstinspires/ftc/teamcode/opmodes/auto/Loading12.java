package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartLoadingPose;

/**
 * Loading 12 Ball Autonomous: Loading 8 with west flower cycle, useful if alliance partner stays
 * only on garden side and uses garden too, like garden8. Also useful for making sure the hive tips.
 */
@Autonomous(name = "Loading 12 Ball Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class Loading12 extends PathPlannerOpMode {
    public Loading12() {
        super("Loading", Position.LOADING_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartLoadingPose.ShootPreloads(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot),
                new FromShootLoadingPose.ToIntakeWestFlowerToLoading(robot)); // replace with sideswitch shoot if need be
    }
}
