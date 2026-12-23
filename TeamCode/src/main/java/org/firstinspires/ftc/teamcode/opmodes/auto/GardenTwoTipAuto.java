package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootAnyPosition;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;

@Autonomous(name = "Garden Two Tip Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenTwoTipAuto extends PathPlannerOpMode {
    public GardenTwoTipAuto() {
        super("GardenTwoTip", Position.GARDEN_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartGardenPose.ShootPreloads(robot),
                new SideSwitchShoot.Garden(robot, state, Position.GARDEN_SHOOT),
                new FromShootAnyPosition.WestFlower(robot, state, Position.LOADING_SHOOT),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot));
    }
}
