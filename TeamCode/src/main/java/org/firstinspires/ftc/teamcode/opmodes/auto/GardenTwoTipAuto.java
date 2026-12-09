package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmdlib.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPose;

@Autonomous(name = "Garden Two Tip Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenTwoTipAuto extends PathPlannerOpMode {
    public GardenTwoTipAuto() {
        super("GardenTwoTip", Position.GARDEN_START);
    }

    @Override
    protected Command build() {
        return sequence(
                new FromStartGardenPose.ShootPreloads(robot),
                new FromShootGardenPose.ToIntakeGarden(robot),
                new FromShootGardenPose.ToIntakeWestFlowerToLoading(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot));
    }
}
