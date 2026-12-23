package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPose;

@Autonomous(name = "Garden 8 Ball Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class Garden8 extends PathPlannerOpMode {
    public Garden8() {
        super("Garden", Position.GARDEN_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartGardenPose.ShootPreloads(robot),
                new FromShootGardenPose.ToIntakeGarden(robot));
    }
}
