package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPose;

/**
 * Garden 12 Ball Autonomous: Garden 8 beefed up with a west-flower cycle.
 * Garden start, shoot preloads (4), garden intake and shoot (4), west
 * flower intake and shoot (4), then park. All three shoots are at the
 * garden shoot pose with the hive UNTIPPED, so no cross-field legs.
 */
@Autonomous(name = "Garden 12 Ball Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class Garden12 extends PathPlannerOpMode {
    public Garden12() {
        super("Garden12", Position.GARDEN_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartGardenPose.ShootPreloads(robot),
                new FromShootGardenPose.ToIntakeGarden(robot),
                new FromShootGardenPose.ToIntakeFromWestFlower(robot));
    }
}
