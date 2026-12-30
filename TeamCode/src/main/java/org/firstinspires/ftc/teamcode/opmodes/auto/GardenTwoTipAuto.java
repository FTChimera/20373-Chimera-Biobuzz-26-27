package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootAnyPosition;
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
        return sequence(legs(robot, state));
    }

    // Package-private so the sequence test can start every leg and
    // assert none degrades. The preload leg is the plain shoot (no
    // tree tag check / side switch / budget gate on preloads), so
    // it takes the state only for the position write-back: without
    // it the state stays GARDEN_START, the two runtime legs throw
    // unsupported-pair and no-op, and the plain north-flower leg
    // then drives from garden shoot toward a path declared from
    // loading shoot, through the hive (2026-12-28). Cycles and the
    // tip model stay stale by that one preload batch; see
    // TreeState.recordPlainPreloadShot. The north-flower leg is a
    // runtime leg too (auto review e9d0485, finding 14): a plain
    // leg built its path from the declared loading pose even when
    // the west-flower leg ended elsewhere (interrupted before its
    // write-back, or a follow timeout), while the runtime leg
    // builds from the tracked side after the leg-start pose check.
    static PathPlanner[] legs(Robot robot, TreeState state) {
        return new PathPlanner[]{
                new FromStartGardenPose.ShootPreloads(robot, state),
                new SideSwitchShoot.Garden(robot, state, Position.GARDEN_SHOOT),
                new FromShootAnyPosition.NorthFlower(robot, state, Position.LOADING_SHOOT),
                new FromShootAnyPosition.WestFlower(robot, state, Position.LOADING_SHOOT)};
    }
}
