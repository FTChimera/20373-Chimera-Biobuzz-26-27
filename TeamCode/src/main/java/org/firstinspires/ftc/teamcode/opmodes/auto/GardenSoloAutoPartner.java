package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;

/**
 * Garden solo auto, partner variant: garden start, shoot preloads,
 * garden intake to loading shoot, north flower intake (shoot at
 * loading), partner preloads intake -- the alliance partner lays his
 * 4 POLLEN in a row at y = 70.75 and parks under the loading zone,
 * so the sweep runs west along the row from x = 20 to the wall and
 * shoots at garden -- west flower intake and garden shoot, then park.
 * This fixed sequence is the partner variant of GardenSoloAuto; the
 * dynamic cycle auto picks the same partner leg for its
 * loading-to-garden step.
 *
 * <p>Every leg is a {@link SideSwitchShoot} leg with a fixed intended
 * side, so each shoot ending runs the tree decision instead of the
 * plain lineup wait: if no alliance tag is seen at the intended side
 * (the hive did not tip -- e.g. preloads left it at 1 pollen + 3
 * nectar, so the scoring face still faces garden), the leg switches
 * to the other side and feeds there within the switch budget, or
 * blind-feeds when the budget does not fit. TreeState tracks the
 * side actually shot from, so the following leg's delegate adapts to
 * wherever the previous leg ended. Preloads use the tree version so
 * the state is written before the first runtime leg reads it.
 */
@Autonomous(name = "Garden Solo Autonomous (Partner)", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenSoloAutoPartner extends PathPlannerOpMode {
    public GardenSoloAutoPartner() {
        super("GardenSoloPartner", Position.GARDEN_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new SideSwitchShoot.ShootPreloads(robot, state),
                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT),
                new SideSwitchShoot.NorthFlower(robot, state, Position.LOADING_SHOOT),
                new SideSwitchShoot.WestFlower(robot, state, Position.LOADING_SHOOT),
                new SideSwitchShoot.PartnerPreloads(robot, state, Position.GARDEN_SHOOT));
    }
}
