package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPose;

/**
 * Garden solo auto, partner variant: garden start, shoot preloads,
 * garden intake to loading shoot, north flower intake (shoot at
 * loading), partner preloads intake -- the alliance partner lays his
 * 4 POLLEN in a row at y = 70.75 and parks under the loading zone,
 * so the sweep runs west along the row from x = 20 to the wall and
 * shoots at garden -- west flower intake and garden shoot, then park.
 * This fixed sequence is the partner variant of GardenSoloAuto; the
 * dynamic cycle auto picks the same partner leg for its
 * loading-to-garden step. The north flower shoot at loading is the
 * second cycle that tips the hive; the garden preload shoot is the
 * first (untipped) cycle.
 */
@Autonomous(name = "Garden Solo Autonomous (Partner)", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenSoloAutoPartner extends PathPlannerOpMode {
    public GardenSoloAutoPartner() {
        super("GardenSoloPartner", Position.GARDEN_START);
    }

    @Override
    protected Command buildPlan() {
        return sequence(
                new FromStartGardenPose.ShootPreloads(robot),
                new FromShootGardenPose.ToIntakeGardenToLoading(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot),
                new FromShootLoadingPose.ToIntakePartnerPreloadsToGarden(robot),
                new FromShootGardenPose.ToIntakeFromWestFlower(robot));
    }
}
