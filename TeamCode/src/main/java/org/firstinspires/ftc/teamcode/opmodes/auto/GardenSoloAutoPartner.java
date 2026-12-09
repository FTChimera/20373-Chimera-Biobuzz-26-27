package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmdlib.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPose;

/**
 * Garden solo auto, partner-PRESENT variant: garden start, shoot
 * preloads, garden intake to loading shoot, north flower intake (shoot
 * at loading), partner preloads intake -- the alliance partner parked
 * at the north part of the loading zone with his 4 POLLEN in a row on
 * the zone's north tape -- swept north up the zone to garden shoot,
 * west flower intake and garden shoot, then park. Pick this auto when
 * the partner is present and parked north of the zone; pick
 * GardenSoloAuto when he is a no-show (its wall-intake step runs empty
 * if he is present). The north flower shoot at loading is the second
 * cycle that tips the hive; the garden preload shoot is the first
 * (untipped) cycle.
 */
@Autonomous(name = "Garden Solo Autonomous (Partner)", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenSoloAutoPartner extends PathPlannerOpMode {
    public GardenSoloAutoPartner() {
        super("GardenSoloPartner", Position.GARDEN_START);
    }

    @Override
    protected Command build() {
        return sequence(
                new FromStartGardenPose.ShootPreloads(robot),
                new FromShootGardenPose.ToIntakeGardenToLoading(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot),
                new FromShootLoadingPose.ToIntakePartnerPreloadsToGarden(robot),
                new FromShootGardenPose.ToIntakeFromWestFlower(robot));
    }
}
