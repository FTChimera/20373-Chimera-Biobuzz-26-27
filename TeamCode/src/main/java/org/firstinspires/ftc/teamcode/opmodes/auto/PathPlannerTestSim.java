package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.cmdlib.cmd.Command;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Plan;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;

/**
 * Sim/dev harness for the side-switch legs in isolation: shoot
 * preloads from the garden start, then the garden-intake leg intended
 * for the loading shoot pose (which side-switches back to garden when
 * no hive tag is seen, as in the simulator). The preload leg is not
 * optional filler: a SideSwitchShoot intake leg reads its current
 * side from the tree state at leg start and only supports shoot-side
 * pairs, so starting the garden leg directly from GARDEN_START throws
 * unsupported-pair in buildPaths, degrades to a no-op leg, and the
 * auto parks immediately (2026-12-20, "side switch shoot doesnt do
 * anything in test switch"). Shooting preloads first records
 * GARDEN_SHOOT in the state, exactly as GardenSolo's first two legs
 * chain. Registered in TeamCodeSim's mode list so ftcsim discovers
 * it; the public no-arg constructor and named {@code @TeleOp} are
 * what OpMode discovery instantiates.
 */
@TeleOp(name = "PathPlannerTestSim")
public class PathPlannerTestSim extends PathPlannerOpMode {
    public PathPlannerTestSim() {
        super("PathPlannerTestSim", Position.GARDEN_START);
    }

    @Override
    protected Command build() {
        return Plan.sequence(Position.GARDEN_START, Constants.StartPoses.gardenArea,
                new SideSwitchShoot.ShootPreloads(robot, state),
                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT));
    }
}
