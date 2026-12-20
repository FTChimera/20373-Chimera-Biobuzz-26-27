package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.cmdlib.cmd.Command;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Plan;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;

/**
 * Sim/dev harness for one planner leg in isolation: garden start,
 * then the garden-intake leg intended for the loading shoot pose
 * (which side-switches back to garden when no hive tag is seen, as
 * in the simulator). Registered in TeamCodeSim's mode list so ftcsim
 * discovers it; the public no-arg constructor and named
 * {@code @TeleOp} are what OpMode discovery instantiates.
 */
@TeleOp(name = "PathPlannerTestSim")
public class PathPlannerTestSim extends PathPlannerOpMode {
    public PathPlannerTestSim() {
        super("PathPlannerTestSim", Position.GARDEN_START);
    }

    @Override
    protected Command build() {
        return Plan.sequence(Constants.StartPoses.gardenArea,
                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT));
    }
}
