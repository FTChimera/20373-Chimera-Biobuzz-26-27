package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.cmdlib.cmd.Command;

import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.Plan;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.SideSwitchShoot;

@TeleOp
public class pathplannertestsim extends PathPlannerOpMode {
    protected pathplannertestsim() {
        super("PathPlannerTestSim", Position.GARDEN_START);
    }

    @Override
    protected Command build() {
        return Plan.sequence(Constants.StartPoses.gardenArea,
                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT));
    }
}
