package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.utils.RobotMode;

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
 *
 * <p>Runs RobotMode.TEST (no match clock), like ParkingTest and
 * LeaveTest. This harness exists to observe the side switch; under
 * the 30 s autonomous clock the switch time-budget gate refuses the
 * switch whenever the ftcsim plant reaches the VISION decision late
 * and the leg blind-feeds from the loading side instead
 * (2026-12-20, "even though side switch is allowed it feeds like no
 * side switch happened"). The budget gate itself is match
 * protection and stays; only the harness clock changes. TEST never
 * time-parks and never hits the deadline (Robot.shouldPark and
 * PathPlannerOpMode.deadlineExceeded guard TEST explicitly,
 * 2026-12-29): park runs only after the plan finishes, however
 * long the ftcsim plant takes, and the latched "Park trigger"
 * telemetry line says which trigger fired.
 */
@TeleOp(name = "PathPlannerTestSim")
public class PathPlannerTestSim extends PathPlannerOpMode {
    public PathPlannerTestSim() {
        super("PathPlannerTestSim", Position.GARDEN_START);
    }

    @Override
    protected RobotMode robotMode() {
        return RobotMode.TEST;
    }

    @Override
    protected void addTelemetry() {
        super.addTelemetry();
        // Tree state every loop: without it a stranded position
        // (still GARDEN_START after the preload feed) is invisible and
        // the garden leg's no-op degrade reads as "shoots, then parks"
        // (2026-12-27). GardenSoloAuto shows the same lines.
        robot.telemetry.addData("PathPlannerTestSim state position", state.position());
        robot.telemetry.addData("PathPlannerTestSim intakes done", state.intakesDone());
        robot.telemetry.addData("PathPlannerTestSim attempted batches", state.attemptedBatches());
        robot.telemetry.addData("PathPlannerTestSim control-path failure", state.controlPathFailure());
    }

    @Override
    protected Command buildPlan() {
        return Plan.sequence(Position.GARDEN_START, Constants.StartPoses.gardenArea,
                new SideSwitchShoot.ShootPreloads(robot, state),
                new SideSwitchShoot.Garden(robot, state, Position.LOADING_SHOOT));
    }
}
