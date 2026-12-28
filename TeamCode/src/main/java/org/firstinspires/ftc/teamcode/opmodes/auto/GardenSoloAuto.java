package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.rmsftc.cmd1.cmd.Command;

import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.DynamicCycleCommand;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.GardenSoloLegSelector;

/**
 * Garden solo auto, Plan version: garden start, then the same
 * shoot/intake cycle the tree auto ran, driven by one
 * {@link DynamicCycleCommand} instead of a ReactiveSelector. The
 * cycle picks each leg from the tip model (preload shoot, garden
 * intake to loading, north flower, partner-preloads intake to garden,
 * west flower, park) and re-picks after every leg, so a side switch or
 * a skipped shot changes what runs next — but the stop conditions are
 * only checked between legs, never mid-leg, and a leg failure stops
 * the cycle explicitly instead of latching a park branch. The robot
 * setup, stop rule, park/leave end-game and onLoop shape are
 * {@link PathPlannerOpMode}'s, shared with the fixed-plan autos; only
 * {@link #build()} (the cycle) and the cycle-state telemetry are this
 * auto's own. The shoot phases, the tip model and the plain tag rule
 * are the tree's, reused unchanged.
 */

@Deprecated
@Disabled
@Autonomous(name = "Garden Solo Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenSoloAuto extends PathPlannerOpMode {
    private GardenSoloLegSelector selector;
    private DynamicCycleCommand cycle;

    public GardenSoloAuto() {
        super("GardenSolo", Position.GARDEN_START);
    }

    @Override
    protected Command buildPlan() {
        // state is PathPlannerOpMode's, already initialized for the
        // garden start in onInit.
        selector = new GardenSoloLegSelector(robot, state);
        cycle = new DynamicCycleCommand(selector, robot::shouldPark,
                robot.follower, robot.shooter, robot.transfer, robot.intake);
        return cycle;
    }

    @Override
    protected void addTelemetry() {
        robot.telemetry.addData("GardenSolo cycle position", state.position());
        robot.telemetry.addData("GardenSolo cycle hypothetical hive", state.predictedHiveState());
        robot.telemetry.addData("GardenSolo cycle attempted batches", state.attemptedBatches());
        robot.telemetry.addData("GardenSolo cycle score confirmation", "UNAVAILABLE (timed feeds only)");
        robot.telemetry.addData("GardenSolo cycle prediction uncertain", state.predictionUncertain());
        robot.telemetry.addData("GardenSolo cycle last batch outcome", state.lastShotOutcome());
        robot.telemetry.addData("GardenSolo cycle last pose settled", state.lastShotSettled());
        robot.telemetry.addData("GardenSolo cycle last tag seen", state.lastShotTagConfirmed());
        robot.telemetry.addData("GardenSolo cycle control-path failure", state.controlPathFailure());
        robot.telemetry.addData("GardenSolo cycle failed", cycle.failed());
        robot.telemetry.addData("GardenSolo cycle intakes done", state.intakesDone());
        robot.telemetry.addData("GardenSolo cycle next", selector.lastSelection());
        robot.telemetry.addData("GardenSolo cycle budget blocked", selector.budgetBlocked());
        robot.telemetry.addData("GardenSolo follower mode", robot.follower.mode());
        robot.telemetry.addData("GardenSolo follower path", robot.follower.pathIndex());
    }
}
