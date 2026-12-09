package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.ftc.ArchitecturalOpMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.DynamicCycleCommand;
import org.firstinspires.ftc.teamcode.planners.tree.GardenSoloLegSelector;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;
import com.rmsftc.utils.RobotMode;

/**
 * Garden solo auto, Plan version: garden start, then the same
 * shoot/intake cycle the tree auto ran, driven by one
 * {@link DynamicCycleCommand} instead of a ReactiveSelector. The
 * cycle picks each leg from the tip model (preload shoot, garden
 * intake to loading, north flower, partner-preloads intake to garden,
 * west flower, park) and re-picks after every leg, so a side switch or
 * a skipped shot changes what runs next — but the stop conditions are
 * only checked between legs, never mid-leg, and a leg failure stops
 * the cycle explicitly instead of latching a park branch. The
 * park/leave end-game, the stop rule and the onLoop shape are the
 * shared plan-auto ones (see GardenSoloAutoPartner); the shoot phases,
 * the tip model and the plain tag rule are the tree's, reused
 * unchanged.
 */

@Autonomous(name = "Garden Solo Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class GardenSoloAuto extends ArchitecturalOpMode {
    Robot robot;
    boolean isStopped = false;
    Command plan;
    boolean startParked;
    boolean startLeaved;
    private boolean started;
    private double lastParkAttemptTimeSec = Double.NEGATIVE_INFINITY;
    private TreeState state;
    private GardenSoloLegSelector selector;
    private DynamicCycleCommand cycle;

    @Override
    protected void onInit() {
        OpModeStorage.beginAuto(org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea);
        robot = createRobot();
        robot.matchMode = OpModeStorage.matchMode.get();
        robot.debug = true;
        robot.setSmartShooterControl(true);
    }

    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
    }

    @Override
    protected void build(ArchitectureManager manager) {
        state = new TreeState();
        state.initialize();
        selector = new GardenSoloLegSelector(robot, state);
        cycle = new DynamicCycleCommand(selector, robot::shouldPark,
                robot.follower, robot.shooter, robot.transfer, robot.intake);
        plan = cycle;
        manager.schedule(plan);
    }

    @Override
    protected void onLoop() {
        // ArchitecturalOpMode has no start() hook: robot.start() (match
        // timer, lights, vision) runs on the first loop tick, before the
        // first robot.update() that reads the timer.
        if (!started) {
            robot.start();
            started = true;
        }
        if (robot.opModeTimeRemaining() <= 0 || (startParked&&robot.inParkZone()&&robot.getVelocity().toVector2D().magnitude()<=2)) {
            stopAutonomous();
            return;
        }

        robot.update();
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
        robot.telemetry.addData("GardenSolo follower mode", robot.follower.mode());
        robot.telemetry.addData("GardenSolo follower path", robot.follower.pathIndex());

        if ((robot.shouldPark() || (plan != null && !manager.scheduler().isScheduled(plan))) && !startParked && !startLeaved) {
            double now = robot.getOpModeTimeSeconds();
            if (now - lastParkAttemptTimeSec >= org.firstinspires.ftc.teamcode.planners.Constants.Robot.Park.RETRY_INTERVAL_SEC) {
                lastParkAttemptTimeSec = now;
                cancelPlan();
                startParked = robot.moveToParkZone();
                // Leave is the end-of-auto fallback, only in the low-time
                // window and only when the park path never started: the
                // park keeps its retry chances until then.
                if (!startParked && robot.shouldPark()) {
                    startLeaved = robot.moveToLeaveZone();
                }
            }
        }
        robot.telemetry.update();
    }

    @Override
    public void onStop() {
        if (!isStopped) {
            OpModeStorage.setEndVals(robot.getPoseCompensatedForVelocity());
            robot.stopEverything();
            isStopped = true;
        }
        super.onStop();
    }

    private void stopAutonomous() {
        if (isStopped) {
            return;
        }
        OpModeStorage.setEndVals(robot.getPoseCompensatedForVelocity());
        cancelPlan();
        robot.stopEverything();
        isStopped = true;
        interrupt();
    }

    private void cancelPlan() {
        if (plan != null && manager.scheduler().isScheduled(plan)) {
            manager.cancel(plan);
        }
    }
}
