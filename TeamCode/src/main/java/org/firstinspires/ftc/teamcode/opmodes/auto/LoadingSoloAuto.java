package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.rmsftc.cmdlib.cmd.Command;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.ftc.ArchitecturalOpMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.planners.Plan;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootGardenPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromShootLoadingPose;
import org.firstinspires.ftc.teamcode.planners.modules.FromStartLoadingPose;
import com.rmsftc.utils.RobotMode;

/**
 * Loading solo auto, max points. Assumes the alliance partner tips the
 * hive once at the beginning of auto at garden, so the loading shoot
 * (TIPPED) works from the start with no garden cycle needed first.
 * Loading start, shoot preloads, north flower intake (shoot at
 * loading), west flower intake to garden shoot, garden intake and
 * garden shoot, then park. Fastest cycles first so the most points
 * are banked even if the 30 s clock cuts the last cycle short. Uses
 * only existing planners; no new modules.
 */

@Autonomous(name = "Loading Solo Autonomous", group = Constants.COMPETITION_GROUP, preselectTeleOp = MainTeleOp.NAME)
public class LoadingSoloAuto extends ArchitecturalOpMode {
    Robot robot;
    boolean isStopped = false;
    Command plan;
    boolean startParked;
    boolean startLeaved;
    private boolean started;
    private double lastParkAttemptTimeSec = Double.NEGATIVE_INFINITY;

    @Override
    protected void onInit() {
        OpModeStorage.beginAuto(org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.loadingArea);
        robot = new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(), RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        robot.matchMode = OpModeStorage.matchMode.get();
        robot.debug = true;
        robot.setSmartShooterControl(true);
    }

    @Override
    protected void build(ArchitectureManager manager) {
        plan = Plan.sequence(Position.LOADING_START, org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.loadingArea,
                new FromStartLoadingPose.ShootPreloads(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot),
                new FromShootLoadingPose.ToIntakeWestFlowerToGarden(robot),
                new FromShootGardenPose.ToIntakeGarden(robot));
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
        robot.telemetry.addData("LoadingSolo plan", plan == null ? "not scheduled" : manager.scheduler().isScheduled(plan));
        robot.telemetry.addData("LoadingSolo follower mode", robot.follower.mode());
        robot.telemetry.addData("LoadingSolo follower path", robot.follower.pathIndex());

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
