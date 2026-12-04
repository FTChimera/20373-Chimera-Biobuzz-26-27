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
import org.firstinspires.ftc.teamcode.planners.modules.FromStartGardenPose;
import com.rmsftc.utils.RobotMode;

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
public class GardenSoloAutoPartner extends ArchitecturalOpMode {
    Robot robot;
    boolean isStopped = false;
    Command plan;
    boolean startParked;
    boolean startLeaved;
    private boolean started;
    private double lastParkAttemptTimeSec = Double.NEGATIVE_INFINITY;

    @Override
    protected void onInit() {
        OpModeStorage.beginAuto(org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea);
        robot = new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(), RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        robot.matchMode = OpModeStorage.matchMode.get();
        robot.debug = true;
        robot.setSmartShooterControl(true);
    }

    @Override
    protected void build(ArchitectureManager manager) {
        plan = Plan.sequence(Position.GARDEN_START, org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea,
                new FromStartGardenPose.ShootPreloads(robot),
                new FromShootGardenPose.ToIntakeGardenToLoading(robot),
                new FromShootLoadingPose.ToIntakeFromNorthFlower(robot),
                new FromShootLoadingPose.ToIntakePartnerPreloadsToGarden(robot),
                new FromShootGardenPose.ToIntakeFromWestFlower(robot));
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
        robot.telemetry.addData("GardenSoloPartner plan", plan == null ? "not scheduled" : manager.scheduler().isScheduled(plan));
        robot.telemetry.addData("GardenSoloPartner follower mode", robot.follower.mode());
        robot.telemetry.addData("GardenSoloPartner follower path", robot.follower.pathIndex());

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
