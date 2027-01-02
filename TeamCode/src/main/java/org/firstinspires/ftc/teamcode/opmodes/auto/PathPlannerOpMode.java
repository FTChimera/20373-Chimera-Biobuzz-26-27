package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.ftc.ArchitectureManager;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import org.firstinspires.ftc.teamcode.planners.PathPlanner;
import org.firstinspires.ftc.teamcode.planners.Plan;
import org.firstinspires.ftc.teamcode.planners.Position;
import org.firstinspires.ftc.teamcode.planners.tree.TreeState;

/**
 * Shared shape of the planner autonomous OpModes: everything except
 * what runs is identical across them (robot setup, first-tick start,
 * stop rule, park/leave end-game, telemetry), so it lives here once.
 * A subclass is just its {@code @Autonomous} annotation, a constructor
 * naming its telemetry label and start position, and {@link #build()}
 * returning what to schedule — the fixed-plan autos return their legs
 * in order via {@link #sequence(PathPlanner...)}; GardenSoloAuto
 * returns its DynamicCycleCommand and overrides {@link #addTelemetry()}
 * with the cycle state instead of the plan/follower lines below.
 * ParkAuto and the {@code @Disabled} autos keep their own shapes.
 *
 * <p>{@link #state} is the one shared {@link TreeState} for the auto.
 * Pass the same instance to every SideSwitchShoot and
 * FromShootAnyPosition leg in {@link #build()}: their
 * runtime forms read the current side from it at leg start, so a leg
 * already placed in a fixed sequence adapts after a preceding side
 * switch, and they write the end side back -- SideSwitchShoot's
 * shoot records the side actually shot from (with outcome and
 * intake area), and a FromShootAnyPosition TreeState leg records
 * its intended side and intake area when it finishes naturally.
 * That read/write cycle is what keeps the shared state truthful for
 * chaining runtime legs. It is
 * initialized in {@link #onInit()} for this auto's start position,
 * so it is ready before {@code build()} runs. Autos whose legs are
 * all plain planners can ignore it.
 */
public abstract class PathPlannerOpMode extends ArchitecturalOpMode {
    protected Robot robot;
    // One shared instance for the whole auto (see class javadoc);
    // created here so it is never null, reset in onInit() each run.
    protected final TreeState state = new TreeState();
    private final String telemetryLabel;
    private final Position startPosition;
    private boolean isStopped = false;
    private Command plan;
    private boolean startParked;
    private boolean startLeaved;
    // Park-then-leave endgame: once the park settles, the OpMode ends
    // only when the leave is also done (or the robot is not touching a
    // wall). See ParkLeaveEndgame.
    private final ParkLeaveEndgame parkLeave = new ParkLeaveEndgame();
    private boolean started;
    private double lastParkAttemptTimeSec = Double.NEGATIVE_INFINITY;
    // Why park first triggered, latched for telemetry: in a TEST
    // harness a park at ~30 s reads as the match clock firing, when
    // the only TEST park path is plan-finished (2026-12-29).
    private String parkTrigger = "";

    protected PathPlannerOpMode(String telemetryLabel, Position startPosition) {
        this.telemetryLabel = telemetryLabel;
        this.startPosition = startPosition;
    }

    /** This auto's legs, in order. Called once from build(manager). */
    protected abstract Command buildPlan();

    /** Plan.sequence from this auto's start position/pose. */
    protected final Command sequence(PathPlanner... legs) {
        return Plan.sequence(startPosition, startPose(), legs);
    }

    /**
     * This auto's per-loop telemetry lines, added after robot.update()
     * and before the park/leave block. The fixed-plan autos show the
     * plan/follower lines; GardenSoloAuto overrides with its cycle
     * state.
     */
    protected void addTelemetry() {
        robot.telemetry.addData(telemetryLabel + " plan", plan == null ? "not scheduled" : manager.scheduler().isScheduled(plan));
        robot.telemetry.addData(telemetryLabel + " follower mode", robot.follower.mode());
        robot.telemetry.addData(telemetryLabel + " follower path", robot.follower.pathIndex());
    }

    private Pose startPose() {
        switch (startPosition) {
            case GARDEN_START: return Constants.StartPoses.gardenArea;
            case LOADING_START: return Constants.StartPoses.loadingArea;
            default: throw new IllegalStateException("No start pose for " + startPosition);
        }
    }

    @Override
    protected void onInit() {
        // Ready before build() runs (onInit precedes build(manager)):
        // reset, then record this auto's start — initialize() alone
        // would leave a loading-start auto at GARDEN_START.
        state.initialize();
        state.setPosition(startPosition);
        CommonKt.init(OpModeStorage.allianceColor.get());
        OpModeStorage.beginAuto(startPose());
        robot = createRobot();
        robot.debug = true;
        robot.setSmartShooterControl(true);
    }

    // Seam for the sim tests, which substitute a rig-built Robot; the
    // autos that used to inline this construction get the same Robot.
    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                robotMode(), OpModeStorage.pose.get());
    }

    /**
     * Match clock for this OpMode. Real autos run the 30 s autonomous
     * limit, and the side-switch/leg time budgets and park trigger
     * read it. A dev harness that exists to observe a leg
     * (PathPlannerTestSim) overrides this with RobotMode.TEST, like
     * ParkingTest/LeaveTest: under the 30 s clock the ftcsim plant
     * reaches the VISION decision slower than the unit plant, the
     * switch budget gate (correctly, for a match) refuses the switch,
     * and the harness blind-feeds instead of showing the switch it
     * exists to show (2026-12-20).
     */
    protected RobotMode robotMode() {
        return RobotMode.AUTONOMOUS;
    }

    /**
     * Match-clock deadline. TEST has no deadline, explicitly: the
     * harness must run past 30 s without the stop rule firing, not
     * merely because TEST's time limit is Integer.MAX_VALUE seconds.
     * Pure, for tests.
     */
    static boolean deadlineExceeded(RobotMode mode, double timeRemainingSec) {
        return mode != RobotMode.TEST && timeRemainingSec <= 0;
    }

    @Override
    protected final void build(ArchitectureManager manager) {
        plan = buildPlan();
        manager.schedule(plan);
    }

    @Override
    protected void onLoop() {
        // robot.start() (match timer, lights, vision) runs on the first
        // loop tick, before the first robot.update() that reads the
        // timer. BA 1.1.0's ArchitecturalOpMode does provide onStart()
        // (it runs before manager.startAll()); this OpMode does not use
        // it, so the first leg's start() runs before robot.start().
        if (!started) {
            robot.start();
            started = true;
        }
        // The deadline is the backstop and ends the OpMode regardless of
        // park/leave state. TEST never hits it (deadlineExceeded).
        if (deadlineExceeded(robot.robotMode, robot.opModeTimeRemaining())) {
            stopAutonomous();
            return;
        }

        robot.update();
        addTelemetry();
        // Latched failure lines, re-added every loop for every auto
        // (GardenSoloAuto included, hence here and not in
        // addTelemetry): a leg that degraded to a no-op or an aborted
        // control path otherwise shows for one tick and the auto just
        // looks like it parked early (2026-12-27). Conditional, so a
        // healthy auto pays no telemetry for them.
        if (!robot.legPathFailure().isEmpty()) {
            robot.telemetry.addData("Leg path failure (latched)", robot.legPathFailure());
        }
        if (!robot.followTimeout().isEmpty()) {
            robot.telemetry.addData("Follow timeout (latched)", robot.followTimeout());
        }
        if (!robot.skippedLineup().isEmpty()) {
            robot.telemetry.addData("Skipped lineup (latched)", robot.skippedLineup());
        }
        // Deployer commanded state every loop: flower deploy is a
        // completion-triggered action, so "flower didnt deploy"
        // (2026-12-28) is only diagnosable if the commanded state is
        // visible while the leg runs.
        java.util.List<String> legTimings = robot.legTimings();
        for (int i = 0; i < legTimings.size(); i++) {
            robot.telemetry.addData("Leg timing " + i, legTimings.get(i));
        }
        robot.telemetry.addData("Deployer commanded",
                robot.intake.isDeployed() ? "DEPLOYED" : "STOWED");
        robot.telemetry.addData("Deployer servo position", "%.4f",
                robot.intake.deployerServoReportedPosition());
        if (state.controlPathAborted()) {
            robot.telemetry.addData("Tree control-path failure (latched)", state.controlPathFailure());
            robot.telemetry.addData("Tree state position (latched)", state.position());
        }
        if (!Double.isNaN(state.lastFeedEndPositionErrorIn())) {
            robot.telemetry.addData("Tree last shot position error decision/feed-end (in)",
                    "%.3f / %.3f", state.lastDecisionPositionErrorIn(),
                    state.lastFeedEndPositionErrorIn());
        }

        // Park-stop requires the selected park pose, not merely overlap
        // with the loading zone: overlap starts when any part of the
        // body crosses the zone edge, and stopping there left the robot
        // only partly in. Settling on the pose is not the end either:
        // the pose still counts as touching the wall (edge 1.5 in out,
        // touch margin 5 in), so the leave must take effect and finish
        // before the OpMode ends. ParkLeaveEndgame sequences that; the
        // leave target still overlaps the zone, so PARK is kept.
        ParkLeaveEndgame.Action endgame = parkLeave.update(
                robot.getOpModeTimeSeconds(),
                startParked && robot.settledAtSelectedParkPose(),
                clearOfWalls(),
                robot.follower.following(),
                robot.getVelocity().toVector2D().magnitude());
        if (endgame == ParkLeaveEndgame.Action.STOP) {
            stopAutonomous();
            return;
        }
        if (endgame == ParkLeaveEndgame.Action.START_LEAVE) {
            // The gate retries on its own interval if this fails to
            // start or ends short; its timeout ends the OpMode anyway.
            robot.moveToLeaveZoneAfterPark();
            robot.telemetry.update();
            return;
        }
        if (parkLeave.parkDone()) {
            // Leave in progress: do not let the park retry below drive
            // the robot back onto the park pose.
            robot.telemetry.update();
            return;
        }

        // A park follow that ended idle short of the selected pose gets
        // retried; a follower still holding the endpoint is correcting
        // toward it and is left alone.
        boolean parkEndedShort = startParked && robot.follower.idle()
                && !robot.atSelectedParkPose();
        boolean planFinished = plan != null
                && !manager.scheduler().isScheduled(plan);
        // shouldPark() is the only time-based trigger and is always
        // false in TEST, so a TEST harness parks only when its plan
        // finishes (or a park retry), however long the legs take.
        boolean timeToPark = robot.shouldPark();
        if (parkTrigger.isEmpty()
                && (parkEndedShort || timeToPark || planFinished)) {
            // Remaining/estimate at the trigger tick: "parked after a
            // side switch with seconds left" (2026-12-29) is only
            // diagnosable if the latched line shows whether
            // remaining <= estimate actually held (match clock), or
            // the plan finished/degraded with time to spare.
            parkTrigger = (parkEndedShort ? "park retry (ended short)"
                    : timeToPark ? "match clock (shouldPark)"
                    : "plan finished")
                    + " at " + String.format("%.1f", robot.getOpModeTimeSeconds())
                    + " s, mode " + robot.robotMode
                    + String.format(", remaining %.1f s, park estimate %.1f s, pose %s",
                            robot.opModeTimeRemaining(),
                            robot.parkTimeEstimateSeconds(), robot.getPose());
        }
        if (!parkTrigger.isEmpty()) {
            robot.telemetry.addData("Park trigger (latched)", parkTrigger);
        }
        // Post-switch shot pending (switch arrived, batch loaded,
        // align/spin-up/feed ahead) and the park clock fired: do
        // not throw the batch away by cancelling into a plain park.
        // The switch budget counts corridor + 0.9 s feed + park, but
        // not align (up to 2 s) or spin-up (up to 1.5 s), so a slow
        // switch meets shouldPark() on arrival before feeding
        // (2027-01-01, Partner + sim). Instead park while
        // auto-aligning and feeding on the move: cancel the plan,
        // start the park drive, and hand the shot to Robot, which
        // executes it alongside the park path. Only the match-clock
        // trigger qualifies; plan-finished means no shot is pending.
        boolean alignParkFeed = timeToPark && state.postSwitchShotPending();
        // Never interrupt a feed already in progress: while the transfer
        // is actually feeding, park waits, then starts on the first tick
        // after feeding ends. A lineup/spin-up wait may be interrupted
        // -- except a post-switch shot, which alignParkFeed preserves
        // through the park drive instead of cancelling outright.
        if ((parkEndedShort || timeToPark || planFinished)
                && !robot.isFeeding() && (!startParked || parkEndedShort)
                && !startLeaved) {
            double now = robot.getOpModeTimeSeconds();
            if (now - lastParkAttemptTimeSec >= Constants.Robot.Park.RETRY_INTERVAL_SEC) {
                lastParkAttemptTimeSec = now;
                // Build the park path BEFORE cancelling the plan
                // (auto review e9d0485, finding 2): cancelling
                // first stopped the robot wherever it was, and
                // when no park route existed from there (near a
                // flower/hive base) every retry failed from the
                // same stopped pose. Cancel only when a park or
                // leave route exists, or the plan is already done
                // and there is nothing left to preserve; otherwise
                // the plan keeps running (it may drive somewhere
                // routable, or finish) and this retries on the
                // park interval.
                boolean planRunning = plan != null
                        && manager.scheduler().isScheduled(plan);
                if (!planRunning || robot.parkPathAvailable()
                        || robot.leavePathAvailable()) {
                    cancelPlan();
                    startParked = robot.moveToParkZone();
                    // Leave is the end-of-auto fallback, only in the low-time
                    // window and only when the park path never started: the
                    // park keeps its retry chances until then.
                    if (!startParked && robot.shouldPark()) {
                        startLeaved = robot.moveToLeaveZone();
                    }
                    if (alignParkFeed && (startParked || startLeaved)) {
                        // Shot preserved through the park/leave drive.
                        // If neither started, the pending flag stays
                        // set and the park retry re-enters here.
                        robot.beginParkAlignFeed();
                        state.clearPostSwitchShotPending();
                    }
                } else {
                    robot.telemetry.addData("Park deferred",
                            "no park/leave route from here; plan kept running");
                }
            }
        }
        robot.telemetry.update();
    }

    @Override
    public void onStop() {
        try {
            cleanup();
        } finally {
            super.onStop();
        }
    }

    // An invalid pose cannot prove the robot is clear of the walls;
    // treat it as touching so the gate waits for its timeout (or the
    // match clock) instead of ending on bad data.
    private boolean clearOfWalls() {
        try {
            return robot.isClearOfWalls();
        } catch (IllegalArgumentException invalidPose) {
            return false;
        }
    }

    private void stopAutonomous() {
        if (isStopped) {
            return;
        }
        cleanup();
        interrupt();
    }

    private void cleanup() {
        if (isStopped) return;
        isStopped = true;
        try {
            cancelPlan();
            if (robot != null) {
                OpModeStorage.setEndVals(robot.getPoseCompensatedForVelocity());
            }
        } finally {
            if (robot != null) robot.stopEverything();
        }
    }

    private void cancelPlan() {
        if (plan != null && manager.scheduler().isScheduled(plan)) {
            manager.cancel(plan);
        }
    }
}
