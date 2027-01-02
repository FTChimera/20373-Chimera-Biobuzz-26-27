package org.firstinspires.ftc.teamcode.mechanisms;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.planners.commands.ParkingCommand;
import org.firstinspires.ftc.teamcode.planners.commands.ShooterCommands;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import com.rmsftc.utils.DriveVector;
import org.firstinspires.ftc.teamcode.util.SimEnvironment;
import org.firstinspires.ftc.teamcode.util.dashboard.DashboardVars;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.RobotMode;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.teamcode.util.game.LeaveZone;
import com.rmsftc.utils.math.Pose;
import org.firstinspires.ftc.teamcode.util.shotcalc.AutoAimerCalculator;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmTuning;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmSolver;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmVelocityFilter;

import java.util.List;
import java.util.Objects;
import java.util.function.Function;

public class Robot {
    private boolean running;

    public RobotMode robotMode;
    public Follower follower;
    public Intake intake;
    public Transfer transfer;
    public Shooter shooter;
    public Lights lights;
    public Vision vision;
    public AutoAimerCalculator autoAimerCalculator;
    // Conditioned velocity for shoot-on-the-move (EMA + deadband +
    // shooter-offset tangential term); updated once per tick.
    public final SotmVelocityFilter sotmVelocityFilter = new SotmVelocityFilter();
    public final DriverTrims driverTrims = new DriverTrims();
    public Field field;
    private final LeaveZone leaveZone = new LeaveZone();
    public HardwareMap.DeviceMapping<VoltageSensor> voltageSensors;
    public MultipleTelemetry telemetry;
    public List<LynxModule> allHubs;
    public AllianceColor allianceColor;

    public DriveVector drivePowers;
    public boolean holdIfNoInput;
    public boolean setTeleOpDrive;
    private boolean autoAlignRequested = false;
    private ParkingCommand parkCommand;
    // Post-switch shot preserved through the park drive (2027-01-01):
    // a ShotCommand executed from update() alongside parkCommand.
    // It has no follower requirement, so align (heading override
    // while following) + spin-up + feed compose with the park path.
    private ShooterCommands.ShotCommand parkAlignFeed;
    // While parkAlignFeed runs, setAutoAlign must never re-hold:
    // ParkingCommand's staging/align holds abort if replaced, and
    // the park endpoint hold owns the final heading. Align applies
    // only as a heading override while the park path is followed.
    private boolean alignOnlyWhileFollowing = false;

    /** FTCUtils clock: Helper tracks per-loop dt; startNanos anchors
     * op-mode elapsed time. Both (re)started in {@link #start()}. */
    public final Clock clock;
    private Clock.Helper clockHelper;
    private long startNanos;
    // 0, not 1: a first-loop dt of 1 s would corrupt the first
    // setAutoAlign hold (calculateHold) and any first-tick control math.
    double dt = 0;

    // Automatic-park travel-time estimate, refreshed at most twice per
    // second in the endgame window (see parkTimeEstimateSeconds()).
    private double cachedParkTimeEstimateSec =
            Constants.Robot.AutoPark.FALLBACK_START_TIME_REMAINING_SEC;
    private double lastParkEstimateComputeSec = Double.NEGATIVE_INFINITY;

    /** SOTM solution solved by the auto-aim stage THIS tick, handed to
     * the smart shooter so the coupled solve runs once per loop. Null
     * when SOTM is off or the auto-aim stage degraded this tick (the
     * shot calculator then solves itself, as before). */
    private SotmSolver.Solution sotmSolutionThisTick;

    // First leg path-build failure this OpMode, latched for persistent
    // telemetry: the leg degrades to a no-op and the one-tick
    // "Leg path failed" line flashes past unreadable, so without this
    // a silently skipped leg looks like the plan just ended
    // (PathPlannerTestSim, 2026-12-27). First failure wins: it is the
    // root cause; later ones are usually its downstream.
    private String legPathFailure = "";

    public void latchLegPathFailure(String failure) {
        if (legPathFailure.isEmpty() && failure != null) legPathFailure = failure;
    }

    public String legPathFailure() {
        return legPathFailure;
    }

    // First follow timeout this OpMode, latched like legPathFailure:
    // a non-strict follow that times out silently completes and the
    // sequence proceeds from wherever the robot stopped, so without
    // this a timed-out leg looks identical to success in telemetry
    // (Garden Solo Partner facing the corner at loading, 2026-12-28).
    private String followTimeout = "";

    public void latchFollowTimeout(String timeout) {
        if (followTimeout.isEmpty() && timeout != null) followTimeout = timeout;
    }

    public String followTimeout() {
        return followTimeout;
    }

    // First lineup/shoot skipped by the strict completion gate,
    // latched separately from followTimeout so both the root cause
    // (timeout) and the consequence (skipped shot) stay visible.
    private String skippedLineup = "";

    public void latchSkippedLineup(String reason) {
        if (skippedLineup.isEmpty() && reason != null) skippedLineup = reason;
    }

    public String skippedLineup() {
        return skippedLineup;
    }

    // Per-leg phase timings this OpMode (Step 0 measurement,
    // 2026-12-28): every robot-labelled follow and tree shoot phase
    // appends one line on completion, latched for telemetry so one
    // Partner run replaces the estimated leg times in the time-cut
    // plan with measured ones. Capped so a long teleop/test cannot
    // grow it without bound; autos produce ~15 lines.
    private final java.util.List<String> legTimings = new java.util.ArrayList<>();

    public void recordLegTiming(String timing) {
        if (timing != null && legTimings.size() < 40) legTimings.add(timing);
    }

    public java.util.List<String> legTimings() {
        return java.util.Collections.unmodifiableList(legTimings);
    }

    public boolean smartIntakeControl = false;
    public boolean smartShooterControl = false;
    public boolean debug = false;

    public Robot(Telemetry telemetry, HardwareMap hardwareMap, AllianceColor color, RobotMode robotMode, Pose startingPose) {
        this(telemetry, hardwareMap, color, robotMode, startingPose, Clock.SYSTEM,
                org.firstinspires.ftc.teamcode.pedro.Constants::createFollower);
    }

    /** Injects time and localization/drive wiring while keeping the real mechanisms and update loop. */
    public Robot(Telemetry telemetry, HardwareMap hardwareMap, AllianceColor color,
                 RobotMode robotMode, Pose startingPose, Clock clock,
                 Function<HardwareMap, Follower> followerFactory) {
        this.clock = Objects.requireNonNull(clock, "clock");
        lastBatteryTime = clock.nowSeconds() * 1000.0;
        Objects.requireNonNull(followerFactory, "followerFactory");
        CommonKt.init(color);
        org.firstinspires.ftc.teamcode.pedro.Constants.PINPOINT_CONFIG.resetMode.set(robotMode==RobotMode.AUTONOMOUS? PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU: PinpointLocalizer.ResetMode.NONE);
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(true);
        follower = Objects.requireNonNull(followerFactory.apply(hardwareMap), "followerFactory returned null");
        follower.holdEnd.set(false);
        follower.localizer.setPose(startingPose);

        this.allianceColor = color;
        autoAimerCalculator = new AutoAimerCalculator(allianceColor);
        autoAimerCalculator.initializeCorrectedPose(startingPose);
        autoAimerCalculator.useFollowerHold = true; // IMPORTANT

        intake = new Intake(hardwareMap, color);
        transfer = new Transfer(hardwareMap, clock);
        shooter = new Shooter(hardwareMap, color, clock);
        // The single SOTM master flag, on the FTC Dashboard: every OpMode
        // builds a Robot in onInit, so this covers teleop and all autos.
        // Idempotent (DashboardVars tracks uploaded vars) and the var is
        // static, so repeated Robot constructions re-upload the same entry.
        DashboardVars.upload(Shooter.useSotm);
        SotmTuning.uploadAll();
        // ftcsim provides no Limelight, ArduCam, or Prism device, so in sim
        // all three are replaced with no-hardware stubs; on the robot this is
        // unchanged.
        lights = SimEnvironment.isSimulation()
                ? Lights.stub(hardwareMap, color) : new Lights(hardwareMap, color);
        vision = SimEnvironment.isSimulation()
                ? Vision.stub(hardwareMap, color) : new Vision(hardwareMap, color);
        field = new Field(color, 17, 17);
        this.robotMode = robotMode;
        voltageSensors = hardwareMap.voltageSensor;

        // A private zero, never the shared DriveVector.ZERO: setAutoAlign
        // edits drivePowers in place (turn()), and mutating the shared
        // zero would leak a stale turn power into every later
        // stopEverything() (which drives DriveVector.ZERO) and every other
        // robot in the same process.
        drivePowers = new DriveVector();
        holdIfNoInput = false;
        setTeleOpDrive = false;

        // Bulk caching
        allHubs = hardwareMap.getAll(LynxModule.class);
        allHubs.forEach(lynxModule -> lynxModule.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO));


        this.telemetry = buildTelemetry(telemetry);
        this.telemetry.clearAll();
    }

    /**
     * Builds the Robot's telemetry. On the robot the FTC Dashboard telemetry
     * is merged in; in sim the dashboard cannot initialize on the desktop JVM
     * (FtcDashboard's class initializer eagerly builds the singleton, whose
     * constructor needs an Android Activity), so plain telemetry only.
     * Package-private for the regression test.
     */
    static MultipleTelemetry buildTelemetry(Telemetry telemetry) {
        return SimEnvironment.isSimulation()
                ? new MultipleTelemetry(telemetry)
                : new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    public void start() {
        clockHelper = new Clock.Helper(clock);
        startNanos = clock.nowNanos();
        try {
            lights.start();
            vision.start();
            running = true;
        } catch (RuntimeException failure) {
            // A real stop: a robot that never started must not leave
            // motors or cameras running. Cleanup failures are suppressed
            // onto the start failure so the original cause is not masked.
            try {
                stopEverything();
            } catch (RuntimeException stopFailure) {
                suppress(failure, stopFailure);
            }
            throw failure;
        }
    }

    /**
     * One loop tick, degrade-and-continue: a transient throw must not
     * fail-stop the robot. The old contract called stopEverything() on
     * any update exception, which closes the ArduCam portal — and a
     * closed Vision instance cannot restart — so one bad tick (a NaN
     * pose in the shot solve, a debug-string throw) killed driving and
     * cameras until re-INIT. Now non-drivetrain stages are isolated in
     * {@link #updateRunningRobot()}, and a genuine core-stage failure
     * zeroes the outputs that can hurt (drive, shooter, feed), surfaces
     * the error, and retries the whole loop next tick: {@code running}
     * stays true and vision/lights are never stopped here. Only
     * {@link #stopEverything()} (real stop) closes the portal.
     */
    public void update() {
        if (!running) {
            throw new IllegalStateException("Robot must be started before update()");
        }
        try {
            updateRunningRobot();
        } catch (RuntimeException failure) {
            stopShooterAndFeed(failure);
            try {
                follower.drivetrain.drive(DriveVector.ZERO, false); // this coasts
            } catch (RuntimeException driveFailure) {
                suppress(failure, driveFailure);
            }
            reportUpdateFailure("Robot update", failure);
        } finally {
            // A requested auto-align is consumed by this tick even if a
            // stage threw before the follower ran; it must not leak a
            // stale heading override into the next tick.
            autoAlignRequested = false;
        }
    }

    private void updateRunningRobot() {
        clockHelper.update();
        dt = clockHelper.dtSeconds();
        // A battery-read throw is not worth stopping the robot for.
        runDegradedStage("Battery voltage", this::getBatteryVoltage);
        if (setTeleOpDrive) {
            try {
                if (holdIfNoInput) {
                    follower.driveOrHold(drivePowers);
                } else {
                    follower.manual(drivePowers);
                }
            } finally {
                // Consumed even if dispatch threw: stale drive powers
                // must not replay next tick.
                setTeleOpDrive = false;
            }
        }

        // Camera failure degrades to no new frames this tick; the portal
        // stays open and vision is retried next tick.
        runDegradedStage("Vision update", vision::update);
        // A bad pose/alliance must not block manual driving; the shot
        // solve below is what turns the shooter and feed off for it.
        sotmSolutionThisTick = null;
        runDegradedStage("Auto-aim update", () -> {
            updateHiveStateFromClosestHivePose();
            autoAimerCalculator.setHiveState(field.getHiveState());
            // Filter once per tick, before aimer and shooter read it.
            sotmVelocityFilter.update(getVelocity(), getHeading());
            autoAimerCalculator.updatePedro(getPose(), getVelocity(), getSotmVelocity(), dt,
                    SotmTuning.RELEASE_DELAY_SEC.get(), Shooter.useSotm.get());
            sotmSolutionThisTick = autoAimerCalculator.getLastSolution();
        });

        // Y released (setAutoAlign not called this loop): drop the
        // shoot-on-the-move heading override before the follower runs.
        if (!autoAlignRequested) follower.headingOverride = null;
        if (parkCommand != null) {
            try {
                if (!parkCommand.execute()) parkCommand = null;
            } catch (RuntimeException failure) {
                // Drop the broken park command so it cannot block the
                // follower every tick; OpMode retry logic can re-request.
                parkCommand = null;
                reportUpdateFailure("Park command", failure);
            }
        }
        if (parkAlignFeed != null) {
            // Align+feed during the park drive: keep requesting
            // auto-align through spin-up and feed (ShotCommand only
            // requests it during its align phase), gated to path
            // following so staging/endpoint holds are never
            // replaced. Executed before follower.update so the
            // heading override applies this tick.
            try {
                if (follower.following()) setAutoAlign();
                if (!parkAlignFeed.execute()) clearParkAlignFeed();
            } catch (RuntimeException failure) {
                clearParkAlignFeed();
                reportUpdateFailure("Park align+feed", failure);
            }
        }
        follower.update(dt);
        autoAlignRequested = false;
        if (smartIntakeControl) runDegradedStage("Smart intake", this::smartIntakeUpdate);
        if (smartShooterControl) {
            try {
                smartShooterUpdate();
            } catch (RuntimeException failure) {
                // Shot-solve validation (NaN pose, UNKNOWN alliance) or
                // any solve failure: shooter and feed off, everything
                // else keeps running. Smart control stays on, so the
                // solve retries next tick and recovers on its own when
                // the pose/alliance is valid again; the feed stays IDLE
                // until a command re-feeds, it does not auto-restart.
                stopShooterAndFeed(failure);
                reportUpdateFailure("Shot solve", failure);
            }
        }
        intake.update(/*follower.twist()*/);
        transfer.update();
        shooter.update();
        runDegradedStage("Lights", () -> {
            lightsControl();
            lights.update();
        });
        if (debug) runDegradedStage("Debug telemetry", this::debug);
    }

    /**
     * Runs a non-drivetrain stage in isolation: a throw is surfaced and
     * the rest of the tick still runs. The stage is retried next tick;
     * nothing is stopped or closed here.
     */
    private void runDegradedStage(String stage, Runnable action) {
        try {
            action.run();
        } catch (RuntimeException failure) {
            reportUpdateFailure(stage, failure);
        }
    }

    /** Zeroes shooter and feed, suppressing stop failures onto {@code failure}. */
    private void stopShooterAndFeed(RuntimeException failure) {
        try {
            shooter.stopImmediately();
        } catch (RuntimeException stopFailure) {
            suppress(failure, stopFailure);
        }
        try {
            transfer.stopImmediately();
        } catch (RuntimeException stopFailure) {
            suppress(failure, stopFailure);
        }
    }

    private static void suppress(RuntimeException failure, RuntimeException suppressed) {
        if (suppressed != failure) failure.addSuppressed(suppressed);
    }

    /**
     * Surfaces a degraded-tick failure in telemetry. Reporting itself
     * must never kill the loop: if telemetry is the broken stage, fall
     * back to the robot log and swallow even that.
     */
    private void reportUpdateFailure(String stage, RuntimeException failure) {
        StringBuilder message = new StringBuilder()
                .append(stage).append(" failed; degraded this tick: ").append(failure);
        for (Throwable suppressed : failure.getSuppressed()) {
            message.append(" (suppressed: ").append(suppressed).append(')');
        }
        try {
            telemetry.addData("Robot update degraded", message.toString());
        } catch (RuntimeException telemetryFailure) {
            try {
                RobotLog.ee("Robot", failure, "%s", message.toString());
            } catch (RuntimeException ignored) {
                // Nowhere left to report to; the loop still continues.
            }
        }
    }


    public void debug() {
        telemetry.addData("=== UTILS DEBUG ===", "\n Current Battery Voltage: "+ getBatteryVoltage()+"\n Min Battery Voltage: "+ getMinBatteryVoltage()+"\n Dt: "+dt*1000+"\n OpMode time (sec): "+ getOpModeTimeSeconds()+ "\n Time Remaining (sec): " + opModeTimeRemaining() + "\n Robot Mode: " +robotMode + "\n Alliance Color: " + allianceColor + "\n TeleOp brake: "+org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_MANUAL_BRAKE_MODE.get());telemetry.addData("\n === DRIVE POWERS ===", drivePowers.toString());
        telemetry.addData("=== FOLLOWER DEBUG ===", follower.debug().toString());
        telemetry.addData("Pose", getPose().toString());
        telemetry.addData("Hive state (closest hive pose)", field.getHiveState()
                + " (untipped " + String.format("%.1f", getPose().distance(Field.HiveState.UNTIPPED.goalPose(allianceColor)))
                + " in, tipped " + String.format("%.1f", getPose().distance(Field.HiveState.TIPPED.goalPose(allianceColor))) + " in)");
        telemetry.addData("=== INTAKE DEBUG ===", "\n"+intake.getDebugString());
        telemetry.addData("=== TRANSFER DEBUG ===", "\n"+transfer.getDebugString());
        telemetry.addData("=== SHOOTER DEBUG ===", "\n"+shooter.getDebugString());
        telemetry.addData("=== LIGHTS DEBUG ===", "\n"+lights.getDebugString());
        telemetry.addData("=== VISION DEBUG ===", "\n"+vision.getDebugString());
        telemetry.addData("=== AUTO AIMER CALCULATOR DEBUG ===", "\n"+autoAimerCalculator.getDebugString());
        telemetry.addData("=== SHOT CALC DEBUG ===", "\n"+shooter.shotCalculator.getDebugString());
    }
    public void stopAllSubsystems() {
        // Every device stop is attempted even if an earlier one throws;
        // the first failure is rethrown with later ones suppressed onto
        // it, so a cleanup throw never masks the original.
        RuntimeException failure = null;
        failure = collectStopFailure(failure, intake::stopImmediately);
        failure = collectStopFailure(failure, transfer::stopImmediately);
        failure = collectStopFailure(failure, shooter::stopImmediately);
        failure = collectStopFailure(failure, lights::stop);
        failure = collectStopFailure(failure, vision::stop);
        if (failure != null) throw failure;
    }

    /** Real stop: everything off, Vision portal closed, update() guarded. */
    public void stopEverything() {
        running = false;
        smartIntakeControl = false;
        smartShooterControl = false;
        setTeleOpDrive = false;
        parkCommand = null;
        clearParkAlignFeed();
        RuntimeException failure = collectStopFailure(null, this::stopAllSubsystems);
        failure = collectStopFailure(failure, follower::stop);
        failure = collectStopFailure(failure,
                () -> follower.drivetrain.drive(DriveVector.ZERO, false)); // this coasts
        if (failure != null) throw failure;
    }

    private static RuntimeException collectStopFailure(RuntimeException first, Runnable stop) {
        try {
            stop.run();
        } catch (RuntimeException failure) {
            if (first == null) return failure;
            suppress(first, failure);
        }
        return first;
    }

    /* UTILS/MATH/GEOM */

    double lastVolt = Double.NaN;
    /** Lowest battery voltage read this OpMode (sag depth); NaN until first valid read. */
    double minBatteryVoltage = Double.NaN;
    boolean isBatteryLowPower = false;
    double lastBatteryTime;
    public double getBatteryVoltage() {
        double cur = clock.nowSeconds() * 1000.0;
        if (cur - lastBatteryTime < Constants.Robot.Battery.CACHE_MS && !Double.isNaN(lastVolt)) {
            return lastVolt;
        }
        lastBatteryTime=cur;
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) {
                result = Math.min(result, voltage);
            }
        }
        if (result <= Constants.Robot.Battery.LOW_POWER_VOLTAGE_THRESHOLD-Constants.Robot.Battery.LOW_POWER_VOLTAGE_TOLERANCE) isBatteryLowPower=false; //TODO: We never want to be on low power mode
        else if (result >= Constants.Robot.Battery.LOW_POWER_VOLTAGE_THRESHOLD+Constants.Robot.Battery.LOW_POWER_VOLTAGE_TOLERANCE) isBatteryLowPower=false;
        lastVolt = result;
        if (Double.isFinite(result)
                && (Double.isNaN(minBatteryVoltage) || result < minBatteryVoltage)) {
            minBatteryVoltage = result;
        }
        return result;
    }

    /** Lowest battery voltage read this OpMode; NaN if never read validly. */
    public double getMinBatteryVoltage() {
        return minBatteryVoltage;
    }

    public double getOpModeTimeSeconds() {
        return (clock.nowNanos() - startNanos) / 1e9;
    }

    public double opModeTimeRemaining() {
        return robotMode.getTimeLimit()-getOpModeTimeSeconds();
    }

    public double getDt() {
        return dt;
    }

    public double distanceToLoadingZone() {
        return field.getClosestLoadingZoneDistanceToRobot(getPoseCompensatedForVelocity());
    }

    /* FOLLOWER */

    public void setManualBrake(boolean manualBrake) {
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_MANUAL_BRAKE_MODE.set(manualBrake);
    }

    public void setAutoMaxPathSpeed(double speed) {
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_MAX_PATH_SPEED.set(speed);
    }

    public Pose getPose() {
        return PoseFactory.of(follower.localizer.pose());
    }

    public double getHeading() {
        return getPose().heading();
    }

    public double getHeading(AngleUnit unit) {
        return unit.fromRadians(getHeading());
    }

    public MotionState getMotionState() { return follower.localizer.state(); }

    /** Returns the Robot's velocity, relative to the field */
    public Velocity getVelocity() {
        return follower.localizer.velocity();
    }

    /**
     * Velocity shoot-on-the-move math reads: EMA-filtered, deadbanded
     * under the stationary threshold, plus the shooter-offset
     * tangential term. Updated in the auto-aim stage each tick; before
     * the first tick it is zero.
     */
    public Velocity getSotmVelocity() {
        return sotmVelocityFilter.latest();
    }

    /** Returns the Robot's velocity, relative to the robot */
    public Twist getTwist() {
        return follower.localizer.twist();
    }

    public Velocity getDeltaPose() {
        return getVelocity().scale(dt);
    }

    public Pose getPoseCompensatedForVelocity() {
        //return PoseFactory.of(follower.localizer.pose().exp(follower.velocity(), dt));
        return autoAimerCalculator.getCorrectedPoseOrFallback(follower.localizer.pose());
    }

    public void breakFollowing() {
        parkCommand = null;
        clearParkAlignFeed();
        follower.stop();
    }
    public void setTeleOpDrive(DriveVector DriveVector, boolean fieldCentric, boolean holdIfNoInput) {
        if (follower.following()) return;
        if (follower.holding() && follower.holdEnd.get() && !follower.hasInput(DriveVector, Constants.Robot.Drive.INPUT_DEADBAND)) return;
        this.drivePowers = DriveVector;
        if (fieldCentric) {
            this.drivePowers.fieldCentric(getHeading(), allianceColor);
        }
        this.drivePowers.scale(Constants.Robot.Drive.SCALE);
        this.holdIfNoInput = holdIfNoInput;
        this.setTeleOpDrive = true;
    }

    /** Aim heading with the live heading trim applied. Identity at trim 0. */
    public double aimHeading() {
        return driverTrims.applyHeadingTrim(autoAimerCalculator.getTargetHeading());
    }

    /**
     * Heading predicted at ball exit (heading + omega * releaseDelay
     * with SOTM on, current heading with SOTM off). Feed gates compare
     * {@link #aimHeading()} — desired at exit — against this.
     */
    public double predictedHeadingAtRelease() {
        return autoAimerCalculator.predictedHeadingAtRelease(
                getHeading(), getSotmVelocity().omega);
    }

    public void setAutoAlign() {
        autoAlignRequested = true;
        if (alignOnlyWhileFollowing && !follower.following()) {
            // Park align+feed: never replace ParkingCommand's
            // staging/align/endpoint hold with an aim hold (that
            // aborts the park). Align resumes as a heading override
            // once the park path is being followed.
            return;
        }
        if (follower.following()) {
            // Shoot-on-the-move: keep following the path (calculatePath
            // still drives translation), but face the goal instead of the
            // path's heading interpolator. Must NOT set setTeleOpDrive --
            // that switches to manual() and cancels the follow (the old
            // Y-cancels-park bug).
            follower.headingOverride = aimHeading();
            return;
        }
        if (robotMode != RobotMode.TELEOP) {
            // Autonomous align (review finding 4, 2026-12-28): re-hold
            // (holdX, holdY, aimHeading) instead of switching the
            // follower to manual drive. The manual path below dropped
            // position hold for every shot and kept re-applying the
            // last turn power through spin-up and feed (drivePowers
            // persists), drifting the heading past the aim. Holding
            // keeps translation pinned at the settle/shoot pose (or
            // the actual pose if nothing was being held) while the
            // heading turns to the aim, and the hold persists through
            // the feed after the align gate passes. TeleOp keeps the
            // manual path: the driver owns translation there.
            double aim = aimHeading();
            double holdX;
            double holdY;
            if (follower.holding() && follower.holdPose != null) {
                holdX = follower.holdPose.x();
                holdY = follower.holdPose.y();
            } else {
                Pose current = getPose();
                holdX = current.x();
                holdY = current.y();
            }
            // hold() resets the follower algorithm, so only re-hold
            // when the target actually changed: not holding yet, a
            // different hold position, or the aim moved more than
            // ~0.1 deg (hive-state flip, displaced-pose bearing
            // shift). Re-holding every tick would reset the hold
            // controller every tick.
            boolean alreadyHoldingAim = follower.holding()
                    && follower.holdPose != null
                    && follower.holdPose.x() == holdX
                    && follower.holdPose.y() == holdY
                    && Math.abs(Math.atan2(
                            Math.sin(aim - follower.holdPose.heading()),
                            Math.cos(aim - follower.holdPose.heading()))) <= 0.002;
            if (!alreadyHoldingAim) {
                follower.hold(new Pose(holdX, holdY, aim));
            }
            // A queued manual command must not replace the hold in
            // update(), and no stale turn power may persist.
            setTeleOpDrive = false;
            drivePowers = new DriveVector();
            return;
        }
        if (autoAimerCalculator.useFollowerHold) {
            drivePowers.turn(follower.algorithm.calculateHold(
                    follower.drivetrain,
                    getPoseCompensatedForVelocity().withHeading(aimHeading()),
                    follower.localizer.state(),
                    true, // Use hold scaling
                    getDt() // in seconds
            ).turn()*Constants.Robot.Drive.AUTO_ALIGN_DAMPENING); // a dampening factor
        } else {
            drivePowers.turn(autoAimerCalculator.calculateTurningPower(
                    getHeading(), aimHeading(), getSotmVelocity().omega,
                    autoAimerCalculator.getDesiredHeadingRate()));
        }
        this.setTeleOpDrive = true;
    }

    public boolean reZeroCornerNextToLoadingZone() {
//        if (!Constants.UtilityPoses.isCornerLoadingAreaConfigured()) {
//            telemetry.addLine("Corner loading re-zero rejected: configure Constants.UtilityPoses.cornerLoadingArea.");
//            return false;
//        }
        follower.localizer.setPose(Constants.UtilityPoses.cornerLoadingArea);
        autoAimerCalculator.initializeCorrectedPose(Constants.UtilityPoses.cornerLoadingArea);
        driverTrims.resetHeadingTrim();
        telemetry.addData("Corner loading re-zero applied", Constants.UtilityPoses.cornerLoadingArea);
        return true;
    }

    public boolean reZeroGarden() {
//        if (!Constants.UtilityPoses.isCornerGardenAreaConfigured()) {
//            telemetry.addLine("Garden corner re-zero rejected: configure Constants.UtilityPoses.cornerGardenArea.");
//            return false;
//        }
        follower.localizer.setPose(Constants.UtilityPoses.cornerGardenArea);
        autoAimerCalculator.initializeCorrectedPose(Constants.UtilityPoses.cornerGardenArea);
        driverTrims.resetHeadingTrim();
        telemetry.addData("Garden corner re-zero applied", Constants.UtilityPoses.cornerGardenArea);
        return true;
    }

    /** The stored park target for this robot's alliance. */
    public Pose selectedParkPose() {
        return Constants.ParkPoses.poseFor(OpModeStorage.parkPosition.get(), allianceColor);
    }

    /**
     * True only at the selected park pose (within the arrival tolerances),
     * not merely overlapping the loading zone. Overlap begins when any
     * part of the body crosses the zone edge; treating that as arrival
     * held the robot wherever it first touched the zone instead of
     * driving it to the pose.
     */
    public boolean atSelectedParkPose() {
        Pose pose = getPose();
        Pose target = selectedParkPose();
        double headingError = Math.atan2(
                Math.sin(target.heading() - pose.heading()),
                Math.cos(target.heading() - pose.heading()));
        return pose.distance(target)
                <= Constants.Robot.Park.ARRIVAL_POSITION_TOLERANCE_IN
                && Math.abs(headingError) <= Math.toRadians(
                        Constants.Robot.Park.ARRIVAL_HEADING_TOLERANCE_DEG);
    }

    public boolean settledAtSelectedParkPose() {
        return ParkingCommand.settledAt(follower, selectedParkPose());
    }

    /**
     * Builds the park route from the current pose without taking
     * any control: true when {@link #moveToParkZone()} would find
     * a path (already at the pose counts). The auto checks this
     * BEFORE cancelling its plan, so a park that cannot route
     * from here does not stop a running plan and strand the robot
     * unparked (auto review e9d0485, finding 2); the plan keeps
     * running and the check retries on the park interval. The
     * route is rebuilt by moveToParkZone itself, so this is a
     * same-tick availability proof, not a cached path.
     */
    public boolean parkPathAvailable() {
        try {
            if (atSelectedParkPose()) return true;
            Pose start = getPose();
            Pose target = selectedParkPose();
            field.parkingStagingPose(start, target);
            field.generateParkingPath(start, target);
            return true;
        } catch (RuntimeException failure) {
            telemetry.addData("Park path unavailable", failure.getMessage());
            return false;
        }
    }

    /**
     * True when the leave fallback would start from here: not
     * already in the park zone and touching a wall. Same
     * pre-cancel check as {@link #parkPathAvailable()}: cancelling
     * the plan is justified when either route exists.
     */
    public boolean leavePathAvailable() {
        try {
            return !inParkZone()
                    && leaveZone.isTouchingWall(getPoseCompensatedForVelocity());
        } catch (IllegalArgumentException invalidPose) {
            telemetry.addData("Leave path unavailable", invalidPose.getMessage());
            return false;
        }
    }

    /**
     * Drives to the selected park pose, or holds that pose if already
     * there. Merely overlapping the loading zone is not arrival: the
     * robot keeps driving to the pose. Target is the stored park
     * position (ConfigOpMode), alliance-mirrored, reached by the A*
     * transit route, collision-checked for the whole body. A successful start
     * also includes near-target clearance/turn holds, not only FOLLOW mode.
     * Never throws for unavailable geometry:
     * any path-generation failure returns false, and every caller retries
     * on a 0.5 s interval. Failure before control starts leaves a running
     * path alone; failure after parking takes ownership stops that control
     * so a partial staging maneuver or path cannot keep running.
     */
    public boolean moveToParkZone() {
        boolean previousHoldEnd = follower.holdEnd.get();
        boolean previousBrakeAtEnd = org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.get();
        follower.holdEnd.set(true); // alliance partner does not push
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(false);
        try {
            Pose target = selectedParkPose();
            if (atSelectedParkPose()) {
                parkCommand = null;
                follower.hold(target);
                setTeleOpDrive = false;
                return true;
            }
            ParkingCommand command = new ParkingCommand(follower, field, target, clock,
                    reason -> telemetry.addData("Park path unavailable", reason));
            boolean running = command.execute();
            if (command.failed()) {
                follower.holdEnd.set(previousHoldEnd);
                org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(previousBrakeAtEnd);
                return false;
            }
            parkCommand = running ? command : null;
            // Prevent the queued manual command from replacing the path this loop.
            setTeleOpDrive = false;
            return !command.failed();
        } catch (RuntimeException failure) {
            // Path generation (or the overlap check) failed before any new
            // follow started: restore the shared follower flags and report
            // park as unavailable. Never throws.
            follower.holdEnd.set(previousHoldEnd);
            org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(previousBrakeAtEnd);
            telemetry.addData("Park path unavailable", failure.getMessage());
            return false;
        }
    }

    /**
     * Drives straight off the wall (leave) when the robot is not parked.
     * Never throws. Returns true only when a leave path was started;
     * false when the robot is already in the park zone (leave is moot),
     * already clear of the walls (no move needed), or the follow failed
     * to start. The path is a straight line to the nearest non-touching
     * pose with heading held, mirroring the LeaveTest OpMode.
     */
    public boolean moveToLeaveZone() {
        return moveToLeaveZone(false);
    }

    /**
     * Leave after a completed park. The park pose's body edge is 1.5 in
     * from the wall, inside the leave touch margin, so a parked robot
     * still counts as touching; this drives it to the nearest
     * non-touching pose (centre 13.5 in from the wall, red) even though
     * it is in the park zone. The body still overlaps the loading zone
     * by 7 in there, so PARK is preserved — but only if the robot stops
     * there: unlike the plain leave's float/coast, this holds the
     * endpoint, because coasting past it would carry the body out of
     * the zone and give PARK up. Same contract as
     * {@link #moveToLeaveZone()} otherwise.
     */
    public boolean moveToLeaveZoneAfterPark() {
        return moveToLeaveZone(true);
    }

    private boolean moveToLeaveZone(boolean allowInParkZone) {
        Pose correctedPose;
        try {
            correctedPose = getPoseCompensatedForVelocity();
            if ((!allowInParkZone && inParkZone())
                    || !leaveZone.isTouchingWall(correctedPose)) return false;
        } catch (IllegalArgumentException invalidPose) {
            telemetry.addData("Leave path unavailable", invalidPose.getMessage());
            return false;
        }
        // Plain leave floats: once the path ends the follower goes idle
        // and the chassis coasts clear of the wall; no precise pose is
        // needed. Leave-after-park instead holds the endpoint like the
        // park did, so the coast cannot carry the body out of the
        // loading zone and give PARK up. Set explicitly either way: a
        // park attempt may have left holdEnd true.
        boolean previousHoldEnd = follower.holdEnd.get();
        boolean previousBrakeAtEnd = org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.get();
        follower.holdEnd.set(allowInParkZone);
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(false);
        Pose target = leaveZone.leaveTarget(correctedPose);
        // A straight line out from the wall, heading held: the leave target
        // keeps the robot's heading, so linear interpolation holds it.
        Path path = Paths.line(correctedPose, target).linear(correctedPose, target);
        try {
            follower.follow(path);
        } catch (RuntimeException followFailure) {
            // A follow was attempted: stop so a half-started path cannot run.
            follower.stop();
            follower.holdEnd.set(previousHoldEnd);
            org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(previousBrakeAtEnd);
            telemetry.addData("Leave path unavailable", followFailure.getMessage());
            return false;
        }
        parkCommand = null;
        // Prevent the queued manual command from replacing the path this loop.
        setTeleOpDrive = false;
        return true;
    }

    /** True when the robot's footprint is clear of every wall. */
    public boolean isClearOfWalls() {
        return !leaveZone.isTouchingWall(getPoseCompensatedForVelocity());
    }

    public void cancelPark() {
        parkCommand = null;
        clearParkAlignFeed();
        follower.stop();
        follower.drivetrain.stop();
        follower.holdEnd.set(false);
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(true);
    }

    /**
     * Preserves a loaded post-switch batch through the park drive
     * (2027-01-01): the park clock fired after side-switch arrival
     * but before the feed, and cancelling the plan threw the batch
     * away. Instead the shot runs alongside the park path --
     * auto-align heading override while following (SOTM solve keeps
     * the wheel target honest for the moving pose), spin-up gate,
     * then feed on the move. Call after moveToParkZone()/
     * moveToLeaveZone() starts; update() executes it each tick
     * until the feed completes, is skipped (zero target), or the
     * park is cancelled/stopped. Idempotent while one is running.
     * Limitation: during ParkingCommand staging holds and after
     * the park endpoint hold takes over, align does not apply (the
     * park owns the heading there); the feed gate still applies.
     */
    public void beginParkAlignFeed() {
        if (parkAlignFeed != null) return;
        parkAlignFeed = ShooterCommands.shootAllPollen(this);
        alignOnlyWhileFollowing = true;
        telemetry.addData("Park align+feed", "post-switch shot preserved through park drive");
    }

    public boolean parkAlignFeedActive() {
        return parkAlignFeed != null;
    }

    private void clearParkAlignFeed() {
        if (parkAlignFeed != null) {
            parkAlignFeed.invalidate();
            parkAlignFeed = null;
        }
        alignOnlyWhileFollowing = false;
    }

    public boolean inParkZone() {
        return field.isRobotOverlappingLoadingZone(getPoseCompensatedForVelocity());
    }

    /**
     * True while the transfer is actually pushing balls into the shooter.
     * Automatic parking must not interrupt this; a hive-lineup wait or a
     * spin-up wait is not feeding and may be interrupted. The transfer
     * mode is the authoritative signal: ShotCommand sets SHOOT_ALL at
     * exactly the moment its lifecycle enters FEEDING, and the teleop
     * slow/panic/kick modes feed the same way.
     */
    public boolean isFeeding() {
        switch (transfer.mode()) {
            case SHOOT_ALL:
            case SLOW:
            case PANIC_SHOOT:
            case KICK_ONE:
                return true;
            default:
                return false;
        }
    }

    /**
     * Automatic parking applies in qualifications and playoffs alike:
     * start when the time remaining reaches the estimated time to drive
     * the actual park path (plus safety), not at a fixed number.
     *
     * <p>TEST never time-parks, explicitly: a dev harness
     * (PathPlannerTestSim) exists to observe legs past the 30 s match
     * clock, so no elapsed time may trigger park there. This was
     * previously only implicit in TEST's Integer.MAX_VALUE time limit
     * making opModeTimeRemaining() huge; pinning it here keeps the
     * guarantee if that limit ever changes, and makes "parked at
     * ~30 s in TEST" diagnosable as plan-finished parking instead
     * (2026-12-29). AUTONOMOUS and TELEOP are unchanged.
     */
    public boolean shouldPark() {
        if (robotMode == RobotMode.TEST) {
            return false;
        }
        double timeRemaining = opModeTimeRemaining();
        if (timeRemaining <= 0.0
                || timeRemaining > Constants.Robot.AutoPark.ESTIMATE_WINDOW_SEC) {
            return false;
        }
        return shouldAutomaticallyPark(timeRemaining, parkTimeEstimateSeconds());
    }

    static boolean shouldAutomaticallyPark(double timeRemaining, double parkTimeEstimateSec) {
        return timeRemaining > 0.0
                && Double.isFinite(parkTimeEstimateSec)
                && timeRemaining <= parkTimeEstimateSec;
    }

    /**
     * Estimated seconds to reach the selected park pose from the current
     * pose, safety margin included. Generates the same A* transit path
     * {@link #moveToParkZone()} would drive, so the estimate follows the
     * route around the hive instead of a straight-line guess. Cached and
     * refreshed at most twice per second; callers gate on the endgame
     * window so this never runs A* during normal play. Any failure
     * (no route, bad config values) falls back to the old fixed window.
     */
    public double parkTimeEstimateSeconds() {
        double timeRemaining = opModeTimeRemaining();
        if (timeRemaining <= 0.0
                || timeRemaining > Constants.Robot.AutoPark.ESTIMATE_WINDOW_SEC) {
            return cachedParkTimeEstimateSec;
        }
        double now = getOpModeTimeSeconds();
        if (now - lastParkEstimateComputeSec
                < Constants.Robot.AutoPark.ESTIMATE_REFRESH_SEC) {
            return cachedParkTimeEstimateSec;
        }
        lastParkEstimateComputeSec = now;
        cachedParkTimeEstimateSec = parkTimeEstimateSecondsFrom(getPose(), true);
        return cachedParkTimeEstimateSec;
    }

    /**
     * Park estimate from an arbitrary pose at rest (or with the current
     * speed along the path, for the live pose), safety included, with
     * no endgame-window or cache gating. For time budgeting at leg
     * boundaries and before a side switch, where the question is
     * whether a leg plus the park drive from its end pose fits; those
     * callers run a few times per auto, so the A* cost is fine there
     * even outside the estimate window. Same fallback as the cached
     * estimate on any failure.
     */
    public double parkTimeEstimateSecondsFrom(Pose start, boolean useCurrentSpeed) {
        try {
            Pose target = selectedParkPose();
            if (start.distance(target) <= Constants.Robot.Park.ARRIVAL_POSITION_TOLERANCE_IN
                    && Math.abs(Angle.normalizeSigned(target.heading() - start.heading()))
                    <= Math.toRadians(Constants.Robot.Park.ARRIVAL_HEADING_TOLERANCE_DEG)) {
                // Already on the selected pose; no travel needed. Merely
                // overlapping the zone still needs the drive to the pose,
                // so it goes through the path estimate below.
                return Constants.Robot.AutoPark.SAFETY_SEC;
            }
            Pose staging = field.parkingStagingPose(start, target);
            Path path = field.generateParkingPath(start, target);

            double maxPathSpeed = Math.max(0.0, Math.min(1.0,
                    org.firstinspires.ftc.teamcode.pedro.Constants.FORESIGHT_CONFIG
                            .maxPathSpeed.get()));
            double maxForwardVelocity = maxPathSpeed
                    * org.firstinspires.ftc.teamcode.pedro.Constants.FORESIGHT_CONFIG
                            .maxAchievableForwardVelocity.get();
            double maxStrafeVelocity = maxPathSpeed
                    * org.firstinspires.ftc.teamcode.pedro.Constants.FORESIGHT_CONFIG
                            .maxAchievableStrafeVelocity.get();
            double naturalForwardDeceleration =
                    org.firstinspires.ftc.teamcode.pedro.Constants.FORESIGHT_CONFIG
                            .naturalForwardDeceleration.get();
            double naturalStrafeDeceleration =
                    org.firstinspires.ftc.teamcode.pedro.Constants.FORESIGHT_CONFIG
                            .naturalStrafeDeceleration.get();
            // No configured angular limit exists. For a mecanum drive the
            // wheel-speed limit gives omega_max = v_forward / (lx + ly),
            // with lx/ly the half wheelbase/track. Using the body
            // half-extents (wheels are inset from the body corners)
            // underestimates omega, so the rotational time is conservative.
            double maxAngularVelocity = maxForwardVelocity
                    / ((field.botLength + field.botWidth) / 2.0);

            Vector2D initialTangent = path.curve.tangent(0.0);
            double currentSpeedAlongPath = !useCurrentSpeed
                    || initialTangent.magnitude() < 1e-9
                    ? 0.0
                    : Math.max(0.0, getVelocity().toVector2D()
                            .dot(initialTangent.normalized()));

            double estimate = estimateParkPath(path, maxForwardVelocity,
                    maxStrafeVelocity, naturalForwardDeceleration,
                    naturalStrafeDeceleration, maxAngularVelocity,
                    currentSpeedAlongPath).seconds;
            if (staging != null) {
                ParkTimeEstimate outbound = estimateParkPath(
                        Paths.line(start, staging).constant(start.heading()), maxForwardVelocity,
                        maxStrafeVelocity, naturalForwardDeceleration, naturalStrafeDeceleration,
                        maxAngularVelocity, currentSpeedAlongPath);
                ParkTimeEstimate inbound = estimateParkPath(
                        Paths.line(staging, target).constant(target.heading()), maxForwardVelocity,
                        maxStrafeVelocity, naturalForwardDeceleration, naturalStrafeDeceleration,
                        maxAngularVelocity, 0);
                estimate = outbound.translationalSeconds + inbound.translationalSeconds
                        + Math.abs(Angle.normalizeSigned(target.heading() - start.heading())) / maxAngularVelocity
                        + 2 * Constants.Robot.Park.SETTLE_DWELL_MS / 1000.0
                        + Constants.Robot.AutoPark.SAFETY_SEC;
            }
            return Double.isFinite(estimate) && estimate > 0.0
                    ? estimate
                    : Constants.Robot.AutoPark.FALLBACK_START_TIME_REMAINING_SEC;
        } catch (RuntimeException failure) {
            telemetry.addData("Park estimate unavailable", failure.getMessage());
            return Constants.Robot.AutoPark.FALLBACK_START_TIME_REMAINING_SEC;
        }
    }

    /** Breakdown of one park-path travel-time estimate, for tests/telemetry. */
    static final class ParkTimeEstimate {
        final double distanceInches;
        final double headingChangeRadians;
        final double translationalSeconds;
        final double rotationalSeconds;
        final double seconds;

        ParkTimeEstimate(double distanceInches, double headingChangeRadians,
                         double translationalSeconds, double rotationalSeconds) {
            this.distanceInches = distanceInches;
            this.headingChangeRadians = headingChangeRadians;
            this.translationalSeconds = translationalSeconds;
            this.rotationalSeconds = rotationalSeconds;
            this.seconds = Math.max(translationalSeconds, rotationalSeconds)
                    + Constants.Robot.AutoPark.SAFETY_SEC;
        }
    }

    /**
     * Travel time along {@code path} at the drivetrain's max achievable
     * velocities. The path is sampled by arc length: at each sample the
     * travel direction relative to the interpolated heading gives the
     * direction-dependent velocity limit (Pedro's mecanum envelope,
     * 1 / (|cos|/vForward + |sin|/vStrafe), the same formula
     * Mecanum.interpolateVelocity uses), and the heading samples sum to
     * the total heading change the interpolation demands. Translation
     * uses a trapezoidal profile (accelerate, cruise, decelerate to a
     * stop at the park pose) with Pedro's natural deceleration as the
     * acceleration magnitude — powered acceleration is stronger, so this
     * errs toward parking earlier. Rotation and translation happen
     * together, so the estimate takes the slower of the two, plus safety.
     */
    static ParkTimeEstimate estimateParkPath(Path path, double maxForwardVelocity,
                                             double maxStrafeVelocity,
                                             double naturalForwardDeceleration,
                                             double naturalStrafeDeceleration,
                                             double maxAngularVelocity,
                                             double currentSpeedAlongPath) {
        requirePositiveFinite(maxForwardVelocity, "maxForwardVelocity");
        requirePositiveFinite(maxStrafeVelocity, "maxStrafeVelocity");
        requirePositiveFinite(naturalForwardDeceleration, "naturalForwardDeceleration");
        requirePositiveFinite(naturalStrafeDeceleration, "naturalStrafeDeceleration");
        requirePositiveFinite(maxAngularVelocity, "maxAngularVelocity");

        double distance = path.curve.length();
        // 50 samples: heading/envelope vary smoothly along the polyline, so
        // this matches the old 200-sample estimate to well under the 0.7 s
        // safety margin at a quarter of the curve-parameter cost, paid
        // twice a second in the endgame estimate refresh.
        int samples = 50;

        double headingChange = 0.0;
        double previousHeading = path.heading(path.curve.parameter(0.0));
        for (int i = 1; i <= samples; i++) {
            double heading = path.heading(path.curve.parameter((double) i / samples));
            headingChange += Math.abs(Angle.normalizeSigned(heading - previousHeading));
            previousHeading = heading;
        }

        double translationalSeconds = 0.0;
        if (distance > 1e-9) {
            double segmentInches = distance / samples;
            double cruiseSecondsPerInch = 0.0;
            double accelSecondsPerInch = 0.0;
            for (int i = 0; i < samples; i++) {
                double t = path.curve.parameter((i + 0.5) / samples);
                double relativeAngle = path.curve.tangent(t).theta() - path.heading(t);
                cruiseSecondsPerInch += segmentInches / velocityEnvelope(
                        maxForwardVelocity, maxStrafeVelocity, relativeAngle);
                accelSecondsPerInch += segmentInches / velocityEnvelope(
                        naturalForwardDeceleration, naturalStrafeDeceleration, relativeAngle);
            }
            // Harmonic means over the route: the single velocity and
            // acceleration that reproduce the sampled totals.
            double effectiveMaxVelocity = distance / cruiseSecondsPerInch;
            double effectiveAcceleration = distance / accelSecondsPerInch;
            translationalSeconds = trapezoidalSeconds(distance, effectiveMaxVelocity,
                    effectiveAcceleration, currentSpeedAlongPath);
        }

        return new ParkTimeEstimate(distance, headingChange, translationalSeconds,
                headingChange / maxAngularVelocity);
    }

    /** Pedro's mecanum velocity envelope in a robot-frame direction. */
    private static double velocityEnvelope(double forwardLimit, double strafeLimit,
                                           double relativeAngle) {
        return 1.0 / (Math.abs(Math.cos(relativeAngle)) / forwardLimit
                + Math.abs(Math.sin(relativeAngle)) / strafeLimit);
    }

    /**
     * Time to cover {@code distance} starting at {@code initialSpeed},
     * accelerating at {@code acceleration} up to {@code maxVelocity} and
     * decelerating to a stop at the end. If the initial speed is too
     * high to stop within the distance, the robot brakes past the target
     * and drives back, and that return leg is included.
     */
    static double trapezoidalSeconds(double distance, double maxVelocity,
                                     double acceleration, double initialSpeed) {
        if (distance <= 0.0) return 0.0;
        double startSpeed = Math.max(0.0, Math.min(maxVelocity,
                Double.isFinite(initialSpeed) ? initialSpeed : 0.0));
        double brakingDistance = startSpeed * startSpeed / (2.0 * acceleration);
        if (brakingDistance > distance) {
            return startSpeed / acceleration
                    + trapezoidalSeconds(brakingDistance - distance,
                            maxVelocity, acceleration, 0.0);
        }
        double accelDistance = (maxVelocity * maxVelocity
                - startSpeed * startSpeed) / (2.0 * acceleration);
        double decelDistance = maxVelocity * maxVelocity / (2.0 * acceleration);
        if (accelDistance + decelDistance <= distance) {
            return (maxVelocity - startSpeed) / acceleration
                    + maxVelocity / acceleration
                    + (distance - accelDistance - decelDistance) / maxVelocity;
        }
        double peakSpeed = Math.sqrt(acceleration * distance
                + startSpeed * startSpeed / 2.0);
        return (peakSpeed - startSpeed) / acceleration + peakSpeed / acceleration;
    }

    private static void requirePositiveFinite(double value, String name) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(name + " must be positive and finite: " + value);
        }
    }

    /** Hive state from whichever hive pose the robot is closest to: the
     * untipped hive goal means the hive is UNTIPPED, the tipped hive goal
     * means TIPPED. The hive goals are the target points on the hive itself
     * (Field.HiveState.goalPose, alliance-correct), so this follows the face
     * the robot is actually nearest. This is the sole source of the hive
     * state — vision never writes it, and there is no manual flip to be
     * undone. Ties go to the untipped goal (UNTIPPED), matching the field's
     * initial state. */
    private void updateHiveStateFromClosestHivePose() {
        Pose pose = getPose();
        double untippedDistance = pose.distance(Field.HiveState.UNTIPPED.goalPose(allianceColor));
        double tippedDistance = pose.distance(Field.HiveState.TIPPED.goalPose(allianceColor));
        field.setHiveState(untippedDistance <= tippedDistance
                ? Field.HiveState.UNTIPPED
                : Field.HiveState.TIPPED);
    }

    /* INTAKE */
    public void intakeEject() {
        intake.forceEject();
        transfer.reverse();
    }
    /** End an eject: the intake goes to the given mode (taken from the
     * intake toggle button in teleop) instead of the mode saved when the
     * eject started, so toggling the intake off mid-eject actually stops
     * it instead of restoring full power. */
    public void restoreIntake(Intake.Mode mode) {
        intake.stopEjecting(mode);
        transfer.stop();
    }

    // smart intake control basically has intake on the whole time except while ejecting and battery voltage low
    public void setSmartIntakeControl(boolean set) {
        if (set) intake.setFullPower();
        smartIntakeControl = set;
    }

    public void smartIntakeUpdate() {
        if (!smartIntakeControl) return;
        if (!intake.isEjecting()) {
            if (!isBatteryLowPower) {
                if (intake.mode() != Intake.Mode.FULL_POWER) intake.setFullPower();
            } else {
                if (intake.mode() != Intake.Mode.LOW_POWER) intake.setLowPower();
            }
        }
    }

    /* TRANSFER */

    public void panic() {
        shooter.panic();
        transfer.panicShoot();
    }
    public void endPanicShoot() {
        shooter.panicking = false;
        shooter.setVelocity(0, 0);
        transfer.stop();
    }
    /** Reverse both outtake motors to clear a jammed ball; stop the transfer so nothing feeds into the jam. */
    public void reverseOuttake() {
        shooter.reverseOuttake();
        transfer.stop();
    }
    public void endReverseOuttake() {
        shooter.reversing = false;
        shooter.setVelocity(0, 0);
        transfer.stop();
    }

    /* SHOOTER */

    public void setSmartShooterControl(boolean set) {
        smartShooterControl = set;
    }

    public void smartShooterUpdate() {
        if (shooter.panicking || shooter.reversing) return;
        shooter.speedTrimPercent = driverTrims.speedTrimPercent();
        shooter.solveAndSetVelocity(
                getPose(),
                getSotmVelocity(),
                field.getHiveState(),
                // Release-delay horizon for pose-at-release, not loop dt.
                SotmTuning.RELEASE_DELAY_SEC.get(),
                // Heading solve from this tick's auto-aim stage: reuse
                // its ratio instead of solving a second time per loop.
                sotmSolutionThisTick
        );
    }

    /* LIGHTS */

    private void lightsControl() {
        if (opModeTimeRemaining() <= Constants.Robot.Lights.FLASH_RED_SECONDS_REMAINING) {lights.flashRed();}
        else if (opModeTimeRemaining() >= Constants.Robot.Lights.ONE_MINUTE_WINDOW_START_SEC && opModeTimeRemaining() <= Constants.Robot.Lights.ONE_MINUTE_WINDOW_END_SEC) {
            lights.oneMinThing();
        } else if (shooter.upToSpeed()) {
            lights.displayGreen();
        } else {
            lights.off();
        }
    }

    /* VISION
     * Vision runs every loop: the ArduCam reports AprilTags (inferred hive
     * state, whether an alliance tag is seen, tx lineup estimates) and the
     * Limelight on detector pipeline 0 reports ball/pollen detections.
     * Vision never moves the robot's pose: there is no vision
     * relocalization, automatic or manual. The pose comes only from the
     * Pinpoint localizer (plus the driver's manual corner re-zeros, which
     * set fixed poses, not vision estimates). The hive state likewise comes
     * from the robot's pose (updateHiveStateFromClosestHivePose), not from
     * vision — applyInferredHiveState is the only vision write to it, in
     * the hive-lineup command. */
}
