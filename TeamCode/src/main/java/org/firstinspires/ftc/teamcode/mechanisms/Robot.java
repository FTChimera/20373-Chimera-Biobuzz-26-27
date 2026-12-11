package org.firstinspires.ftc.teamcode.mechanisms;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import com.rmsftc.utils.DriveVector;
import org.firstinspires.ftc.teamcode.util.SimEnvironment;
import org.firstinspires.ftc.teamcode.util.dashboard.DashboardVars;
import org.firstinspires.ftc.teamcode.util.poses.PoseFactory;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.teamcode.util.game.LeaveZone;
import com.rmsftc.utils.math.Pose;
import org.firstinspires.ftc.teamcode.util.shotcalc.AutoAimerCalculator;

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
    /** Live driver trims; fresh (zero) per Robot, so per OpMode. Only
     * MainTeleOp steps them — autos always run at trim 0. */
    public final DriverTrims driverTrims = new DriverTrims();
    public Field field;
    private final LeaveZone leaveZone = new LeaveZone();
    public HardwareMap.DeviceMapping<VoltageSensor> voltageSensors;
    public MultipleTelemetry telemetry;
    public List<LynxModule> allHubs;
    public AllianceColor allianceColor;
    public MatchMode matchMode = MatchMode.QUALIFICATIONS;

    public DriveVector drivePowers;
    public boolean holdIfNoInput;
    public boolean setTeleOpDrive;
    private boolean autoAlignRequested = false;

    /** FTCUtils clock: Helper tracks per-loop dt; startNanos anchors
     * op-mode elapsed time. Both (re)started in {@link #start()}. */
    public final Clock clock;
    private Clock.Helper clockHelper;
    private long startNanos;
    // 0, not 1: a first-loop dt of 1 s would corrupt the first
    // setAutoAlign hold (calculateHold) and any first-tick control math.
    double dt = 0;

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
        lights.start();
        vision.start();
        running = true;
    }

    public void update() {
        if (!running) {
            throw new IllegalStateException("Robot must be started before update()");
        }
        clockHelper.update();
        dt = clockHelper.dtSeconds();
        getBatteryVoltage();
        if (setTeleOpDrive) {
            if (holdIfNoInput) {
                follower.driveOrHold(drivePowers);
            } else {
                follower.manual(drivePowers);
            }
            setTeleOpDrive = false;
        }

        vision.update();
        updateHiveStateFromClosestHivePose();

        autoAimerCalculator.setHiveState(field.getHiveState());
        autoAimerCalculator.updatePedro(getPose(), getVelocity(), dt, Shooter.useSotm.get());

        // Y released (setAutoAlign not called this loop): drop the
        // shoot-on-the-move heading override before the follower runs.
        if (!autoAlignRequested) follower.headingOverride = null;
        follower.update(dt);
        autoAlignRequested = false;
        if (smartIntakeControl) smartIntakeUpdate();
        if (smartShooterControl) smartShooterUpdate();
        intake.update(/*follower.twist()*/);
        transfer.update();
        shooter.update();
        lightsControl();
        lights.update();
        if (debug) debug();
    }


    public void debug() {
        telemetry.addData("=== UTILS DEBUG ===", "\n Current Battery Voltage: "+ getBatteryVoltage()+"\n Dt: "+dt*1000+"\n OpMode time (sec): "+ getOpModeTimeSeconds()+ "\n Time Remaining (sec): " + opModeTimeRemaining() + "\n Robot Mode: " +robotMode + "\n Alliance Color: " + allianceColor + "\n TeleOp brake: "+org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_MANUAL_BRAKE_MODE.get());telemetry.addData("\n === DRIVE POWERS ===", drivePowers.toString());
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
        //allHubs.forEach(LynxModule::close);
        intake.stopImmediately();
        transfer.stopImmediately();
        shooter.stopImmediately();
        lights.stop();
        vision.stop();
    }

    public void stopEverything() {
        running = false;
        smartIntakeControl = false;
        smartShooterControl = false;
        setTeleOpDrive = false;
        stopAllSubsystems();
        follower.stop();
        follower.drivetrain.drive(DriveVector.ZERO, false); // this coasts
    }

    /* UTILS/MATH/GEOM */

    double lastVolt = Double.NaN;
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
        return result;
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

    public void breakFollowing() {follower.stop();}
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

    public void setAutoAlign() {
        autoAlignRequested = true;
        if (follower.following()) {
            // Shoot-on-the-move: keep following the path (calculatePath
            // still drives translation), but face the goal instead of the
            // path's heading interpolator. Must NOT set setTeleOpDrive --
            // that switches to manual() and cancels the follow (the old
            // Y-cancels-park bug).
            follower.headingOverride = aimHeading();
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
            drivePowers.turn(autoAimerCalculator.calculateTurningPower(getHeading(), aimHeading()));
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

    /**
     * Drives to the loading zone (park), or holds if already overlapping it.
     * Target is the stored park position (ConfigOpMode), alliance-mirrored,
     * reached by the A* transit route, collision-checked for the whole body.
     * Never throws: any path-generation failure returns false, and every
     * caller retries on a 0.5 s interval. A failure before a new follow
     * starts (overlap check, path generation, no route) leaves a running
     * path alone; only a failure from {@code follower.follow()} itself
     * stops the follower, so a half-started path cannot run.
     */
    public boolean moveToParkZone() {
        boolean previousHoldEnd = follower.holdEnd.get();
        boolean previousBrakeAtEnd = org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.get();
        follower.holdEnd.set(true); // alliance partner does not push
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(false);
        try {
            Pose correctedPose = getPoseCompensatedForVelocity();
            if (field.isRobotOverlappingLoadingZone(correctedPose)) {
                follower.hold(getPose());
                setTeleOpDrive = false;
                return true;
            }
            // Generate the path before starting any follow: a failure here
            // means no new path was started.
            Path path = field.generateTransitPath(correctedPose,
                    Constants.ParkPoses.poseFor(OpModeStorage.parkPosition.get(), allianceColor));
            try {
                follower.follow(path);
            } catch (RuntimeException followFailure) {
                // A follow was attempted: stop so a half-started path cannot run.
                follower.stop();
                throw followFailure;
            }
            // Prevent the queued manual command from replacing the path this loop.
            setTeleOpDrive = false;
            return true;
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
        Pose correctedPose = getPoseCompensatedForVelocity();
        if (inParkZone()) {
            return false;
        }
        if (!leaveZone.isTouchingWall(correctedPose)) {
            return false;
        }
        // Float mode, not the park's endpoint hold: once the leave path
        // ends the follower goes idle and the chassis coasts to a stop
        // instead of holding the target. The leave only needs the robot
        // clear of the wall, not parked on a precise pose (park keeps
        // the hold). Set explicitly: a park attempt may have left holdEnd
        // true.
        boolean previousHoldEnd = follower.holdEnd.get();
        boolean previousBrakeAtEnd = org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.get();
        follower.holdEnd.set(false);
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
        // Prevent the queued manual command from replacing the path this loop.
        setTeleOpDrive = false;
        return true;
    }

    /** True when the robot's footprint is clear of every wall. */
    public boolean isClearOfWalls() {
        return !leaveZone.isTouchingWall(getPoseCompensatedForVelocity());
    }

    public void cancelPark() {
        follower.stop();
        follower.drivetrain.stop();
        follower.holdEnd.set(false);
        org.firstinspires.ftc.teamcode.pedro.Constants.FOLLOWER_BRAKE_AT_END.set(true);
    }

    public boolean inParkZone() {
        return field.isRobotOverlappingLoadingZone(getPoseCompensatedForVelocity());
    }

    public boolean shouldPark() {
        return shouldAutomaticallyPark(matchMode, opModeTimeRemaining());
    }

    static boolean shouldAutomaticallyPark(MatchMode matchMode, double timeRemaining) {
        return matchMode == MatchMode.QUALIFICATIONS
                && timeRemaining > 0.0
                && timeRemaining <= Constants.Robot.AutoPark.START_TIME_REMAINING_SEC;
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
                getVelocity(),
                field.getHiveState(),
                getDt()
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
     * Limelight on detector pipeline 1 reports ball/pollen detections.
     * Vision never moves the robot's pose: there is no vision
     * relocalization, automatic or manual. The pose comes only from the
     * Pinpoint localizer (plus the driver's manual corner re-zeros, which
     * set fixed poses, not vision estimates). The hive state likewise comes
     * from the robot's pose (updateHiveStateFromClosestHivePose), not from
     * vision — applyInferredHiveState is the only vision write to it, in
     * the hive-lineup command. */
}
