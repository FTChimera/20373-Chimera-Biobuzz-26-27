package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.config.vars.Var;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.CompTeleNames;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmTuning;
import org.firstinspires.ftc.teamcode.util.dashboard.DashboardVars;
import com.rmsftc.utils.DriveVector;

/**
 * Competition TeleOp. One loop, top to bottom: sample the controls once,
 * then intake, parking, drive, and outtake in that order. Parking is plain
 * state on this class, not a scheduled command: the robot drives the park
 * path through the follower, and this loop retries it every half second
 * until it starts and watches for it to finish.
 *
 * <p>Controls are sampled once per active loop, before arbitration and
 * robot updates; held overrides never depend on trigger edges.
 *
 * <p>The outtake arbitration lives inline in {@link #outtakeLoop()}: shooter
 * priority is REVERSE &gt; PANIC &gt; SMART &gt; OFF, feed follows the shooter
 * mode with eject, auto-fire, slow, and the latched manual fast burst.
 */
@TeleOp(name = CompTeleNames.TWO_DRIVERS, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
public class MainTeleOp extends ArchitecturalOpMode {
    public static final String NAME = CompTeleNames.ONE_DRIVER;
    public static final Var<Double> AUTO_FIRE_HEADING_TOLERANCE_DEGREES =
            DashboardVars.doubleVar("TeleOp auto-fire heading tolerance (deg)", Constants.TeleOp.AutoFire.HEADING_TOLERANCE_DEG_DEFAULT, Constants.TeleOp.AutoFire.MIN, Constants.TeleOp.AutoFire.MAX);

    private enum ShooterMode { OFF, SMART, PANIC, REVERSE }
    private enum FeedMode { STOP, FAST, SLOW, PANIC, EJECT }

    private Controls controls;
    private Robot robot;
    private ShooterMode shooterMode = ShooterMode.OFF;
    private FeedMode feedMode = FeedMode.STOP;
    private boolean manualFastStarted;
    private boolean parkingInitiated;
    private boolean parkingRequested;
    // Driver-commanded park ignores the feeding guard; automatic park waits.
    private boolean parkingRequestedManually;
    private boolean automaticParkingCancelled;
    private double lastParkAttemptTimeSec = Double.NEGATIVE_INFINITY;
    private double loopMaxMs;
    private double shownLoopMaxMs;
    private double loopMaxWindowStartSec;
    private boolean started;
    private boolean cleanedUp;

    protected boolean oneController = false;

    @Override
    protected void onInit() {
        // Stored config applies as-is (or Storage defaults when nothing was
        // ever saved — that is the "TeleOp first" case). Nothing here resets
        // it: resetToDefault() persists, so calling it on init silently
        // clobbered a saved RED alliance to BLUE. The explicit reset lives
        // in ConfigOpMode.
        robot = createRobot();
        robot.debug = true;
        robot.setManualBrake(false);
        robot.setSmartIntakeControl(true);
        robot.setSmartShooterControl(false);
        DashboardVars.upload(AUTO_FIRE_HEADING_TOLERANCE_DEGREES);
        controls = new Controls(gamepad1, gamepad2, oneController,
                gamepad1Triggers(), oneController ? gamepad1Triggers() : gamepad2Triggers());
    }

    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.TELEOP, OpModeStorage.pose.get());
    }

    @Override
    protected void onLoop() {
        if (cleanedUp) { if (controls != null) controls.clearEdges(); return; }
        // Start FIRST: robot.start() stamps the match timer, and the
        // loops below (parking estimate, lights) read elapsed/remaining
        // time from it, so it must run before any of them on tick 1.
        // TeleOp has no timer self-stop: the driver/FMS ends the OpMode,
        // and cleanup runs from onStop(). A remaining-time check here
        // stopped the OpMode mid-park-leg when the 2-minute timer ran
        // out during the endgame park.
        if (!started) {
            // TeleOp starts: phase TELEOP. No pose reset — teleop resumes
            // from the pose the auto left (setEndVals in the auto's onStop).
            OpModeStorage.beginTeleOp();
            robot.start();
            started = true;
        }
        // Controls state was recorded by trigger bindings during the
        // manager tick before onLoop; edges clear at the end below.
        trimLoop();
        intakeLoop();
        parkingLoop();
        driveLoop();
        outtakeLoop();
        robot.telemetry.addData("Trim", robot.driverTrims.telemetryString());
        robot.telemetry.addData("Parking", "requested=%s started=%s auto cancelled=%s",
                parkingRequested, parkingInitiated, automaticParkingCancelled);
        loopTimeTelemetry();
        robot.update();
        robot.telemetry.update();
        controls.clearEdges();
    }

    // Previous loop's period plus the worst one in the last full second:
    // the DS refreshes every 250 ms, so single spikes need the max to show.
    private void loopTimeTelemetry() {
        double loopMs = robot.getDt() * 1000.0;
        double now = robot.getOpModeTimeSeconds();
        if (now - loopMaxWindowStartSec >= 1.0) {
            shownLoopMaxMs = loopMaxMs;
            loopMaxMs = 0;
            loopMaxWindowStartSec = now;
        }
        loopMaxMs = Math.max(loopMaxMs, loopMs);
        robot.telemetry.addData("Loop dt", "%.0f ms, max %.0f ms (last 1 s)", loopMs, shownLoopMaxMs);
    }

    // Live driver trims, one step per press (edge-triggered): gamepad2
    // dpad up/down = shooter speed, bumpers = aim heading, right stick
    // button resets both. Bindings/conflicts documented in Controls.kt.
    private void trimLoop() {
        if (controls.speedTrimUp().risingEdge()) robot.driverTrims.stepSpeedTrim(1);
        if (controls.speedTrimDown().risingEdge()) robot.driverTrims.stepSpeedTrim(-1);
        if (controls.headingTrimLeft().risingEdge()) robot.driverTrims.stepHeadingTrim(1); // aim left = CCW = +heading
        if (controls.headingTrimRight().risingEdge()) robot.driverTrims.stepHeadingTrim(-1);
        if (controls.trimReset().risingEdge()) robot.driverTrims.reset();
    }

    private void intakeLoop() {
        if (controls.intakeControl().risingEdge()) {
            robot.setSmartIntakeControl(true);
            robot.lights.onIntakeOn();
        } else if (controls.intakeControl().fallingEdge()) {
            robot.setSmartIntakeControl(false);
            robot.intake.stop();
            robot.lights.onIntakeOff();
        }
        if (controls.deployer().risingEdge() || controls.deployer().fallingEdge()) {
            boolean deployed = controls.deployer().isPressed();
            robot.intake.setDeployed(deployed);
            robot.lights.onDeployerToggle(deployed);
        }
        if (controls.intakeEject().risingEdge()) {
            robot.intakeEject();
            robot.lights.onEjectStart();
        } else if (controls.intakeEject().fallingEdge()) {
            robot.restoreIntake(controls.intakeControl().isPressed()
                    ? Intake.Mode.FULL_POWER : Intake.Mode.IDLE);
        }
        if (controls.reZeroGarden().isPressed()) {
            if (controls.reZeroGarden().risingEdge()) robot.lights.onReZero();
            robot.reZeroGarden();
        }
        if (controls.reZeroLoading().isPressed()) {
            if (controls.reZeroLoading().risingEdge()) robot.lights.onReZero();
            robot.reZeroCornerNextToLoadingZone();
        }
    }

    private void parkingLoop() {
        // DOWN wins simultaneous UP/DOWN and suppresses automatic retries.
        if (controls.stopPark().isPressed()) {
            if (controls.stopPark().risingEdge()) cancelParking();
            return;
        }
        if (controls.moveToParkZone().risingEdge()) {
            parkingRequested = true;
            parkingRequestedManually = true;
            parkingInitiated = false;
            automaticParkingCancelled = false;
        } else if (!automaticParkingCancelled && !parkingInitiated && robot.shouldPark()) {
            parkingRequested = true;
        }
        if (parkingInitiated && !robot.follower.following()
                && robot.settledAtSelectedParkPose()) {
            // Journey finished on the selected pose: stay holding the
            // endpoint, and don't re-request until the driver asks again.
            // Merely overlapping the zone is not arrival, and a follower
            // still holding the endpoint is still correcting toward it,
            // so neither clears the request here.
            parkingRequested = false;
            parkingRequestedManually = false;
        } else if (parkingInitiated && robot.follower.idle()
                && !robot.atSelectedParkPose()) {
            // The follow ended short of the pose and nothing is holding
            // it: re-request so the retry below drives the rest of the way.
            parkingInitiated = false;
            parkingRequested = true;
        }
        // Automatic parking never interrupts a feed in progress; a
        // driver-commanded park still starts immediately.
        if (parkingRequested && !parkingInitiated
                && (parkingRequestedManually || !robot.isFeeding())) {
            double now = robot.getOpModeTimeSeconds();
            if (now - lastParkAttemptTimeSec >= Constants.Robot.Park.RETRY_INTERVAL_SEC) {
                lastParkAttemptTimeSec = now;
                parkingInitiated = robot.moveToParkZone();
                if (parkingInitiated) robot.lights.onParkStart();
            }
        }
    }

    private void cancelParking() {
        robot.cancelPark();
        parkingRequested = false;
        parkingRequestedManually = false;
        parkingInitiated = false;
        automaticParkingCancelled = true;
    }

    private void driveLoop() {
        DriveVector drive = new DriveVector(-controls.primary().left_stick_y,
                -controls.primary().left_stick_x, -controls.primary().right_stick_x);
        boolean aligning = controls.autoAlignAndStartShoot().isPressed();
        // Shoot-on-the-move speed cap: while auto-align/auto-fire is
        // held, translation+turn scale down so the shot stays inside
        // what compensation and the feed gates can handle. Tunable;
        // 1.0 disables.
        if (aligning) drive.scale(SotmTuning.DRIVE_SPEED_CAP_WHILE_ALIGNING.get());
        // Robot ignores drive during FOLLOW, but currently accepts it in HOLD.
        // Preserve the actual endpoint, not a new hold at the drifting pose.
        boolean parkHold = parkingInitiated && robot.follower.holding();
        boolean neutral = !robot.follower.hasInput(drive, Constants.Robot.Drive.INPUT_DEADBAND);
        if (!parkHold || !neutral || aligning) {
            if (parkHold && (!neutral || aligning)) cancelParking();
            robot.setTeleOpDrive(drive, true, false);
        }
        if (aligning) robot.setAutoAlign();
    }

    private void outtakeLoop() {
        ShooterMode previous = shooterMode;
        boolean reverse = controls.reverseOuttake().isPressed();
        boolean panic = controls.panicShoot().isPressed();
        boolean shooterEnabled = controls.keepShooterOn().isPressed()
                || controls.autoAlignAndStartShoot().isPressed();
        boolean fast = controls.runTransferFast().isPressed();
        boolean slow = controls.runTransferSlow().isPressed();
        boolean autoFire = controls.autoAlignAndStartShoot().isPressed();
        boolean eject = controls.intakeEject().isPressed();
        boolean upToSpeed = robot.shooter.upToSpeed();
        // Aim heading is desired at ball exit; compare against the
        // heading predicted at exit (omega * releaseDelay lead), not
        // the heading now. SOTM off: predicted == current.
        boolean headingReady = headingReady(robot.aimHeading(),
                robot.predictedHeadingAtRelease(), AUTO_FIRE_HEADING_TOLERANCE_DEGREES.get());
        // Heading-rate gate: feeding while still swinging through the
        // target heading throws the shot sideways even if the heading
        // error is momentarily inside tolerance. Filtered omega, deg/s.
        boolean headingRateReady = Math.abs(Math.toDegrees(robot.getSotmVelocity().omega))
                <= SotmTuning.HEADING_RATE_GATE_DEG_PER_SEC.get();

        shooterMode = reverse ? ShooterMode.REVERSE
                : panic ? ShooterMode.PANIC
                : shooterEnabled ? ShooterMode.SMART : ShooterMode.OFF;
        // RT is a manual burst: speed-gated on entry, not interrupted by each
        // ball's speed dip. Explicit shutdown or an override ends that burst.
        if (!fast || shooterMode != ShooterMode.SMART || eject
                || previous != ShooterMode.SMART || !robot.shooter.hasNonzeroVelocityTarget()) {
            manualFastStarted = false;
        }
        if (fast && shooterMode == ShooterMode.SMART && !eject
                && previous == ShooterMode.SMART && upToSpeed) {
            manualFastStarted = true;
        }

        if (shooterMode == ShooterMode.REVERSE) feedMode = FeedMode.STOP;
        else if (shooterMode == ShooterMode.PANIC) feedMode = FeedMode.PANIC;
        else if (eject) feedMode = FeedMode.EJECT;
        else if (shooterMode == ShooterMode.SMART && previous == ShooterMode.SMART
                && autoFire && upToSpeed && headingReady && headingRateReady) feedMode = FeedMode.FAST;
        else if (slow) feedMode = FeedMode.SLOW;
        else if (manualFastStarted) feedMode = FeedMode.FAST;
        else feedMode = FeedMode.STOP;

        if (previous != shooterMode) {
            // End old overrides before applying the winner; their end methods
            // stop both shooter and transfer and must never run after it.
            if (previous == ShooterMode.REVERSE) robot.endReverseOuttake();
            if (previous == ShooterMode.PANIC) robot.endPanicShoot();
        }
        robot.setSmartShooterControl(shooterMode == ShooterMode.SMART);
        switch (shooterMode) {
            case REVERSE:
                robot.reverseOuttake();
                if (previous != shooterMode) robot.lights.onReverseOuttakeStart();
                break;
            case PANIC:
                robot.panic();
                if (previous != shooterMode) robot.lights.onPanicStart();
                break;
            case OFF:
                robot.shooter.setVelocity(0, 0);
                break;
            case SMART:
                if (previous != shooterMode) robot.lights.onShootStart();
                break;
        }
        switch (feedMode) {
            case FAST: robot.transfer.shootAll(); break;
            case SLOW: robot.transfer.slow(); break;
            case PANIC: robot.transfer.panicShoot(); break;
            case EJECT: robot.transfer.reverse(); break;
            case STOP: robot.transfer.stop(); break;
        }
    }

    /** Wrap-safe heading check for auto-fire: true when the heading error is within tolerance. */
    public static boolean headingReady(double target, double heading, double toleranceDegrees) {
        if (!Double.isFinite(toleranceDegrees) || toleranceDegrees < 0
                || toleranceDegrees > 180) {
            throw new IllegalArgumentException("Heading tolerance must be between 0 and 180 degrees.");
        }
        if (!Double.isFinite(target) || !Double.isFinite(heading)) return false;
        double error = Math.atan2(Math.sin(target - heading), Math.cos(target - heading));
        return Math.abs(error) <= Math.toRadians(toleranceDegrees);
    }

    private void cleanup() {
        if (cleanedUp) { if (controls != null) controls.clearEdges(); return; }
        cleanedUp = true;
        try {
            if (robot != null) {
                robot.setSmartIntakeControl(false);
                robot.setSmartShooterControl(false);
                robot.setTeleOpDrive = false;
                try {
                    cancelParking();
                } finally {
                    robot.stopEverything();
                }
            }
        } finally {
            recordStopInStorage();
        }
    }

    /**
     * Match over (TeleOp ran to its end): phase back to OFF, pose +
     * alliance back to normal (match mode untouched); the end pose is not
     * saved, the next match starts from its start pose. Any other stop is
     * not the end of the match: before START (wrong TeleOp INIT'd, re-INIT)
     * storage is untouched, and mid-match (crash, disconnect, restart) the
     * alliance is kept and the pose saved. Resetting to RED there reversed
     * field-centric drive for BLUE and aimed/parked on the wrong side after
     * the re-INIT.
     */
    private void recordStopInStorage() {
        if (!started) return;
        if (robot.opModeTimeRemaining() > Constants.TeleOp.END_MATCH_WINDOW_SEC) {
            OpModeStorage.setEndVals(robot.getPose());
        } else {
            OpModeStorage.endMatch();
        }
    }

    @Override
    public void onStop() {
        try {
            cleanup();
        } finally {
            super.onStop();
        }
    }

    @TeleOp(name = CompTeleNames.ONE_DRIVER, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
    public static class MainTeleOneController extends MainTeleOp {
        public MainTeleOneController() {
            this.oneController = true;
        }
    }
}
