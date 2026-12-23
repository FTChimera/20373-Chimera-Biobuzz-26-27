package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd2.command.CommandBase;
import com.rmsftc.cmd2.frp.Stream;
import com.rmsftc.cmd2.frp.Streams;
import com.rmsftc.cmd2.requirements.Subsystem;
import com.rmsftc.cmd2.requirements.Token;
import com.rmsftc.cmd2.scheduler.StreamScheduler;
import com.rmsftc.ftc.ArchitectureConverter;
import com.rmsftc.ftc.GamepadStreamTriggers;
import com.rmsftc.utils.DriveVector;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmTuning;

import java.util.function.BooleanSupplier;

/**
 * Cmd2 (stream) TeleOp bindings, alongside the cmd1
 * {@link TeleOpCommands} for comparison. Same bindings and behavior;
 * the difference is the conflict model: subsystems own default
 * commands (drive, intake, outtake arbitration, deployer idle, park
 * watch), so scheduling park or eject interrupts the default and the
 * scheduler resumes it automatically when the interrupting command
 * ends — no ensureDriveScheduled reschedule step.
 *
 * <p>Park is the architecture-converter bridge: the teleop park logic
 * stays a cmd1 {@link Command} and
 * {@link ArchitectureConverter#toStream} converts it to a cmd2 stream
 * requiring the drive subsystem. The planners ParkingCommand under
 * Robot.moveToParkZone() is still hand-executed by Robot.update(),
 * exactly as in MainTeleOp and CommandTeleOp.
 *
 * <p>Two bindings edge-detect inside their default command instead of
 * using a trigger: intake toggle (X) and shooter keep-on (A). The
 * cmd2 scheduler executes running commands in entry order after
 * polling triggers, so a trigger-scheduled runOnce toggle lands after
 * the default command in the press tick (verified by probe) — the
 * same one-tick latency the cmd1 version has. Edge-detecting in the
 * default makes both toggles same-tick. Eject also edge-detects X so
 * toggling mid-eject flips the desired state without scheduling
 * intake over the eject.
 */
public final class StreamTeleOpCommands {

    /** A subsystem token with a default command. */
    static final class TeleOpSubsystem extends Subsystem {
        TeleOpSubsystem(String name) { super(name); }
    }

    private final Robot robot;
    private final Gamepad primaryPad;
    private final Gamepad secondaryPad;
    private final StreamScheduler scheduler;
    private final BooleanSupplier stopParkHeld;
    private final BooleanSupplier alignLevel;
    private final BooleanSupplier panicLevel;
    private final BooleanSupplier reverseLevel;
    private final BooleanSupplier fastLevel;
    private final BooleanSupplier slowLevel;
    private final BooleanSupplier ejectLevel;
    final TeleOpCommands.State state = new TeleOpCommands.State();

    final TeleOpSubsystem driveSubsystem = new TeleOpSubsystem("drive");
    final TeleOpSubsystem intakeSubsystem = new TeleOpSubsystem("intake");
    final TeleOpSubsystem outtakeSubsystem = new TeleOpSubsystem("outtake");
    final TeleOpSubsystem deployerSubsystem = new TeleOpSubsystem("deployer");
    final TeleOpSubsystem parkWatchSubsystem = new TeleOpSubsystem("parkWatch");

    private final Stream<Boolean> parkStream;
    private boolean previousIntakeToggle;
    private boolean previousShooterToggle;

    private StreamTeleOpCommands(Robot robot, Gamepad primaryPad, Gamepad secondaryPad,
                                 StreamScheduler scheduler) {
        this.robot = robot;
        this.primaryPad = primaryPad;
        this.secondaryPad = secondaryPad;
        this.scheduler = scheduler;
        this.stopParkHeld = () -> primaryPad.dpad_down;
        this.alignLevel = () -> secondaryPad.y;
        this.panicLevel = () -> secondaryPad.b;
        this.reverseLevel = () -> secondaryPad.left_stick_button;
        this.fastLevel = () -> secondaryPad.right_trigger
                > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
        this.slowLevel = () -> secondaryPad.left_trigger
                > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
        this.ejectLevel = () -> secondaryPad.back;
        // Converter bridge: cmd1 park command -> cmd2 stream requiring
        // the drive subsystem, so it interrupts the drive default.
        this.parkStream = ArchitectureConverter.toStream(new ParkCommand(), driveSubsystem);

        driveSubsystem.setDefaultCommand(
                Streams.run(this::driveLoop, driveSubsystem).withName("StreamDrive"));
        intakeSubsystem.setDefaultCommand(
                Streams.run(this::intakeLoop, intakeSubsystem).withName("StreamIntake"));
        outtakeSubsystem.setDefaultCommand(
                Streams.run(this::outtakeLoop, outtakeSubsystem).withName("StreamOuttake"));
        deployerSubsystem.setDefaultCommand(
                Streams.idle(deployerSubsystem).withName("StreamDeployerIdle"));
        parkWatchSubsystem.setDefaultCommand(
                Streams.run(this::parkWatchLoop, parkWatchSubsystem).withName("StreamParkWatch"));
        scheduler.registerSubsystem(driveSubsystem);
        scheduler.registerSubsystem(intakeSubsystem);
        scheduler.registerSubsystem(outtakeSubsystem);
        scheduler.registerSubsystem(deployerSubsystem);
        scheduler.registerSubsystem(parkWatchSubsystem);
    }

    /**
     * Creates the subsystems/defaults and installs every binding.
     * The caller must install {@code scheduler} as the cmd2 singleton
     * before creating the gamepad stream triggers: cmd2 triggers
     * auto-register with Scheduler.getInstance() at construction.
     */
    public static StreamTeleOpCommands install(Robot robot, Gamepad primaryPad,
                                               Gamepad secondaryPad,
                                               GamepadStreamTriggers primary,
                                               GamepadStreamTriggers secondary,
                                               boolean oneController, StreamScheduler scheduler) {
        StreamTeleOpCommands commands =
                new StreamTeleOpCommands(robot, primaryPad, secondaryPad, scheduler);
        commands.bind(primary, secondary, oneController);
        return commands;
    }

    private void bind(GamepadStreamTriggers primary, GamepadStreamTriggers secondary,
                      boolean oneController) {
        // Eject interrupts the intake default; release restores it.
        secondary.getBack().whileTrueFresh(EjectCommand::new);
        // Deployer toggle interrupts the deployer idle default.
        secondary.getStart().toggleOnTrueFresh(() -> Streams.startEnd(
                () -> { robot.intake.setDeployed(true); robot.lights.onDeployerToggle(true); },
                () -> { robot.intake.setDeployed(false); robot.lights.onDeployerToggle(false); },
                deployerSubsystem));
        secondary.getY().whileTrueFresh(() -> flagCommand(
                () -> state.alignHeld = true, () -> state.alignHeld = false, "align"));
        secondary.getB().whileTrueFresh(() -> flagCommand(
                () -> state.panicHeld = true, () -> state.panicHeld = false, "panic"));
        secondary.getLeftStickButton().whileTrueFresh(() -> flagCommand(
                () -> state.reverseHeld = true, () -> state.reverseHeld = false, "reverse"));
        secondary.rightTrigger(Constants.TeleOp.Controls.TRIGGER_THRESHOLD)
                .whileTrueFresh(() -> flagCommand(
                        () -> state.fastHeld = true, () -> state.fastHeld = false, "fast"));
        secondary.leftTrigger(Constants.TeleOp.Controls.TRIGGER_THRESHOLD)
                .whileTrueFresh(() -> flagCommand(
                        () -> state.slowHeld = true, () -> state.slowHeld = false, "slow"));
        secondary.getDpadRight().whileTrueFresh(() ->
                Streams.run(robot::reZeroGarden, Token.of("rezero"))
                        .beforeStarting(robot.lights::onReZero));
        secondary.getDpadLeft().whileTrueFresh(() ->
                Streams.run(robot::reZeroCornerNextToLoadingZone, Token.of("rezero"))
                        .beforeStarting(robot.lights::onReZero));
        // Park: primary dpad. Down wins simultaneous up/down.
        primary.getDpadUp().onTrue(Streams.runOnce(this::requestManualPark));
        primary.getDpadDown().onTrue(Streams.runOnce(this::cancelParking));
        if (!oneController) {
            secondary.getDpadUp().onTrue(Streams.runOnce(
                    () -> robot.driverTrims.stepSpeedTrim(1)));
            secondary.getDpadDown().onTrue(Streams.runOnce(
                    () -> robot.driverTrims.stepSpeedTrim(-1)));
        }
        secondary.getLeftBumper().onTrue(Streams.runOnce(
                () -> robot.driverTrims.stepHeadingTrim(1)));
        secondary.getRightBumper().onTrue(Streams.runOnce(
                () -> robot.driverTrims.stepHeadingTrim(-1)));
        secondary.getRightStickButton().onTrue(Streams.runOnce(robot.driverTrims::reset));
    }

    private static Stream<Boolean> flagCommand(Runnable onStart, Runnable onEnd, String token) {
        return Streams.startEnd(onStart, onEnd, Token.of(token));
    }

    public boolean parkScheduled() {
        return scheduler.ownerOf(driveSubsystem) == parkStream;
    }

    public boolean driveScheduled() {
        return scheduler.ownerOf(driveSubsystem) == driveSubsystem.getDefaultCommand();
    }

    private void toggleIntakeDesired() {
        state.intakeDesired = !state.intakeDesired;
        if (state.intakeDesired) robot.lights.onIntakeOn();
        else robot.lights.onIntakeOff();
    }

    private void requestManualPark() {
        if (stopParkHeld.getAsBoolean()) return;
        state.parkingRequested = true;
        state.parkingManual = true;
        state.parkingInitiated = false;
        state.automaticParkingCancelled = false;
        scheduler.schedule(parkStream);
    }

    void cancelParking() {
        scheduler.cancel(parkStream);
        robot.cancelPark();
        state.parkingRequested = false;
        state.parkingManual = false;
        state.parkingInitiated = false;
        state.automaticParkingCancelled = true;
    }

    /** Drive default: field-centric, align cap/hold, park-hold preserve. */
    private void driveLoop() {
        DriveVector drive = new DriveVector(-primaryPad.left_stick_y,
                -primaryPad.left_stick_x, -primaryPad.right_stick_x);
        boolean aligning = alignLevel.getAsBoolean();
        if (aligning) drive.scale(SotmTuning.DRIVE_SPEED_CAP_WHILE_ALIGNING.get());
        boolean parkHold = state.parkingInitiated && robot.follower.holding();
        boolean neutral = !robot.follower.hasInput(drive, Constants.Robot.Drive.INPUT_DEADBAND);
        if (!parkHold || !neutral || aligning) {
            if (parkHold && (!neutral || aligning)) cancelParking();
            robot.setTeleOpDrive(drive, true, false);
        }
        if (aligning) robot.setAutoAlign();
    }

    /** Intake default: X edge toggles desired state, applied same tick. */
    private void intakeLoop() {
        boolean toggle = secondaryPad.x;
        if (toggle && !previousIntakeToggle) toggleIntakeDesired();
        previousIntakeToggle = toggle;
        robot.setSmartIntakeControl(state.intakeDesired);
        if (!state.intakeDesired) robot.intake.stop();
    }

    /** Eject while held; interrupts intake default, restores on release. */
    private final class EjectCommand extends CommandBase<EjectCommand> {
        EjectCommand() {
            super("StreamEject");
            addRequirements(intakeSubsystem);
        }

        @Override public void initialize() {
            state.ejectHeld = true;
            robot.intakeEject();
            robot.lights.onEjectStart();
        }

        @Override protected void loop() {
            // Toggle mid-eject flips desired only; intake default is
            // interrupted and restores from desired on release.
            boolean toggle = secondaryPad.x;
            if (toggle && !previousIntakeToggle) toggleIntakeDesired();
            previousIntakeToggle = toggle;
        }

        @Override public boolean done() { return false; }

        @Override public void end(com.rmsftc.cmd2.behavior.EndCondition condition) {
            state.ejectHeld = false;
            robot.restoreIntake(state.intakeDesired
                    ? Intake.Mode.FULL_POWER : Intake.Mode.IDLE);
            robot.setSmartIntakeControl(state.intakeDesired);
        }
    }

    /**
     * Outtake default: A edge toggles keep-on first (same tick), then
     * MainTeleOp arbitration verbatim, REVERSE &gt; PANIC &gt; SMART.
     */
    private void outtakeLoop() {
        boolean toggle = secondaryPad.a;
        if (toggle && !previousShooterToggle) state.keepShooterOn = !state.keepShooterOn;
        previousShooterToggle = toggle;

        TeleOpCommands.ShooterMode previous = state.shooterMode;
        boolean reverse = reverseLevel.getAsBoolean();
        boolean panic = panicLevel.getAsBoolean();
        boolean shooterEnabled = state.keepShooterOn || alignLevel.getAsBoolean();
        boolean fast = fastLevel.getAsBoolean();
        boolean slow = slowLevel.getAsBoolean();
        boolean autoFire = alignLevel.getAsBoolean();
        boolean eject = ejectLevel.getAsBoolean();
        boolean upToSpeed = robot.shooter.upToSpeed();
        boolean headingReady = MainTeleOp.headingReady(robot.aimHeading(),
                robot.predictedHeadingAtRelease(),
                MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES.get());
        boolean headingRateReady = Math.abs(Math.toDegrees(robot.getSotmVelocity().omega))
                <= SotmTuning.HEADING_RATE_GATE_DEG_PER_SEC.get();

        state.shooterMode = reverse ? TeleOpCommands.ShooterMode.REVERSE
                : panic ? TeleOpCommands.ShooterMode.PANIC
                : shooterEnabled ? TeleOpCommands.ShooterMode.SMART
                : TeleOpCommands.ShooterMode.OFF;
        if (!fast || state.shooterMode != TeleOpCommands.ShooterMode.SMART || eject
                || previous != TeleOpCommands.ShooterMode.SMART
                || !robot.shooter.hasNonzeroVelocityTarget()) {
            state.manualFastStarted = false;
        }
        if (fast && state.shooterMode == TeleOpCommands.ShooterMode.SMART && !eject
                && previous == TeleOpCommands.ShooterMode.SMART && upToSpeed) {
            state.manualFastStarted = true;
        }

        if (state.shooterMode == TeleOpCommands.ShooterMode.REVERSE) {
            state.feedMode = TeleOpCommands.FeedMode.STOP;
        } else if (state.shooterMode == TeleOpCommands.ShooterMode.PANIC) {
            state.feedMode = TeleOpCommands.FeedMode.PANIC;
        } else if (eject) {
            state.feedMode = TeleOpCommands.FeedMode.EJECT;
        } else if (state.shooterMode == TeleOpCommands.ShooterMode.SMART
                && previous == TeleOpCommands.ShooterMode.SMART
                && autoFire && upToSpeed && headingReady && headingRateReady) {
            state.feedMode = TeleOpCommands.FeedMode.FAST;
        } else if (slow) {
            state.feedMode = TeleOpCommands.FeedMode.SLOW;
        } else if (state.manualFastStarted) {
            state.feedMode = TeleOpCommands.FeedMode.FAST;
        } else {
            state.feedMode = TeleOpCommands.FeedMode.STOP;
        }

        if (previous != state.shooterMode) {
            if (previous == TeleOpCommands.ShooterMode.REVERSE) robot.endReverseOuttake();
            if (previous == TeleOpCommands.ShooterMode.PANIC) robot.endPanicShoot();
        }
        robot.setSmartShooterControl(state.shooterMode == TeleOpCommands.ShooterMode.SMART);
        switch (state.shooterMode) {
            case REVERSE:
                robot.reverseOuttake();
                if (previous != state.shooterMode) robot.lights.onReverseOuttakeStart();
                break;
            case PANIC:
                robot.panic();
                if (previous != state.shooterMode) robot.lights.onPanicStart();
                break;
            case OFF:
                robot.shooter.setVelocity(0, 0);
                break;
            case SMART:
                if (previous != state.shooterMode) robot.lights.onShootStart();
                break;
        }
        switch (state.feedMode) {
            case FAST: robot.transfer.shootAll(); break;
            case SLOW: robot.transfer.slow(); break;
            case PANIC: robot.transfer.panicShoot(); break;
            case EJECT: robot.transfer.reverse(); break;
            case STOP: robot.transfer.stop(); break;
        }
    }

    /**
     * Cmd1 teleop park command, converted to a cmd2 stream requiring
     * the drive subsystem. Retry/settle/short-end/driver-override
     * logic identical to TeleOpCommands.ParkCommand.
     */
    private final class ParkCommand extends Command {
        private boolean done;

        ParkCommand() { setName("StreamParkCmd1"); }

        @Override public void start() { done = false; }
        @Override public boolean isRunning() { return !done; }
        @Override public void end(EndCondition condition) { }

        @Override public void loop() {
            if (stopParkHeld.getAsBoolean()) return;
            DriveVector drive = new DriveVector(-primaryPad.left_stick_y,
                    -primaryPad.left_stick_x, -primaryPad.right_stick_x);
            boolean parkHold = state.parkingInitiated && robot.follower.holding();
            boolean neutral = !robot.follower.hasInput(drive, Constants.Robot.Drive.INPUT_DEADBAND);
            if (parkHold && (!neutral || alignLevel.getAsBoolean())) {
                cancelParking();
                done = true;
                return;
            }
            if (state.parkingInitiated && !robot.follower.following()
                    && robot.settledAtSelectedParkPose()) {
                state.parkingRequested = false;
                state.parkingManual = false;
                done = true;
                return;
            } else if (state.parkingInitiated && robot.follower.idle()
                    && !robot.atSelectedParkPose()) {
                state.parkingInitiated = false;
                state.parkingRequested = true;
            }
            if (state.parkingRequested && !state.parkingInitiated
                    && (state.parkingManual || !robot.isFeeding())) {
                double now = robot.getOpModeTimeSeconds();
                if (now - state.lastParkAttemptTimeSec >= Constants.Robot.Park.RETRY_INTERVAL_SEC) {
                    state.lastParkAttemptTimeSec = now;
                    state.parkingInitiated = robot.moveToParkZone();
                    if (state.parkingInitiated) robot.lights.onParkStart();
                }
            }
        }
    }

    /** Park-watch default: endgame autopark with feeding guard. */
    private void parkWatchLoop() {
        if (state.automaticParkingCancelled || state.parkingInitiated
                || parkScheduled() || stopParkHeld.getAsBoolean()) return;
        if (robot.shouldPark() && !robot.isFeeding()) {
            state.parkingRequested = true;
            state.parkingManual = false;
            scheduler.schedule(parkStream);
        }
    }
}
