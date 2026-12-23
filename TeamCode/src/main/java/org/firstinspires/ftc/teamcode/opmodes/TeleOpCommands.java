package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import com.rmsftc.cmd1.scheduler.IScheduler;
import com.rmsftc.ftc.GamepadTriggers;
import com.rmsftc.utils.DriveVector;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmTuning;

import java.util.function.BooleanSupplier;

/**
 * Command-based TeleOp bindings and commands (BA cmd1).
 *
 * <p>Gamepad presses schedule commands through {@link GamepadTriggers};
 * the scheduler executes them (manager tick, before onLoop), and
 * CommandTeleOp.onLoop only reschedules the drive command when park
 * releases the follower, then runs robot.update().
 *
 * <p>Requirement tokens are the conflict model: drive and park both
 * require the follower, so scheduling park interrupts drive and vice
 * versa; eject requires the intake, interrupting the intake command.
 * Held overrides (align/panic/reverse/feed) are flag commands with
 * distinct tokens so they can coexist; the perpetual outtake command
 * arbitrates them with MainTeleOp's exact priority
 * REVERSE &gt; PANIC &gt; SMART &gt; OFF, because cancelling a held
 * override command would lose it when the higher-priority button is
 * released first.
 */
public final class TeleOpCommands {

    enum ShooterMode { OFF, SMART, PANIC, REVERSE }
    enum FeedMode { STOP, FAST, SLOW, PANIC, EJECT }

    /** Shared teleop state the commands read and write. */
    static final class State {
        boolean intakeDesired = true;
        boolean ejectHeld;
        boolean alignHeld;
        boolean panicHeld;
        boolean reverseHeld;
        boolean fastHeld;
        boolean slowHeld;
        boolean keepShooterOn;
        boolean parkingRequested;
        boolean parkingInitiated;
        boolean parkingManual;
        boolean automaticParkingCancelled;
        double lastParkAttemptTimeSec = Double.NEGATIVE_INFINITY;
        ShooterMode shooterMode = ShooterMode.OFF;
        FeedMode feedMode = FeedMode.STOP;
        boolean manualFastStarted;
    }

    private final Robot robot;
    private final Gamepad primaryPad;
    private final IScheduler scheduler;
    private final BooleanSupplier stopParkHeld;
    // Live held-button levels for arbitration. Scheduler execution
    // order runs the perpetual commands before a just-scheduled held
    // command's start(), so reading flags alone would add a tick of
    // latency to panic/align/feed; suppliers give MainTeleOp's
    // same-tick sampling while the held commands still schedule on
    // press and own the flag lifecycle.
    private final BooleanSupplier alignLevel;
    private final BooleanSupplier panicLevel;
    private final BooleanSupplier reverseLevel;
    private final BooleanSupplier fastLevel;
    private final BooleanSupplier slowLevel;
    private final BooleanSupplier ejectLevel;
    final State state = new State();

    private final Command driveCommand;
    private final Command outtakeCommand;
    private final Command intakeCommand;
    private final Command parkCommand;
    private final Command parkWatchCommand;

    private TeleOpCommands(Robot robot, Gamepad primaryPad, Gamepad secondaryPad,
                           IScheduler scheduler, BooleanSupplier stopParkHeld) {
        this.robot = robot;
        this.primaryPad = primaryPad;
        this.scheduler = scheduler;
        this.stopParkHeld = stopParkHeld;
        this.alignLevel = () -> secondaryPad.y;
        this.panicLevel = () -> secondaryPad.b;
        this.reverseLevel = () -> secondaryPad.left_stick_button;
        this.fastLevel = () -> secondaryPad.right_trigger
                > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
        this.slowLevel = () -> secondaryPad.left_trigger
                > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
        this.ejectLevel = () -> secondaryPad.back;
        this.driveCommand = new DriveCommand();
        this.outtakeCommand = new OuttakeCommand();
        this.intakeCommand = new IntakeCommand();
        this.parkCommand = new ParkCommand();
        this.parkWatchCommand = new ParkWatchCommand();
    }

    /**
     * Creates the commands and installs every gamepad binding.
     * Secondary is gamepad2, or gamepad1 in one-controller mode (the
     * caller passes the same triggers object for both, as MainTeleOp
     * does for Controls).
     */
    public static TeleOpCommands install(Robot robot, Gamepad primaryPad, Gamepad secondaryPad,
                                         GamepadTriggers primary, GamepadTriggers secondary,
                                         boolean oneController, IScheduler scheduler) {
        TeleOpCommands commands = new TeleOpCommands(robot, primaryPad, secondaryPad, scheduler,
                () -> primaryPad.dpad_down);
        commands.bind(primary, secondary, oneController);
        return commands;
    }

    private void bind(GamepadTriggers primary, GamepadTriggers secondary, boolean oneController) {
        // Intake toggle is a scheduled runOnce, not toggleOnTrue: eject
        // interrupts the intake command, and toggling mid-eject must flip
        // the desired state without scheduling intake over the eject
        // (MainTeleOp parity). The eject command restores from desired.
        secondary.getX().onTrue(Commands.runOnce(this::toggleIntake));
        secondary.getBack().whileTrue(new EjectCommand());
        // Deployer toggle: schedule = deployed, cancel = stowed. Own
        // token, not the intake: deploying must not interrupt intake.
        secondary.getStart().toggleOnTrue(Commands.startEnd(
                () -> { robot.intake.setDeployed(true); robot.lights.onDeployerToggle(true); },
                () -> { robot.intake.setDeployed(false); robot.lights.onDeployerToggle(false); },
                new Object()));
        // Shooter keep-on toggle: flag for the outtake arbitration.
        secondary.getA().onTrue(Commands.runOnce(
                () -> state.keepShooterOn = !state.keepShooterOn));
        secondary.getY().whileTrue(flagCommand(
                () -> state.alignHeld = true, () -> state.alignHeld = false));
        secondary.getB().whileTrue(flagCommand(
                () -> state.panicHeld = true, () -> state.panicHeld = false));
        secondary.getLeftStickButton().whileTrue(flagCommand(
                () -> state.reverseHeld = true, () -> state.reverseHeld = false));
        secondary.rightTrigger(Constants.TeleOp.Controls.TRIGGER_THRESHOLD)
                .whileTrue(flagCommand(
                        () -> state.fastHeld = true, () -> state.fastHeld = false));
        secondary.leftTrigger(Constants.TeleOp.Controls.TRIGGER_THRESHOLD)
                .whileTrue(flagCommand(
                        () -> state.slowHeld = true, () -> state.slowHeld = false));
        // Re-zero while held, every tick, as MainTeleOp does.
        secondary.getDpadRight().whileTrue(Commands.startRun(
                robot.lights::onReZero, robot::reZeroGarden));
        secondary.getDpadLeft().whileTrue(Commands.startRun(
                robot.lights::onReZero, robot::reZeroCornerNextToLoadingZone));
        // Park: primary dpad. Down wins simultaneous up/down.
        primary.getDpadUp().onTrue(Commands.runOnce(this::requestManualPark));
        primary.getDpadDown().onTrue(Commands.runOnce(this::cancelParking));
        // Driver trims, one step per press. Speed trim is not bound in
        // one-controller mode, where secondary dpad up/down are park.
        if (!oneController) {
            secondary.getDpadUp().onTrue(Commands.runOnce(
                    () -> robot.driverTrims.stepSpeedTrim(1)));
            secondary.getDpadDown().onTrue(Commands.runOnce(
                    () -> robot.driverTrims.stepSpeedTrim(-1)));
        }
        secondary.getLeftBumper().onTrue(Commands.runOnce(
                () -> robot.driverTrims.stepHeadingTrim(1))); // aim left = CCW
        secondary.getRightBumper().onTrue(Commands.runOnce(
                () -> robot.driverTrims.stepHeadingTrim(-1)));
        secondary.getRightStickButton().onTrue(Commands.runOnce(robot.driverTrims::reset));
    }

    /** A held-button flag command with its own requirement token. */
    private static Command flagCommand(Runnable onStart, Runnable onEnd) {
        return Commands.startEnd(onStart, onEnd, new Object());
    }

    /** Schedules the perpetual commands. Call once at OpMode start. */
    public void scheduleDefaults() {
        scheduler.schedule(driveCommand);
        scheduler.schedule(outtakeCommand);
        scheduler.schedule(intakeCommand);
        scheduler.schedule(parkWatchCommand);
    }

    public Command driveCommand() { return driveCommand; }
    public Command parkCommand() { return parkCommand; }
    public boolean parkScheduled() { return scheduler.isScheduled(parkCommand); }
    public boolean driveScheduled() { return scheduler.isScheduled(driveCommand); }

    /** Reschedules drive after park releases the follower. */
    public void ensureDriveScheduled() {
        if (!driveScheduled() && !parkScheduled()) scheduler.schedule(driveCommand);
    }

    private void toggleIntake() {
        state.intakeDesired = !state.intakeDesired;
        if (state.intakeDesired) {
            robot.setSmartIntakeControl(true);
            robot.lights.onIntakeOn();
            if (!state.ejectHeld) scheduler.schedule(intakeCommand);
        } else {
            robot.setSmartIntakeControl(false);
            robot.intake.stop();
            robot.lights.onIntakeOff();
            scheduler.cancel(intakeCommand);
        }
    }

    private void requestManualPark() {
        if (stopParkHeld.getAsBoolean()) return; // down wins simultaneous
        state.parkingRequested = true;
        state.parkingManual = true;
        state.parkingInitiated = false;
        state.automaticParkingCancelled = false;
        scheduler.schedule(parkCommand);
    }

    void cancelParking() {
        scheduler.cancel(parkCommand);
        robot.cancelPark();
        state.parkingRequested = false;
        state.parkingManual = false;
        state.parkingInitiated = false;
        state.automaticParkingCancelled = true;
    }

    /** Field-centric drive; align caps speed and holds aim heading. */
    private final class DriveCommand extends Command {
        DriveCommand() {
            addRequirements(robot.follower);
            setName("TeleOpDrive");
        }

        @Override public void start() { }
        @Override public boolean isRunning() { return true; }
        @Override public void end(EndCondition condition) { }

        @Override public void loop() {
            DriveVector drive = new DriveVector(-primaryPad.left_stick_y,
                    -primaryPad.left_stick_x, -primaryPad.right_stick_x);
            boolean aligning = alignLevel.getAsBoolean();
            if (aligning) drive.scale(SotmTuning.DRIVE_SPEED_CAP_WHILE_ALIGNING.get());
            // Preserve a settled park endpoint hold against neutral
            // sticks; real input or align takes the robot back.
            boolean parkHold = state.parkingInitiated && robot.follower.holding();
            boolean neutral = !robot.follower.hasInput(drive, Constants.Robot.Drive.INPUT_DEADBAND);
            if (!parkHold || !neutral || aligning) {
                if (parkHold && (!neutral || aligning)) cancelParking();
                robot.setTeleOpDrive(drive, true, false);
            }
            if (aligning) robot.setAutoAlign();
        }
    }

    /** Intake on: smart control holds full power except while ejecting. */
    private final class IntakeCommand extends Command {
        IntakeCommand() {
            addRequirements(robot.intake);
            setName("TeleOpIntake");
        }

        @Override public void start() { robot.setSmartIntakeControl(true); }
        @Override public void loop() { }
        @Override public boolean isRunning() { return true; }
        // Toggle-off and eject both interrupt this command; the toggle
        // path applies the off state itself, and eject must leave the
        // desired state alone, so end() changes nothing.
        @Override public void end(EndCondition condition) { }
    }

    /** Eject while held; interrupts intake, restores it on release. */
    private final class EjectCommand extends Command {
        EjectCommand() {
            addRequirements(robot.intake);
            setName("TeleOpEject");
        }

        @Override public void start() {
            state.ejectHeld = true;
            robot.intakeEject();
            robot.lights.onEjectStart();
        }

        @Override public void loop() { }
        @Override public boolean isRunning() { return true; }

        @Override public void end(EndCondition condition) {
            state.ejectHeld = false;
            robot.restoreIntake(state.intakeDesired
                    ? Intake.Mode.FULL_POWER : Intake.Mode.IDLE);
            if (state.intakeDesired) scheduler.schedule(intakeCommand);
        }
    }

    /**
     * Outtake arbitration, MainTeleOp's outtakeLoop verbatim over the
     * held-button flags: shooter REVERSE &gt; PANIC &gt; SMART &gt; OFF,
     * feed follows with eject, auto-fire gates, slow, manual fast burst.
     */
    private final class OuttakeCommand extends Command {
        OuttakeCommand() {
            addRequirements(robot.shooter, robot.transfer);
            setName("TeleOpOuttake");
        }

        @Override public void start() { }
        @Override public boolean isRunning() { return true; }

        @Override public void end(EndCondition condition) {
            robot.setSmartShooterControl(false);
            robot.shooter.setVelocity(0, 0);
            robot.transfer.stop();
        }

        @Override public void loop() {
            ShooterMode previous = state.shooterMode;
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

            state.shooterMode = reverse ? ShooterMode.REVERSE
                    : panic ? ShooterMode.PANIC
                    : shooterEnabled ? ShooterMode.SMART : ShooterMode.OFF;
            if (!fast || state.shooterMode != ShooterMode.SMART || eject
                    || previous != ShooterMode.SMART || !robot.shooter.hasNonzeroVelocityTarget()) {
                state.manualFastStarted = false;
            }
            if (fast && state.shooterMode == ShooterMode.SMART && !eject
                    && previous == ShooterMode.SMART && upToSpeed) {
                state.manualFastStarted = true;
            }

            if (state.shooterMode == ShooterMode.REVERSE) state.feedMode = FeedMode.STOP;
            else if (state.shooterMode == ShooterMode.PANIC) state.feedMode = FeedMode.PANIC;
            else if (eject) state.feedMode = FeedMode.EJECT;
            else if (state.shooterMode == ShooterMode.SMART && previous == ShooterMode.SMART
                    && autoFire && upToSpeed && headingReady && headingRateReady) state.feedMode = FeedMode.FAST;
            else if (slow) state.feedMode = FeedMode.SLOW;
            else if (state.manualFastStarted) state.feedMode = FeedMode.FAST;
            else state.feedMode = FeedMode.STOP;

            if (previous != state.shooterMode) {
                if (previous == ShooterMode.REVERSE) robot.endReverseOuttake();
                if (previous == ShooterMode.PANIC) robot.endPanicShoot();
            }
            robot.setSmartShooterControl(state.shooterMode == ShooterMode.SMART);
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
    }

    /**
     * Park drive: requires the follower, so scheduling it interrupts
     * drive. Retries the park start every retry interval until it
     * starts, watches for settle/short-end, and yields to driver
     * input or align once holding the endpoint (MainTeleOp parity).
     */
    private final class ParkCommand extends Command {
        private boolean done;

        ParkCommand() {
            addRequirements(robot.follower);
            setName("TeleOpPark");
        }

        @Override public void start() { done = false; }
        @Override public boolean isRunning() { return !done; }
        @Override public void end(EndCondition condition) { }

        @Override public void loop() {
            if (stopParkHeld.getAsBoolean()) return; // down binding cancels
            // Driver takes the robot back from a settled park hold.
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
            // Automatic parking never interrupts a feed; manual does.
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

    /**
     * Endgame autopark watcher: schedules park when the path-estimated
     * trigger fires, unless the driver cancelled parking or a feed is
     * in progress (the feeding guard; manual park bypasses it).
     */
    private final class ParkWatchCommand extends Command {
        ParkWatchCommand() {
            setName("TeleOpParkWatch");
        }

        @Override public void start() { }
        @Override public boolean isRunning() { return true; }
        @Override public void end(EndCondition condition) { }

        @Override public void loop() {
            if (state.automaticParkingCancelled || state.parkingInitiated
                    || parkScheduled() || stopParkHeld.getAsBoolean()) return;
            if (robot.shouldPark() && !robot.isFeeding()) {
                state.parkingRequested = true;
                state.parkingManual = false;
                scheduler.schedule(parkCommand);
            }
        }
    }
}
