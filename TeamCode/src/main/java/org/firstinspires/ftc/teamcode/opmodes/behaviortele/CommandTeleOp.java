package org.firstinspires.ftc.teamcode.opmodes.behaviortele;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import com.rmsftc.cmd1.scheduler.IScheduler;
import com.rmsftc.cmd1.trigger.Trigger;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.ftc.GamepadTriggers;
import com.rmsftc.utils.DriveVector;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.opmodes.MainTeleOp;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.CompTeleNames;
import org.firstinspires.ftc.teamcode.util.dashboard.DashboardVars;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmTuning;

import java.util.function.Consumer;

/**
 * Command-based TeleOp (BA cmd1), alongside MainTeleOp with the same
 * bindings and behavior. Gamepad presses schedule commands through
 * gamepad triggers (see {@link TeleOpCommands}); the manager ticks the
 * scheduler before onLoop, so commands execute first and onLoop only
 * reschedules drive when park releases the follower, then updates the
 * robot and telemetry. Self-contained: bindings and behavior are the
 * nested {@link TeleOpCommands} and {@link TeleOpLogic} below;
 * StreamTeleOp carries its own copies.
 *
 * <p>MainTeleOp remains the competition TeleOp until this one is
 * proven on the robot; nothing here replaces it.
 */

@Disabled
@TeleOp(name = CompTeleNames.COMMAND_TWO_DRIVERS, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
public class CommandTeleOp extends ArchitecturalOpMode {

    private Robot robot;
    private TeleOpCommands commands;
    private boolean cleanedUp;

    protected boolean oneController = false;

    @Override
    protected void onInit() {
        // Stored config applies as-is, same as MainTeleOp: nothing here
        // resets it (resetToDefault persists and clobbered alliance).
        robot = createRobot();
        robot.debug = true;
        robot.setManualBrake(false);
        robot.setSmartIntakeControl(true);
        robot.setSmartShooterControl(false);
        DashboardVars.upload(MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES);
        commands = TeleOpCommands.install(robot, gamepad1, oneController ? gamepad1 : gamepad2,
                gamepad1Triggers(), oneController ? gamepad1Triggers() : gamepad2Triggers(),
                oneController, manager.scheduler());
    }

    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.TELEOP, OpModeStorage.pose.get());
    }

    @Override
    protected void onStart() {
        // TeleOp starts: phase TELEOP, no pose reset (resumes the pose
        // auto left). robot.start() stamps the match timer before the
        // first scheduler tick reads elapsed/remaining time.
        OpModeStorage.beginTeleOp();
        robot.start();
        commands.scheduleDefaults();
    }

    @Override
    protected void onLoop() {
        if (cleanedUp) return;
        // Commands already executed in the manager tick. Drive is
        // rescheduled here after park releases the follower (cmd1 has
        // no default-command registry); it executes next tick.
        commands.ensureDriveScheduled();
        robot.telemetry.addData("Trim", robot.driverTrims.telemetryString());
        robot.telemetry.addData("Parking", "requested=%s started=%s auto cancelled=%s",
                commands.state.parkingRequested, commands.state.parkingInitiated,
                commands.state.automaticParkingCancelled);
        robot.telemetry.addData("Commands", "drive=%s park=%s",
                commands.driveScheduled(), commands.parkScheduled());
        robot.update();
        robot.telemetry.update();
    }

    private void cleanup() {
        if (cleanedUp) return;
        cleanedUp = true;
        try {
            if (robot != null) {
                // Cancel commands first so their end()s cannot fight
                // stopEverything.
                manager.cancelAllCommands();
                robot.setSmartIntakeControl(false);
                robot.setSmartShooterControl(false);
                robot.setTeleOpDrive = false;
                try {
                    commands.cancelParking();
                } finally {
                    robot.stopEverything();
                }
            }
        } finally {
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

    @TeleOp(name = CompTeleNames.COMMAND_ONE_DRIVER, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
    public static class CommandTeleOneController extends CommandTeleOp {
        public CommandTeleOneController() {
            this.oneController = true;
        }
    }

    /**
     * Cmd1 TeleOp bindings: gamepad presses schedule commands, the
     * scheduler executes them. Behavior lives in {@link TeleOpLogic}
     * below, in this file.
     *
     * <p>Requirement tokens are the conflict model: drive and park both
     * require the follower; eject requires the intake. Held overrides
     * (align/panic/reverse/feed) are flag commands with distinct tokens
     * so they can coexist; the perpetual outtake command arbitrates
     * them with MainTeleOp's exact priority, because cancelling a held
     * override would lose it when the higher-priority button is
     * released first.
     */
    static final class TeleOpCommands {

        private final TeleOpLogic logic;
        private final IScheduler scheduler;
        final TeleOpLogic.State state;
        private final Command driveCommand;
        private final Command outtakeCommand;
        private final Command intakeCommand;
        private final Command parkCommand;
        private final Command parkWatchCommand;

        private TeleOpCommands(Robot robot, Gamepad primary, Gamepad secondary,
                               IScheduler scheduler) {
            this.logic = new TeleOpLogic(robot, primary, secondary);
            this.state = logic.state;
            this.scheduler = scheduler;
            this.driveCommand = perpetual("TeleOpDrive",
                    () -> logic.driveLoop(this::cancelParking), robot.follower);
            this.outtakeCommand = new OuttakeCommand();
            this.intakeCommand = perpetual("TeleOpIntake", () -> { },
                    () -> logic.robot.setSmartIntakeControl(true), robot.intake);
            this.parkCommand = new ParkCommand();
            this.parkWatchCommand = perpetual("TeleOpParkWatch",
                    () -> logic.parkWatchLoop(parkScheduled(),
                            () -> scheduler.schedule(parkCommand)));
        }

        /**
         * Creates the commands and installs every gamepad binding.
         * Secondary is gamepad2, or gamepad1 in one-controller mode.
         */
        public static TeleOpCommands install(Robot robot, Gamepad primary, Gamepad secondary,
                                             GamepadTriggers primaryTriggers,
                                             GamepadTriggers secondaryTriggers,
                                             boolean oneController, IScheduler scheduler) {
            TeleOpCommands commands = new TeleOpCommands(robot, primary, secondary, scheduler);
            commands.bind(primaryTriggers, secondaryTriggers, oneController);
            return commands;
        }

        private void bind(GamepadTriggers primary, GamepadTriggers secondary,
                          boolean oneController) {
            Robot robot = logic.robot;
            // Intake toggle is a runOnce, not toggleOnTrue: eject
            // interrupts intake, and toggling mid-eject must flip the
            // desired state without scheduling intake over the eject.
            press(secondary.getX(), this::toggleIntake);
            secondary.getBack().whileTrue(new EjectCommand());
            // Deployer toggle: schedule = deployed, cancel = stowed. Own
            // token, not the intake: deploying must not interrupt intake.
            secondary.getStart().toggleOnTrue(Commands.startEnd(
                    () -> logic.setDeployed(true), () -> logic.setDeployed(false),
                    new Object()));
            press(secondary.getA(), () -> state.keepShooterOn = !state.keepShooterOn);
            hold(secondary.getY(), v -> state.alignHeld = v);
            hold(secondary.getB(), v -> state.panicHeld = v);
            hold(secondary.getLeftStickButton(), v -> state.reverseHeld = v);
            double threshold = Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
            hold(secondary.rightTrigger(threshold), v -> state.fastHeld = v);
            hold(secondary.leftTrigger(threshold), v -> state.slowHeld = v);
            secondary.getDpadRight().whileTrue(Commands.startRun(
                    robot.lights::onReZero, robot::reZeroGarden));
            secondary.getDpadLeft().whileTrue(Commands.startRun(
                    robot.lights::onReZero, robot::reZeroCornerNextToLoadingZone));
            press(primary.getDpadUp(), this::requestManualPark);
            press(primary.getDpadDown(), this::cancelParking);
            if (!oneController) {
                press(secondary.getDpadUp(), () -> robot.driverTrims.stepSpeedTrim(1));
                press(secondary.getDpadDown(), () -> robot.driverTrims.stepSpeedTrim(-1));
            }
            press(secondary.getLeftBumper(), () -> robot.driverTrims.stepHeadingTrim(1));
            press(secondary.getRightBumper(), () -> robot.driverTrims.stepHeadingTrim(-1));
            press(secondary.getRightStickButton(), robot.driverTrims::reset);
        }

        private static void hold(Trigger trigger, Consumer<Boolean> flag) {
            trigger.whileTrue(Commands.startEnd(
                    () -> flag.accept(true), () -> flag.accept(false), new Object()));
        }

        private static void press(Trigger trigger, Runnable action) {
            trigger.onTrue(Commands.runOnce(action));
        }

        /** Schedules the perpetual commands. Call once at OpMode start. */
        public void scheduleDefaults() {
            scheduler.schedule(driveCommand);
            scheduler.schedule(outtakeCommand);
            scheduler.schedule(intakeCommand);
            scheduler.schedule(parkWatchCommand);
        }

        public boolean parkScheduled() { return scheduler.isScheduled(parkCommand); }
        public boolean driveScheduled() { return scheduler.isScheduled(driveCommand); }

        /** Reschedules drive after park releases the follower. */
        public void ensureDriveScheduled() {
            if (!driveScheduled() && !parkScheduled()) scheduler.schedule(driveCommand);
        }

        private void toggleIntake() {
            logic.flipIntakeDesired();
            if (state.intakeDesired) {
                logic.robot.setSmartIntakeControl(true);
                if (!state.ejectHeld) scheduler.schedule(intakeCommand);
            } else {
                logic.robot.setSmartIntakeControl(false);
                logic.robot.intake.stop();
                scheduler.cancel(intakeCommand);
            }
        }

        private void requestManualPark() {
            if (logic.requestManualPark()) scheduler.schedule(parkCommand);
        }

        void cancelParking() {
            scheduler.cancel(parkCommand);
            logic.cancelParkState();
        }

        private Command perpetual(String name, Runnable loop, Object... requirements) {
            return new PerpetualCommand(name, loop, () -> { }, requirements);
        }

        private Command perpetual(String name, Runnable loop, Runnable onStart,
                                  Object... requirements) {
            return new PerpetualCommand(name, loop, onStart, requirements);
        }

        /** A perpetual command running {@code loop} every tick. */
        private static final class PerpetualCommand extends Command {
            private final Runnable loop;
            private final Runnable onStart;

            PerpetualCommand(String name, Runnable loop, Runnable onStart,
                             Object... requirements) {
                this.loop = loop;
                this.onStart = onStart;
                addRequirements(requirements);
                setName(name);
            }

            @Override public void start() { onStart.run(); }
            @Override public void loop() { loop.run(); }
            @Override public boolean isRunning() { return true; }
            @Override public void end(EndCondition condition) { }
        }

        /** Eject while held; interrupts intake, restores it on release. */
        private final class EjectCommand extends Command {
            EjectCommand() {
                addRequirements(logic.robot.intake);
                setName("TeleOpEject");
            }

            @Override public void start() {
                state.ejectHeld = true;
                logic.robot.intakeEject();
                logic.robot.lights.onEjectStart();
            }

            @Override public void loop() { }
            @Override public boolean isRunning() { return true; }

            @Override public void end(EndCondition condition) {
                state.ejectHeld = false;
                logic.robot.restoreIntake(state.intakeDesired
                        ? Intake.Mode.FULL_POWER : Intake.Mode.IDLE);
                if (state.intakeDesired) scheduler.schedule(intakeCommand);
            }
        }

        /** Outtake arbitration; end() stops shooter and transfer. */
        private final class OuttakeCommand extends Command {
            OuttakeCommand() {
                addRequirements(logic.robot.shooter, logic.robot.transfer);
                setName("TeleOpOuttake");
            }

            @Override public void start() { }
            @Override public void loop() { logic.outtakeLoop(); }
            @Override public boolean isRunning() { return true; }

            @Override public void end(EndCondition condition) {
                logic.robot.setSmartShooterControl(false);
                logic.robot.shooter.setVelocity(0, 0);
                logic.robot.transfer.stop();
            }
        }

        /** Park drive; requires the follower, interrupting drive. */
        private final class ParkCommand extends Command {
            private boolean done;

            ParkCommand() {
                addRequirements(logic.robot.follower);
                setName("TeleOpPark");
            }

            @Override public void start() { done = false; }
            @Override public boolean isRunning() { return !done; }
            @Override public void end(EndCondition condition) { }
            @Override public void loop() { done = logic.parkLoop(TeleOpCommands.this::cancelParking); }
        }
    }

    /**
     * TeleOp behavior for the cmd1 bindings in this file: drive,
     * outtake arbitration, and park logic; the command layer only
     * schedules these loops and supplies its own park schedule/cancel
     * actions. Held-button levels are read live from the pads, giving
     * same-tick sampling regardless of scheduler execution order.
     *
     * <p>StreamTeleOp carries an identical copy of this class so each
     * TeleOp file is self-contained; keep the two copies in sync.
     */
    static final class TeleOpLogic {

        enum ShooterMode { OFF, SMART, PANIC, REVERSE }
        enum FeedMode { STOP, FAST, SLOW, PANIC, EJECT }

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

        final Robot robot;
        final Gamepad primary;
        final Gamepad secondary;
        final State state = new State();

        TeleOpLogic(Robot robot, Gamepad primary, Gamepad secondary) {
            this.robot = robot;
            this.primary = primary;
            this.secondary = secondary;
        }

        boolean stopParkHeld() { return primary.dpad_down; }
        boolean alignHeld() { return secondary.y; }
        boolean panicHeld() { return secondary.b; }
        boolean reverseHeld() { return secondary.left_stick_button; }
        boolean ejectHeld() { return secondary.back; }
        boolean fastHeld() {
            return secondary.right_trigger > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
        }
        boolean slowHeld() {
            return secondary.left_trigger > Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
        }

        void flipIntakeDesired() {
            state.intakeDesired = !state.intakeDesired;
            if (state.intakeDesired) robot.lights.onIntakeOn();
            else robot.lights.onIntakeOff();
        }

        void setDeployed(boolean deployed) {
            robot.intake.setDeployed(deployed);
            robot.lights.onDeployerToggle(deployed);
        }

        /** Marks a manual park request; false if stop-park is held (down wins). */
        boolean requestManualPark() {
            if (stopParkHeld()) return false;
            state.parkingRequested = true;
            state.parkingManual = true;
            state.parkingInitiated = false;
            state.automaticParkingCancelled = false;
            return true;
        }

        void cancelParkState() {
            robot.cancelPark();
            state.parkingRequested = false;
            state.parkingManual = false;
            state.parkingInitiated = false;
            state.automaticParkingCancelled = true;
        }

        private DriveVector driveVector() {
            return new DriveVector(-primary.left_stick_y,
                    -primary.left_stick_x, -primary.right_stick_x);
        }

        private boolean driverOverridesPark(DriveVector drive) {
            boolean parkHold = state.parkingInitiated && robot.follower.holding();
            boolean neutral = !robot.follower.hasInput(drive, Constants.Robot.Drive.INPUT_DEADBAND);
            return parkHold && (!neutral || alignHeld());
        }

        /** Field-centric drive; align caps speed and holds aim heading. */
        void driveLoop(Runnable cancelParking) {
            DriveVector drive = driveVector();
            boolean aligning = alignHeld();
            if (aligning) drive.scale(SotmTuning.DRIVE_SPEED_CAP_WHILE_ALIGNING.get());
            // Preserve a settled park endpoint hold against neutral
            // sticks; real input or align takes the robot back.
            boolean parkHold = state.parkingInitiated && robot.follower.holding();
            boolean override = driverOverridesPark(drive);
            if (!parkHold || override) {
                if (override) cancelParking.run();
                robot.setTeleOpDrive(drive, true, false);
            }
            if (aligning) robot.setAutoAlign();
        }

        /**
         * Outtake arbitration, MainTeleOp's outtakeLoop verbatim:
         * shooter REVERSE &gt; PANIC &gt; SMART &gt; OFF, feed follows
         * with eject, auto-fire gates, slow, manual fast burst.
         */
        void outtakeLoop() {
            ShooterMode previous = state.shooterMode;
            boolean reverse = reverseHeld();
            boolean panic = panicHeld();
            boolean shooterEnabled = state.keepShooterOn || alignHeld();
            boolean fast = fastHeld();
            boolean slow = slowHeld();
            boolean eject = ejectHeld();
            boolean upToSpeed = robot.shooter.upToSpeed();
            boolean headingReady = MainTeleOp.headingReady(robot.aimHeading(),
                    robot.predictedHeadingAtRelease(),
                    MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES.get());
            boolean headingRateReady = Math.abs(Math.toDegrees(robot.getSotmVelocity().omega))
                    <= SotmTuning.HEADING_RATE_GATE_DEG_PER_SEC.get();

            state.shooterMode = reverse ? ShooterMode.REVERSE
                    : panic ? ShooterMode.PANIC
                    : shooterEnabled ? ShooterMode.SMART : ShooterMode.OFF;
            boolean smart = state.shooterMode == ShooterMode.SMART;
            boolean wasSmart = previous == ShooterMode.SMART;
            if (!fast || !smart || eject || !wasSmart
                    || !robot.shooter.hasNonzeroVelocityTarget()) {
                state.manualFastStarted = false;
            }
            if (fast && smart && !eject && wasSmart && upToSpeed) {
                state.manualFastStarted = true;
            }

            if (state.shooterMode == ShooterMode.REVERSE) state.feedMode = FeedMode.STOP;
            else if (state.shooterMode == ShooterMode.PANIC) state.feedMode = FeedMode.PANIC;
            else if (eject) state.feedMode = FeedMode.EJECT;
            else if (smart && wasSmart && alignHeld() && upToSpeed
                    && headingReady && headingRateReady) state.feedMode = FeedMode.FAST;
            else if (slow) state.feedMode = FeedMode.SLOW;
            else if (state.manualFastStarted) state.feedMode = FeedMode.FAST;
            else state.feedMode = FeedMode.STOP;

            if (previous != state.shooterMode) {
                if (previous == ShooterMode.REVERSE) robot.endReverseOuttake();
                if (previous == ShooterMode.PANIC) robot.endPanicShoot();
            }
            robot.setSmartShooterControl(smart);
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
         * Park drive loop: retries the park start every retry interval
         * until it starts, watches for settle/short-end, and yields to
         * driver input or align once holding the endpoint. Returns true
         * when the park command is done. Automatic parking never
         * interrupts a feed; manual does.
         */
        boolean parkLoop(Runnable cancelParking) {
            if (stopParkHeld()) return false; // down binding cancels
            if (driverOverridesPark(driveVector())) {
                cancelParking.run();
                return true;
            }
            if (state.parkingInitiated && !robot.follower.following()
                    && robot.settledAtSelectedParkPose()) {
                state.parkingRequested = false;
                state.parkingManual = false;
                return true;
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
            return false;
        }

        /** Endgame autopark watcher with feeding guard. */
        void parkWatchLoop(boolean parkScheduled, Runnable schedulePark) {
            if (state.automaticParkingCancelled || state.parkingInitiated
                    || parkScheduled || stopParkHeld()) return;
            if (robot.shouldPark() && !robot.isFeeding()) {
                state.parkingRequested = true;
                state.parkingManual = false;
                schedulePark.run();
            }
        }
    }
}
