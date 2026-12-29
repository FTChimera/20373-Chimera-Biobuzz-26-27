package org.firstinspires.ftc.teamcode.opmodes.behaviortele;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd2.behavior.EndCondition;
import com.rmsftc.cmd2.command.CommandBase;
import com.rmsftc.cmd2.frp.Stream;
import com.rmsftc.cmd2.frp.Streams;
import com.rmsftc.cmd2.requirements.Subsystem;
import com.rmsftc.cmd2.requirements.Token;
import com.rmsftc.cmd2.scheduler.InstanceHolder;
import com.rmsftc.cmd2.scheduler.StreamScheduler;
import com.rmsftc.cmd2.trigger.Trigger;
import com.rmsftc.ftc.ArchitecturalOpMode;
import com.rmsftc.ftc.ArchitectureConverter;
import com.rmsftc.ftc.GamepadStreamTriggers;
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
 * Cmd2 TeleOp alongside MainTeleOp and cmd1 CommandTeleOp.
 * Subsystems own default commands; the manager tick executes the
 * cmd2 singleton before onLoop, so drive resumes automatically
 * when park ends.
 *
 * <p>A fresh StreamScheduler is installed as the singleton in
 * onInit, before any stream trigger is created, and replaced with
 * an empty one on cleanup: BA 1.1.0 never clears the singleton's
 * trigger/subsystem registries, so bindings would otherwise leak
 * into the next OpMode.
 *
 * <p>Self-contained: bindings and behavior are the nested
 * {@link StreamTeleOpCommands} and {@link TeleOpLogic} below;
 * CommandTeleOp carries its own copies. (planners.Constants is
 * imported for the logic; pedro Constants is fully qualified in
 * the annotations to avoid the name clash.)
 */
@Disabled
@TeleOp(name = CompTeleNames.STREAM_TWO_DRIVERS, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
public class StreamTeleOp extends ArchitecturalOpMode {

    private Robot robot;
    private StreamTeleOpCommands commands;
    private StreamScheduler scheduler;
    private boolean cleanedUp;

    protected boolean oneController = false;

    @Override
    protected void onInit() {
        robot = createRobot();
        robot.debug = true;
        robot.setManualBrake(false);
        robot.setSmartIntakeControl(true);
        robot.setSmartShooterControl(false);
        DashboardVars.upload(MainTeleOp.AUTO_FIRE_HEADING_TOLERANCE_DEGREES);
        scheduler = new StreamScheduler();
        InstanceHolder.setSchedulerInstance(scheduler);
        GamepadStreamTriggers primary = gamepad1StreamTriggers();
        commands = StreamTeleOpCommands.install(robot, gamepad1,
                oneController ? gamepad1 : gamepad2,
                primary,
                oneController ? primary : gamepad2StreamTriggers(),
                oneController, scheduler);
    }

    protected Robot createRobot() {
        return new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.TELEOP, OpModeStorage.pose.get());
    }

    @Override
    protected void onStart() {
        OpModeStorage.beginTeleOp();
        robot.start();
        // Defaults queue themselves on the first scheduler execute.
    }

    @Override
    protected void onLoop() {
        if (cleanedUp) return;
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
                if (scheduler != null) scheduler.cancelAll();
                InstanceHolder.setSchedulerInstance(new StreamScheduler());
                robot.setSmartIntakeControl(false);
                robot.setSmartShooterControl(false);
                robot.setTeleOpDrive = false;
                try {
                    if (commands != null) commands.cancelParking();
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

    @TeleOp(name = CompTeleNames.STREAM_ONE_DRIVER, group = org.firstinspires.ftc.teamcode.pedro.Constants.COMPETITION_GROUP)
    public static class StreamTeleOneController extends StreamTeleOp {
        public StreamTeleOneController() {
            this.oneController = true;
        }
    }

    /**
     * Cmd2 TeleOp bindings: subsystems own default commands, so park or
     * eject interrupts a default and the scheduler resumes it when the
     * interrupting command ends. Behavior lives in {@link TeleOpLogic}
     * below, in this file.
     *
     * <p>Park is the architecture-converter bridge: a cmd1 command
     * converted to a stream requiring the drive subsystem. Intake (X)
     * and shooter (A) toggles edge-detect inside their defaults, because
     * a trigger-scheduled runOnce lands after the default in the press
     * tick; edge-detecting makes both same-tick.
     */
    static final class StreamTeleOpCommands {

        private static final class TeleOpSubsystem extends Subsystem {
            TeleOpSubsystem(String name) { super(name); }
        }

        /** Rising-edge detector for a held button level. */
        private static final class Edge {
            private boolean previous;
            boolean rising(boolean level) {
                boolean rose = level && !previous;
                previous = level;
                return rose;
            }
        }

        private final TeleOpLogic logic;
        private final StreamScheduler scheduler;
        private final TeleOpSubsystem drive;
        private final TeleOpSubsystem intakeSubsystem;
        private final TeleOpSubsystem deployerSubsystem;
        private final Stream<Boolean> parkStream;
        private final Edge intakeToggle = new Edge();
        private final Edge shooterToggle = new Edge();
        final TeleOpLogic.State state;

        private StreamTeleOpCommands(Robot robot, Gamepad primary, Gamepad secondary,
                                     StreamScheduler scheduler) {
            this.logic = new TeleOpLogic(robot, primary, secondary);
            this.state = logic.state;
            this.scheduler = scheduler;
            this.drive = subsystem("drive", () -> logic.driveLoop(this::cancelParking));
            // Converter bridge: cmd1 park -> stream requiring drive.
            this.parkStream = ArchitectureConverter.toStream(new ParkCommand(), drive);
            this.intakeSubsystem = subsystem("intake", this::intakeLoop);
            subsystem("outtake", this::outtakeLoop);
            this.deployerSubsystem = subsystem("deployer", null);
            subsystem("parkWatch",
                    () -> logic.parkWatchLoop(parkScheduled(), () -> scheduler.schedule(parkStream)));
        }

        private TeleOpSubsystem subsystem(String name, Runnable loop) {
            TeleOpSubsystem subsystem = new TeleOpSubsystem(name);
            subsystem.setDefaultCommand(loop == null
                    ? Streams.idle(subsystem).withName(name + "Default")
                    : Streams.run(loop, subsystem).withName(name + "Default"));
            scheduler.registerSubsystem(subsystem);
            return subsystem;
        }

        /**
         * Creates the subsystems/defaults and installs every binding.
         * The caller must install {@code scheduler} as the cmd2 singleton
         * before creating the gamepad stream triggers: cmd2 triggers
         * auto-register with Scheduler.getInstance() at construction.
         */
        public static StreamTeleOpCommands install(Robot robot, Gamepad primary, Gamepad secondary,
                                                   GamepadStreamTriggers primaryTriggers,
                                                   GamepadStreamTriggers secondaryTriggers,
                                                   boolean oneController, StreamScheduler scheduler) {
            StreamTeleOpCommands commands =
                    new StreamTeleOpCommands(robot, primary, secondary, scheduler);
            commands.bind(primaryTriggers, secondaryTriggers, oneController);
            return commands;
        }

        private void bind(GamepadStreamTriggers primary, GamepadStreamTriggers secondary,
                          boolean oneController) {
            Robot robot = logic.robot;
            secondary.getBack().whileTrueFresh(EjectCommand::new);
            secondary.getStart().toggleOnTrueFresh(() -> Streams.startEnd(
                    () -> logic.setDeployed(true), () -> logic.setDeployed(false),
                    deployerSubsystem));
            hold(secondary.getY(), v -> state.alignHeld = v, "align");
            hold(secondary.getB(), v -> state.panicHeld = v, "panic");
            hold(secondary.getLeftStickButton(), v -> state.reverseHeld = v, "reverse");
            double threshold = Constants.TeleOp.Controls.TRIGGER_THRESHOLD;
            hold(secondary.rightTrigger(threshold), v -> state.fastHeld = v, "fast");
            hold(secondary.leftTrigger(threshold), v -> state.slowHeld = v, "slow");
            secondary.getDpadRight().whileTrueFresh(() ->
                    Streams.run(robot::reZeroGarden, Token.of("rezero"))
                            .beforeStarting(robot.lights::onReZero));
            secondary.getDpadLeft().whileTrueFresh(() ->
                    Streams.run(robot::reZeroCornerNextToLoadingZone, Token.of("rezero"))
                            .beforeStarting(robot.lights::onReZero));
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

        private static void hold(Trigger trigger, Consumer<Boolean> flag, String token) {
            trigger.whileTrueFresh(() -> Streams.startEnd(
                    () -> flag.accept(true), () -> flag.accept(false), Token.of(token)));
        }

        private static void press(Trigger trigger, Runnable action) {
            trigger.onTrue(Streams.runOnce(action));
        }

        public boolean parkScheduled() {
            return scheduler.ownerOf(drive) == parkStream;
        }

        public boolean driveScheduled() {
            return scheduler.ownerOf(drive) == drive.getDefaultCommand();
        }

        private void requestManualPark() {
            if (logic.requestManualPark()) scheduler.schedule(parkStream);
        }

        void cancelParking() {
            scheduler.cancel(parkStream);
            logic.cancelParkState();
        }

        /** Intake default: X edge toggles desired state, applied same tick. */
        private void intakeLoop() {
            if (intakeToggle.rising(logic.secondary.x)) logic.flipIntakeDesired();
            logic.robot.setSmartIntakeControl(state.intakeDesired);
            if (!state.intakeDesired) logic.robot.intake.stop();
        }

        /** Outtake default: A edge toggles keep-on first (same tick). */
        private void outtakeLoop() {
            if (shooterToggle.rising(logic.secondary.a)) {
                state.keepShooterOn = !state.keepShooterOn;
            }
            logic.outtakeLoop();
        }

        /** Eject while held; interrupts intake default, restores on release. */
        private final class EjectCommand extends CommandBase<EjectCommand> {
            EjectCommand() {
                super("StreamEject");
                addRequirements(intakeSubsystem);
            }

            @Override public void initialize() {
                state.ejectHeld = true;
                logic.robot.intakeEject();
                logic.robot.lights.onEjectStart();
            }

            @Override protected void loop() {
                // Toggle mid-eject flips desired only; the intake default
                // restores from desired on release.
                if (intakeToggle.rising(logic.secondary.x)) logic.flipIntakeDesired();
            }

            @Override public boolean done() { return false; }

            @Override public void end(EndCondition condition) {
                state.ejectHeld = false;
                logic.robot.restoreIntake(state.intakeDesired
                        ? Intake.Mode.FULL_POWER : Intake.Mode.IDLE);
                logic.robot.setSmartIntakeControl(state.intakeDesired);
            }
        }

        /** Cmd1 park command, converted to a stream requiring drive. */
        private final class ParkCommand extends Command {
            private boolean done;

            ParkCommand() { setName("StreamParkCmd1"); }

            @Override public void start() { done = false; }
            @Override public boolean isRunning() { return !done; }
            @Override public void end(com.rmsftc.cmd1.EndCondition condition) { }
            @Override public void loop() { done = logic.parkLoop(StreamTeleOpCommands.this::cancelParking); }
        }
    }

    /**
     * TeleOp behavior for the cmd2 bindings in this file: drive,
     * outtake arbitration, and park logic; the command layer only
     * schedules these loops and supplies its own park schedule/cancel
     * actions. Held-button levels are read live from the pads, giving
     * same-tick sampling regardless of scheduler execution order.
     *
     * <p>CommandTeleOp carries an identical copy of this class so each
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
