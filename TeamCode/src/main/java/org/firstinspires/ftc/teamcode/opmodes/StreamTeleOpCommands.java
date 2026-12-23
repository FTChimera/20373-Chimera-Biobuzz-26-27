package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd2.behavior.EndCondition;
import com.rmsftc.cmd2.command.CommandBase;
import com.rmsftc.cmd2.frp.Stream;
import com.rmsftc.cmd2.frp.Streams;
import com.rmsftc.cmd2.requirements.Subsystem;
import com.rmsftc.cmd2.requirements.Token;
import com.rmsftc.cmd2.scheduler.StreamScheduler;
import com.rmsftc.cmd2.trigger.Trigger;
import com.rmsftc.ftc.ArchitectureConverter;
import com.rmsftc.ftc.GamepadStreamTriggers;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;

import java.util.function.Consumer;

/**
 * Cmd2 TeleOp bindings: subsystems own default commands, so park or
 * eject interrupts a default and the scheduler resumes it when the
 * interrupting command ends. Behavior lives in {@link TeleOpLogic},
 * shared with the cmd1 {@link TeleOpCommands}.
 *
 * <p>Park is the architecture-converter bridge: a cmd1 command
 * converted to a stream requiring the drive subsystem. Intake (X)
 * and shooter (A) toggles edge-detect inside their defaults, because
 * a trigger-scheduled runOnce lands after the default in the press
 * tick; edge-detecting makes both same-tick.
 */
public final class StreamTeleOpCommands {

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
