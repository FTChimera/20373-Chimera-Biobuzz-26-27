package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd1.cmd.Commands;
import com.rmsftc.cmd1.scheduler.IScheduler;
import com.rmsftc.cmd1.trigger.Trigger;
import com.rmsftc.ftc.GamepadTriggers;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.planners.Constants;

import java.util.function.Consumer;

/**
 * Cmd1 TeleOp bindings: gamepad presses schedule commands, the
 * scheduler executes them. Behavior lives in {@link TeleOpLogic},
 * shared with the cmd2 {@link StreamTeleOpCommands}.
 *
 * <p>Requirement tokens are the conflict model: drive and park both
 * require the follower; eject requires the intake. Held overrides
 * (align/panic/reverse/feed) are flag commands with distinct tokens
 * so they can coexist; the perpetual outtake command arbitrates
 * them with MainTeleOp's exact priority, because cancelling a held
 * override would lose it when the higher-priority button is
 * released first.
 */
public final class TeleOpCommands {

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
