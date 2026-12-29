package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.EndCondition;
import com.rmsftc.cmd1.cmd.Command;
import com.rmsftc.cmd2.frp.Stream;
import com.rmsftc.cmd2.frp.Streams;
import com.rmsftc.cmd2.requirements.Subsystem;
import com.rmsftc.cmd2.scheduler.InstanceHolder;
import com.rmsftc.cmd2.scheduler.StreamScheduler;
import com.rmsftc.ftc.ArchitectureConverter;
import com.rmsftc.ftc.GamepadStreamTriggers;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.opmodes.behaviortele.StreamTeleOp;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;

/**
 * StreamTeleOp parity with CommandTeleOp, plus the two cmd2-specific
 * claims: default commands resume automatically after an interrupting
 * command ends, and the architecture converter bridges a cmd1 command
 * into a cmd2 stream with lifecycle and requirements intact.
 */
public class StreamTeleOpTest {

    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    private final class Rig implements AutoCloseable {
        final RobotTestRig rig = new RobotTestRig(simulation.clock);
        final Robot robot;
        final Gamepad gamepad1 = new Gamepad();
        final Gamepad gamepad2 = new Gamepad();
        final StreamScheduler scheduler = new StreamScheduler();
        final StreamTeleOp.StreamTeleOpCommands commands;

        Rig(boolean oneController) {
            robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.TELEOP, new Pose(40, 10, Math.toRadians(65)));
            robot.setManualBrake(false);
            robot.setSmartIntakeControl(true);
            robot.setSmartShooterControl(false);
            // Triggers auto-register with the singleton: install first.
            InstanceHolder.setSchedulerInstance(scheduler);
            GamepadStreamTriggers primary = new GamepadStreamTriggers(gamepad1);
            GamepadStreamTriggers secondary = oneController
                    ? primary
                    : new GamepadStreamTriggers(gamepad2);
            commands = StreamTeleOp.StreamTeleOpCommands.install(robot, gamepad1,
                    oneController ? gamepad1 : gamepad2, primary, secondary,
                    oneController, scheduler);
            robot.start();
        }

        void tick() {
            scheduler.execute();
            rig.advance(0.02);
            simulation.clock.add(20_000_000);
            robot.update();
        }

        @Override public void close() {
            scheduler.cancelAll();
            InstanceHolder.setSchedulerInstance(new StreamScheduler());
            rig.close();
        }
    }

    @Test public void intakeStartsOnAndTogglePressTurnsItOffAndOn() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            assertTrue(rig.robot.smartIntakeControl);
            assertEquals(Intake.Mode.FULL_POWER, rig.robot.intake.mode());

            rig.gamepad2.x = true;
            rig.tick();
            assertFalse(rig.robot.smartIntakeControl);
            assertEquals(Intake.Mode.IDLE, rig.robot.intake.mode());

            rig.gamepad2.x = false;
            rig.tick();
            rig.gamepad2.x = true;
            rig.tick();
            assertTrue(rig.robot.smartIntakeControl);
            assertEquals(Intake.Mode.FULL_POWER, rig.robot.intake.mode());
        }
    }

    @Test public void ejectInterruptsIntakeDefaultAndItResumesOnRelease() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            rig.gamepad2.back = true;
            rig.tick();
            assertEquals(Intake.Mode.EJECTING, rig.robot.intake.mode());
            assertEquals(Transfer.Mode.REVERSE_EJECT, rig.robot.transfer.mode());

            rig.gamepad2.back = false;
            rig.tick();
            rig.tick();
            assertEquals(Intake.Mode.FULL_POWER, rig.robot.intake.mode());
            assertTrue(rig.robot.smartIntakeControl);
        }
    }

    @Test public void togglingIntakeOffMidEjectStaysOffAfterRelease() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            rig.gamepad2.back = true;
            rig.tick();
            assertEquals(Intake.Mode.EJECTING, rig.robot.intake.mode());

            rig.gamepad2.x = true;
            rig.tick();
            assertEquals(Intake.Mode.EJECTING, rig.robot.intake.mode());

            rig.gamepad2.back = false;
            rig.gamepad2.x = false;
            rig.tick();
            rig.tick();
            assertFalse(rig.robot.smartIntakeControl);
            assertEquals(Intake.Mode.IDLE, rig.robot.intake.mode());
        }
    }

    @Test public void deployerToggleDoesNotInterruptIntake() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            assertFalse(rig.robot.intake.isDeployed());
            rig.gamepad2.start = true;
            rig.tick();
            assertTrue(rig.robot.intake.isDeployed());
            assertEquals(Intake.Mode.FULL_POWER, rig.robot.intake.mode());

            rig.gamepad2.start = false;
            rig.tick();
            rig.gamepad2.start = true;
            rig.tick();
            assertFalse(rig.robot.intake.isDeployed());
            assertEquals(Intake.Mode.FULL_POWER, rig.robot.intake.mode());
        }
    }

    @Test public void shooterToggleLandsSameTickAndPanicReverseOverride() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            rig.gamepad2.a = true;
            rig.tick();
            // Edge-detected in the outtake default: no one-tick latency.
            assertTrue(rig.robot.smartShooterControl);

            rig.gamepad2.b = true;
            rig.tick();
            assertFalse(rig.robot.smartShooterControl);
            assertEquals(Transfer.Mode.PANIC_SHOOT, rig.robot.transfer.mode());

            rig.gamepad2.left_stick_button = true;
            rig.tick();
            assertEquals(Transfer.Mode.IDLE, rig.robot.transfer.mode());

            rig.gamepad2.left_stick_button = false;
            rig.tick();
            assertEquals(Transfer.Mode.PANIC_SHOOT, rig.robot.transfer.mode());

            rig.gamepad2.b = false;
            rig.tick();
            assertTrue(rig.robot.smartShooterControl);
        }
    }

    @Test public void slowFeedWhileLeftTriggerHeld() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            rig.gamepad2.left_trigger = 0.9f;
            rig.tick();
            assertEquals(Transfer.Mode.SLOW, rig.robot.transfer.mode());
            rig.gamepad2.left_trigger = 0f;
            rig.tick();
            assertEquals(Transfer.Mode.IDLE, rig.robot.transfer.mode());
        }
    }

    @Test public void parkInterruptsDriveDefaultAndDriveResumesAutomatically() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            assertTrue(rig.commands.driveScheduled());
            assertFalse(rig.commands.parkScheduled());

            rig.gamepad1.dpad_up = true;
            rig.tick();
            assertTrue(rig.commands.parkScheduled());
            assertFalse(rig.commands.driveScheduled());

            rig.gamepad1.dpad_up = false;
            rig.gamepad1.dpad_down = true;
            rig.tick();
            assertFalse(rig.commands.parkScheduled());
            assertTrue(rig.commands.state.automaticParkingCancelled);
            // No ensureDriveScheduled: the default resumes on its own.
            rig.tick();
            assertTrue(rig.commands.driveScheduled());
        }
    }

    @Test public void trimsStepPerPressAndSpeedTrimNeedsTwoControllers() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            rig.gamepad2.dpad_up = true;
            rig.tick();
            assertEquals(2, rig.robot.driverTrims.speedTrimPercent());
            rig.gamepad2.left_bumper = true;
            rig.tick();
            assertEquals(1, rig.robot.driverTrims.headingTrimDegrees());
            rig.gamepad2.right_stick_button = true;
            rig.tick();
            assertEquals(0, rig.robot.driverTrims.speedTrimPercent());
            assertEquals(0, rig.robot.driverTrims.headingTrimDegrees());
        }
        try (Rig rig = new Rig(true)) {
            rig.tick();
            rig.gamepad1.dpad_up = true;
            rig.tick();
            assertEquals(0, rig.robot.driverTrims.speedTrimPercent());
            assertTrue(rig.commands.parkScheduled());
        }
    }

    @Test public void alignHoldEnablesSmartShooter() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            assertFalse(rig.robot.smartShooterControl);
            rig.gamepad2.y = true;
            rig.tick();
            assertTrue(rig.robot.smartShooterControl);
            assertTrue(rig.commands.state.alignHeld);
            rig.gamepad2.y = false;
            rig.tick();
            assertFalse(rig.robot.smartShooterControl);
            assertFalse(rig.commands.state.alignHeld);
        }
    }

    /** Converter: cmd1 lifecycle + requirements survive into cmd2. */
    @Test public void architectureConverterBridgesCmd1Command() {
        StreamScheduler scheduler = new StreamScheduler();
        InstanceHolder.setSchedulerInstance(scheduler);
        try {
            Subsystem drive = new Subsystem("converterDrive") { };
            AtomicInteger defaultTicks = new AtomicInteger();
            AtomicInteger cmd1Ticks = new AtomicInteger();
            AtomicReference<EndCondition> ended = new AtomicReference<>();
            drive.setDefaultCommand(Streams.run(defaultTicks::incrementAndGet, drive));
            scheduler.registerSubsystem(drive);

            Command cmd1 = new Command() {
                @Override public void start() { }
                @Override public void loop() { cmd1Ticks.incrementAndGet(); }
                @Override public boolean isRunning() { return cmd1Ticks.get() < 3; }
                @Override public void end(EndCondition condition) { ended.set(condition); }
            };
            Stream<Boolean> converted = ArchitectureConverter.toStream(cmd1, drive);

            scheduler.execute();
            assertEquals(1, defaultTicks.get());

            scheduler.schedule(converted);
            scheduler.execute();
            assertEquals(1, cmd1Ticks.get());
            assertEquals(1, defaultTicks.get()); // default interrupted

            scheduler.execute();
            scheduler.execute();
            assertEquals(3, cmd1Ticks.get());
            assertEquals(EndCondition.NATURALLY, ended.get());

            // Default resumes automatically (one scheduler tick later).
            scheduler.execute();
            scheduler.execute();
            assertTrue(defaultTicks.get() > 1);

            // Cancel path maps to cmd1 INTERRUPTED.
            AtomicReference<EndCondition> cancelled = new AtomicReference<>();
            Command cmd1b = new Command() {
                @Override public void start() { }
                @Override public void loop() { }
                @Override public boolean isRunning() { return true; }
                @Override public void end(EndCondition condition) { cancelled.set(condition); }
            };
            Stream<Boolean> convertedB = ArchitectureConverter.toStream(cmd1b, drive);
            scheduler.schedule(convertedB);
            scheduler.execute();
            scheduler.cancel(convertedB);
            scheduler.execute();
            assertEquals(EndCondition.INTERRUPTED, cancelled.get());
        } finally {
            scheduler.cancelAll();
            InstanceHolder.setSchedulerInstance(new StreamScheduler());
        }
    }
}
