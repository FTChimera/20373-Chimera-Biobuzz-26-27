package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.scheduler.Scheduler;
import com.rmsftc.ftc.GamepadTriggers;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.Clock;
import com.rmsftc.utils.RobotMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.opmodes.behaviortele.CommandTeleOp;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

/**
 * CommandTeleOp binding/scheduling parity: presses schedule commands,
 * the scheduler executes them, requirement conflicts interrupt drive
 * for park and intake for eject. The rig robot is real; only the
 * electrical/odometry boundaries are fake.
 */
public class CommandTeleOpTest {

    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    private final class Rig implements AutoCloseable {
        final RobotTestRig rig = new RobotTestRig(simulation.clock);
        final Robot robot;
        final Gamepad gamepad1 = new Gamepad();
        final Gamepad gamepad2 = new Gamepad();
        final Scheduler scheduler = new Scheduler(Clock.SYSTEM);
        final CommandTeleOp.TeleOpCommands commands;

        Rig(boolean oneController) {
            robot = rig.createRobot(new RecordingTelemetry(), AllianceColor.RED,
                    RobotMode.TELEOP, new Pose(40, 10, Math.toRadians(65)));
            robot.setManualBrake(false);
            robot.setSmartIntakeControl(true);
            robot.setSmartShooterControl(false);
            GamepadTriggers primary = new GamepadTriggers(gamepad1, scheduler, Clock.SYSTEM);
            GamepadTriggers secondary = oneController
                    ? primary
                    : new GamepadTriggers(gamepad2, scheduler, Clock.SYSTEM);
            commands = CommandTeleOp.TeleOpCommands.install(robot, gamepad1, oneController ? gamepad1 : gamepad2, primary, secondary,
                    oneController, scheduler);
            robot.start();
            commands.scheduleDefaults();
        }

        /** One manager tick + onLoop, as ArchitecturalOpMode runs them. */
        void tick() {
            scheduler.execute();
            commands.ensureDriveScheduled();
            rig.advance(0.02);
            simulation.clock.add(20_000_000);
            robot.update();
        }

        @Override public void close() { rig.close(); }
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

    @Test public void ejectInterruptsIntakeAndRestoresItOnRelease() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            rig.gamepad2.back = true;
            rig.tick();
            assertEquals(Intake.Mode.EJECTING, rig.robot.intake.mode());
            assertEquals(Transfer.Mode.REVERSE_EJECT, rig.robot.transfer.mode());

            rig.gamepad2.back = false;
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

    @Test public void panicAndReverseOverrideSmartShooter() {
        try (Rig rig = new Rig(false)) {
            rig.tick();
            rig.gamepad2.a = true;
            rig.tick();
            // Toggle runOnce executes after the outtake loop in the
            // press tick; smart control lands the next tick.
            rig.tick();
            assertTrue(rig.robot.smartShooterControl);

            rig.gamepad2.b = true;
            rig.tick();
            assertFalse(rig.robot.smartShooterControl);
            assertEquals(Transfer.Mode.PANIC_SHOOT, rig.robot.transfer.mode());

            // Reverse wins over panic while both are held.
            rig.gamepad2.left_stick_button = true;
            rig.tick();
            assertEquals(Transfer.Mode.IDLE, rig.robot.transfer.mode());

            // Releasing reverse falls back to the still-held panic.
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

    @Test public void parkPressInterruptsDriveAndDownCancelsIt() {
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
            // Drive rescheduled by ensureDriveScheduled in tick().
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
            // One controller: dpad up is park, never speed trim.
            assertEquals(0, rig.robot.driverTrims.speedTrimPercent());
            assertTrue(rig.commands.parkScheduled());
        }
    }

    @Test public void alignHoldEnablesSmartShooterAndAutoAlignDrive() {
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
}
