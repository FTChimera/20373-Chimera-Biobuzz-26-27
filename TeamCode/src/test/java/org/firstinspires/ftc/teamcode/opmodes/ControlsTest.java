package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.rmsftc.cmd1.scheduler.Scheduler;
import com.rmsftc.ftc.GamepadTriggers;
import com.rmsftc.utils.Clock;

import org.junit.Test;

/**
 * Trigger-binding parity for Controls: toggle baselines, one-controller
 * speed-trim gating, analog feed thresholds, one-loop edge flags.
 * The scheduler tick stands in for the manager tick before onLoop;
 * clearEdges() stands in for the end of MainTeleOp.onLoop.
 */
public class ControlsTest {

    private static final class Rig {
        final Gamepad gamepad1 = new Gamepad();
        final Gamepad gamepad2 = new Gamepad();
        final Scheduler scheduler = new Scheduler(Clock.SYSTEM);
        final Controls controls;

        Rig(boolean oneController) {
            GamepadTriggers primary = new GamepadTriggers(gamepad1, scheduler, Clock.SYSTEM);
            GamepadTriggers secondary = oneController
                    ? primary
                    : new GamepadTriggers(gamepad2, scheduler, Clock.SYSTEM);
            controls = new Controls(gamepad1, gamepad2, oneController, primary, secondary);
        }

        void tick() {
            scheduler.execute();
        }

        void endLoop() {
            controls.clearEdges();
        }
    }

    @Test public void intakeToggleStartsOnAndFirstPressTurnsItOff() {
        Rig rig = new Rig(false);
        assertTrue(rig.controls.intakeControl().isPressed());
        assertFalse(rig.controls.intakeControl().risingEdge());
        assertFalse(rig.controls.intakeControl().fallingEdge());

        rig.gamepad2.x = true;
        rig.tick();
        assertFalse(rig.controls.intakeControl().isPressed());
        assertTrue(rig.controls.intakeControl().fallingEdge());
        rig.endLoop();
        assertFalse(rig.controls.intakeControl().fallingEdge());

        // Release does not flip the toggle; the next press turns it on.
        rig.gamepad2.x = false;
        rig.tick();
        assertFalse(rig.controls.intakeControl().isPressed());
        rig.endLoop();
        rig.gamepad2.x = true;
        rig.tick();
        assertTrue(rig.controls.intakeControl().isPressed());
        assertTrue(rig.controls.intakeControl().risingEdge());
    }

    @Test public void deployerAndShooterTogglesStartOff() {
        Rig rig = new Rig(false);
        assertFalse(rig.controls.deployer().isPressed());
        assertFalse(rig.controls.keepShooterOn().isPressed());

        rig.gamepad2.start = true;
        rig.gamepad2.a = true;
        rig.tick();
        assertTrue(rig.controls.deployer().isPressed());
        assertTrue(rig.controls.deployer().risingEdge());
        assertTrue(rig.controls.keepShooterOn().isPressed());
        assertTrue(rig.controls.keepShooterOn().risingEdge());
    }

    @Test public void normalBindingsTrackLevelAndEdges() {
        Rig rig = new Rig(false);
        rig.gamepad2.y = true;
        rig.tick();
        assertTrue(rig.controls.autoAlignAndStartShoot().isPressed());
        assertTrue(rig.controls.autoAlignAndStartShoot().risingEdge());
        rig.endLoop();

        // Held: level stays, edge does not repeat.
        rig.tick();
        assertTrue(rig.controls.autoAlignAndStartShoot().isPressed());
        assertFalse(rig.controls.autoAlignAndStartShoot().risingEdge());
        rig.endLoop();

        rig.gamepad2.y = false;
        rig.tick();
        assertFalse(rig.controls.autoAlignAndStartShoot().isPressed());
        assertTrue(rig.controls.autoAlignAndStartShoot().fallingEdge());
    }

    @Test public void speedTrimBoundOnlyWithTwoControllers() {
        Rig two = new Rig(false);
        two.gamepad2.dpad_up = true;
        two.tick();
        assertTrue(two.controls.speedTrimUp().risingEdge());
        assertFalse(two.controls.moveToParkZone().isPressed());

        Rig one = new Rig(true);
        one.gamepad1.dpad_up = true;
        one.tick();
        // One controller: dpad up is park, never speed trim.
        assertTrue(one.controls.moveToParkZone().risingEdge());
        assertFalse(one.controls.speedTrimUp().isPressed());
        assertFalse(one.controls.speedTrimUp().risingEdge());
    }

    @Test public void headingTrimAndResetUseSecondaryBumpersAndStick() {
        Rig rig = new Rig(false);
        rig.gamepad2.left_bumper = true;
        rig.gamepad2.right_stick_button = true;
        rig.tick();
        assertTrue(rig.controls.headingTrimLeft().risingEdge());
        assertTrue(rig.controls.trimReset().risingEdge());
        assertFalse(rig.controls.headingTrimRight().isPressed());
    }

    @Test public void analogFeedTriggersUseThreshold() {
        Rig rig = new Rig(false);
        rig.gamepad2.right_trigger = 0.4f;
        rig.tick();
        assertFalse(rig.controls.runTransferFast().isPressed());
        rig.endLoop();

        rig.gamepad2.right_trigger = 0.6f;
        rig.gamepad2.left_trigger = 0.6f;
        rig.tick();
        assertTrue(rig.controls.runTransferFast().isPressed());
        assertTrue(rig.controls.runTransferFast().risingEdge());
        assertTrue(rig.controls.runTransferSlow().isPressed());
    }

    @Test public void oneControllerSecondaryBindingsReadGamepad1() {
        Rig rig = new Rig(true);
        rig.gamepad1.b = true;
        rig.gamepad1.dpad_right = true;
        rig.tick();
        assertTrue(rig.controls.panicShoot().isPressed());
        assertTrue(rig.controls.reZeroGarden().isPressed());
    }
}
