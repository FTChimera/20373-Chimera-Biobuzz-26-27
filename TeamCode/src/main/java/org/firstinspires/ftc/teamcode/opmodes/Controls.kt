package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.hardware.Gamepad
import com.rmsftc.cmd1.cmd.Commands
import com.rmsftc.cmd1.trigger.Trigger
import com.rmsftc.ftc.GamepadTriggers
import org.firstinspires.ftc.teamcode.planners.Constants

/**
 * TeleOp bindings over BA cmd1 [GamepadTriggers].
 *
 * The manager ticks the scheduler (polling triggers and running the
 * binding commands) before MainTeleOp.onLoop, so each binding only
 * records state here; MainTeleOp's loops consume [ButtonState] exactly
 * as they consumed FancyButton before, then call [clearEdges] at the
 * end of the loop. Edge flags therefore live for exactly one onLoop.
 *
 * Toggle state is output state, not raw input: [ButtonState.risingEdge]
 * fires on the press that flips the toggle on, fallingEdge on the press
 * that flips it off. Initial toggle values match the mechanisms' init
 * state (intake on, deployer stowed, shooter off) with no edge, so the
 * first press acts instead of being swallowed.
 */
class Controls(
    var gamepad1: Gamepad,
    var gamepad2: Gamepad,
    val oneController: Boolean,
    primaryTriggers: GamepadTriggers,
    secondaryTriggers: GamepadTriggers
) {

    /** One binding's output state for MainTeleOp to poll. */
    class ButtonState(initialPressed: Boolean = false) {
        private var pressed = initialPressed
        private var rising = false
        private var falling = false

        fun isPressed(): Boolean = pressed
        fun risingEdge(): Boolean = rising
        fun fallingEdge(): Boolean = falling

        internal fun setPressed(value: Boolean) {
            if (value == pressed) return
            pressed = value
            if (value) rising = true else falling = true
        }

        internal fun toggle() = setPressed(!pressed)

        internal fun clearEdges() {
            rising = false
            falling = false
        }
    }

    private val states = mutableListOf<ButtonState>()

    private fun normal(trigger: Trigger): ButtonState {
        val state = ButtonState()
        states += state
        trigger.onTrue(Commands.runOnce(Runnable { state.setPressed(true) }))
        trigger.onFalse(Commands.runOnce(Runnable { state.setPressed(false) }))
        return state
    }

    private fun toggle(trigger: Trigger, initialPressed: Boolean): ButtonState {
        val state = ButtonState(initialPressed)
        states += state
        trigger.onTrue(Commands.runOnce(Runnable { state.toggle() }))
        return state
    }

    // Starts pressed: MainTeleOp enables smart intake at init, so the
    // toggle must reflect that or the first press is swallowed (it would
    // "turn on" what is already on) and the intake takes two presses
    // to stop.
    private val intakeControlButton = toggle(secondaryTriggers.x, initialPressed = true)
    fun intakeControl(): ButtonState = intakeControlButton

    private val intakeEjectButton = normal(secondaryTriggers.back)
    fun intakeEject(): ButtonState = intakeEjectButton

    private val moveToParkZoneButton = normal(primaryTriggers.dpadUp)
    fun moveToParkZone(): ButtonState = moveToParkZoneButton

    private val stopParkButton = normal(primaryTriggers.dpadDown)
    fun stopPark(): ButtonState = stopParkButton

    private val reZeroGardenButton = normal(secondaryTriggers.dpadRight)
    fun reZeroGarden(): ButtonState = reZeroGardenButton

    private val reZeroLoadingButton = normal(secondaryTriggers.dpadLeft)
    fun reZeroLoading(): ButtonState = reZeroLoadingButton

    // Deployable intake ramp. Starts stowed, matching Intake's init state.
    private val deployerButton = toggle(secondaryTriggers.start, initialPressed = false)
    fun deployer(): ButtonState = deployerButton

    // GamepadTriggers analog threshold is strict (>); the old
    // FancyButton supplier used >=. At exactly 0.5 the feed now waits
    // for any further squeeze — no practical difference on an analog
    // trigger, noted for parity.
    private val runTransferFastButton =
        normal(secondaryTriggers.rightTrigger(Constants.TeleOp.Controls.TRIGGER_THRESHOLD))
    fun runTransferFast(): ButtonState = runTransferFastButton

    private val runTransferSlowButton =
        normal(secondaryTriggers.leftTrigger(Constants.TeleOp.Controls.TRIGGER_THRESHOLD))
    fun runTransferSlow(): ButtonState = runTransferSlowButton

    private val panicShootButton = normal(secondaryTriggers.b)
    fun panicShoot(): ButtonState = panicShootButton

    private val autoAlignAndStartShootButton = normal(secondaryTriggers.y)
    fun autoAlignAndStartShoot(): ButtonState = autoAlignAndStartShootButton

    private val keepShooterOnButton = toggle(secondaryTriggers.a, initialPressed = false)
    fun keepShooterOn(): ButtonState = keepShooterOnButton

    // Reverse the outtake to clear a jammed ball. Left stick button is
    // free in both one- and two-controller modes (dpad up/down are park
    // on the primary gamepad, which is also the secondary in
    // one-controller mode).
    private val reverseOuttakeButton = normal(secondaryTriggers.leftStickButton)
    fun reverseOuttake(): ButtonState = reverseOuttakeButton

    // Live driver trims. Secondary dpad up/down are free in
    // two-controller mode (dpad left/right are the re-zeros); in
    // one-controller mode the secondary IS the primary, where dpad
    // up/down are park — so speed trim is not bound there rather than
    // stealing park. Heading trim uses the bumpers (free in both
    // modes, left/right matches the aim direction), and right stick
    // button resets both trims.
    private val speedTrimUpButton =
        if (oneController) ButtonState().also { states += it }
        else normal(secondaryTriggers.dpadUp)
    fun speedTrimUp(): ButtonState = speedTrimUpButton

    private val speedTrimDownButton =
        if (oneController) ButtonState().also { states += it }
        else normal(secondaryTriggers.dpadDown)
    fun speedTrimDown(): ButtonState = speedTrimDownButton

    private val headingTrimLeftButton = normal(secondaryTriggers.leftBumper)
    fun headingTrimLeft(): ButtonState = headingTrimLeftButton

    private val headingTrimRightButton = normal(secondaryTriggers.rightBumper)
    fun headingTrimRight(): ButtonState = headingTrimRightButton

    private val trimResetButton = normal(secondaryTriggers.rightStickButton)
    fun trimReset(): ButtonState = trimResetButton

    fun primary(): Gamepad = gamepad1

    fun secondary(): Gamepad {
        return if (oneController) gamepad1 else gamepad2
    }

    /** Clears one-loop edge flags. MainTeleOp calls this after its loops. */
    fun clearEdges() {
        states.forEach { it.clearEdges() }
    }
}
