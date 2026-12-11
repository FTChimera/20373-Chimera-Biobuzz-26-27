package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.teamcode.planners.Constants
import org.firstinspires.ftc.teamcode.util.hardware.gamepad.FancyButton
import org.firstinspires.ftc.teamcode.util.hardware.gamepad.GpFancyButton

class Controls(
    var gamepad1: Gamepad,
    var gamepad2: Gamepad,
    val oneController: Boolean
) {

    // Starts pressed: MainTeleOp enables smart intake at init, so the toggle
    // must reflect that or the first press is swallowed (it would "turn on"
    // what is already on) and the intake takes two presses to stop.
    private val intakeControlButton = GpFancyButton(FancyButton.PressType.Toggle) {
        secondary().x
    }.apply {
        setPressed(true)
    }

    fun intakeControl(): GpFancyButton = intakeControlButton

    private val intakeEjectButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().back
    }

    fun intakeEject(): GpFancyButton = intakeEjectButton

    private val moveToParkZoneButton = GpFancyButton(FancyButton.PressType.Normal) {
        primary().dpad_up
    }

    fun moveToParkZone(): GpFancyButton = moveToParkZoneButton

    private val stopParkButton = GpFancyButton(FancyButton.PressType.Normal) {
        primary().dpad_down
    }

    fun stopPark(): GpFancyButton = stopParkButton

    private val reZeroGardenButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().dpad_right
    }

    fun reZeroGarden(): GpFancyButton = reZeroGardenButton

    private val reZeroLoadingButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().dpad_left
    }

    fun reZeroLoading(): GpFancyButton = reZeroLoadingButton

    // Deployable intake ramp. Starts stowed, matching Intake's init state.
    private val deployerButton = GpFancyButton(FancyButton.PressType.Toggle) {
        secondary().start
    }.apply {
        setPressed(false)
    }

    fun deployer(): GpFancyButton = deployerButton

    private val runTransferFastButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().right_trigger>=Constants.TeleOp.Controls.TRIGGER_THRESHOLD
    }

    fun runTransferFast(): GpFancyButton = runTransferFastButton

    private val runTransferSlowButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().left_trigger>=Constants.TeleOp.Controls.TRIGGER_THRESHOLD
    }

    fun runTransferSlow(): GpFancyButton = runTransferSlowButton

    private val panicShootButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().b
    }

    fun panicShoot(): GpFancyButton = panicShootButton

    private val autoAlignAndStartShootButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().y
    }

    fun autoAlignAndStartShoot(): GpFancyButton = autoAlignAndStartShootButton

    private val keepShooterOnButton = GpFancyButton(FancyButton.PressType.Toggle) {
        secondary().a
    }.apply {
        setPressed(false)
    }

    fun keepShooterOn(): GpFancyButton = keepShooterOnButton

    // Reverse the outtake to clear a jammed ball. Left stick button is free
    // in both one- and two-controller modes (dpad up/down are park on the
    // primary gamepad, which is also the secondary in one-controller mode).
    private val reverseOuttakeButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().left_stick_button
    }

    fun reverseOuttake(): GpFancyButton = reverseOuttakeButton

    // Live driver trims. Secondary dpad up/down are free in two-controller
    // mode (dpad left/right are the re-zeros); in one-controller mode the
    // secondary IS the primary, where dpad up/down are park — so speed trim
    // is gated off there rather than stealing park. Heading trim uses the
    // bumpers (free in both modes, left/right matches the aim direction),
    // and right stick button resets both trims.
    private val speedTrimUpButton = GpFancyButton(FancyButton.PressType.Normal) {
        !oneController && secondary().dpad_up
    }

    fun speedTrimUp(): GpFancyButton = speedTrimUpButton

    private val speedTrimDownButton = GpFancyButton(FancyButton.PressType.Normal) {
        !oneController && secondary().dpad_down
    }

    fun speedTrimDown(): GpFancyButton = speedTrimDownButton

    private val headingTrimLeftButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().left_bumper
    }

    fun headingTrimLeft(): GpFancyButton = headingTrimLeftButton

    private val headingTrimRightButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().right_bumper
    }

    fun headingTrimRight(): GpFancyButton = headingTrimRightButton

    private val trimResetButton = GpFancyButton(FancyButton.PressType.Normal) {
        secondary().right_stick_button
    }

    fun trimReset(): GpFancyButton = trimResetButton

    fun primary(): Gamepad = gamepad1

    fun secondary(): Gamepad {
        return if (oneController) gamepad1 else gamepad2
    }

    fun update() {
        intakeControl().update()
        intakeEject().update()
        moveToParkZone().update()
        stopPark().update()
        reZeroGarden().update()
        reZeroLoading().update()
        deployer().update()
        runTransferFast().update()
        runTransferSlow().update()
        panicShoot().update()
        autoAlignAndStartShoot().update()
        keepShooterOn().update()
        reverseOuttake().update()
        speedTrimUp().update()
        speedTrimDown().update()
        headingTrimLeft().update()
        headingTrimRight().update()
        trimReset().update()
    }
}