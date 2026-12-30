package org.firstinspires.ftc.teamcode.robotDev.subsystemTests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.planners.Constants;

/**
 * Bench test for the deployable ramp servo only.
 *
 * Commands the servo exactly as Intake.setDeployed does (base position
 * plus TRANSLATION_FACTOR), without constructing the full Intake, so the
 * intake motor never spins. Starts stowed, like the Intake constructor.
 *
 * Controls (gamepad1):
 *   A          deploy (ramp down, DEPLOYED_POSITION)
 *   B          stow (ramp up, STOWED_POSITION)
 *   dpad up    fine adjust +0.01
 *   dpad down  fine adjust -0.01
 *   dpad right fine adjust +0.001
 *   dpad left  fine adjust -0.001
 */
@Utility(name = "Deployer Test", description = "Test the deployable ramp servo: A deploy, B stow, dpad fine adjust")
public class DeployerTest extends OpMode {
    private Servo deployer;

    /** Base position before TRANSLATION_FACTOR, as in Intake.setDeployed. */
    private double commandedBase;
    private String commandedLabel;

    private boolean prevA, prevB, prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void init() {
        deployer = hardwareMap.get(Servo.class, Constants.Hardware.DEPLOYER_NAME);
        command(Constants.Intake.Deployer.STOWED_POSITION, "STOWED");
    }

    @Override
    public void loop() {
        if (gamepad1.a && !prevA) {
            command(Constants.Intake.Deployer.DEPLOYED_POSITION, "DEPLOYED");
        }
        if (gamepad1.b && !prevB) {
            command(Constants.Intake.Deployer.STOWED_POSITION, "STOWED");
        }
        if (gamepad1.dpad_up && !prevUp) fineAdjust(0.01);
        if (gamepad1.dpad_down && !prevDown) fineAdjust(-0.01);
        if (gamepad1.dpad_right && !prevRight) fineAdjust(0.001);
        if (gamepad1.dpad_left && !prevLeft) fineAdjust(-0.001);
        prevA = gamepad1.a;
        prevB = gamepad1.b;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevLeft = gamepad1.dpad_left;
        prevRight = gamepad1.dpad_right;

        telemetry.addData("Deployer commanded", commandedLabel);
        telemetry.addData("Base position", "%.4f", commandedBase);
        telemetry.addData("Servo position (base + translation)", "%.4f", deployer.getPosition());
        telemetry.addData("DEPLOYED_POSITION", "%.4f", Constants.Intake.Deployer.DEPLOYED_POSITION);
        telemetry.addData("STOWED_POSITION", "%.4f", Constants.Intake.Deployer.STOWED_POSITION);
        telemetry.addLine("A deploy | B stow | dpad up/down +-0.01 | dpad right/left +-0.001");
        telemetry.update();
    }

    private void command(double basePosition, String label) {
        commandedBase = basePosition;
        commandedLabel = label;
        deployer.setPosition(basePosition + Constants.Intake.Deployer.TRANSLATION_FACTOR);
    }

    private void fineAdjust(double delta) {
        command(commandedBase + delta, "CUSTOM");
    }
}
