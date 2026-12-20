package org.firstinspires.ftc.teamcode.robotDev.shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.util.shotcalc.SotmTuning;
import com.rmsftc.utils.DriveVector;
import com.rmsftc.utils.RobotMode;

import java.util.Locale;

/**
 * Shoot-on-the-move calibration drill. Same Robot/aimer/shooter paths as
 * teleop — no parallel shot logic — with the tuning values live.
 *
 * <p>Drive field-centric with the left stick, turn with the right.
 * Hold Y: auto-align + smart shooter + auto-fire under the same gates
 * as teleop (up to speed, heading tolerance, heading-rate gate, table
 * range). Intake runs while Y is held so balls keep coming.
 *
 * <p>Sweep without redeploying: every {@link SotmTuning} value is on
 * FTC Dashboard, and the dpad steps the two main ones from the
 * gamepad — dpad up/down = inheritance gain ±0.05, dpad right/left =
 * release delay ±0.025 s. X toggles USE SOTM for off-vs-on cells.
 *
 * <p>Tally: each feed start counts a shot and logs its parameters
 * (gain, delay, velocity, distance) to logcat under "SotmTuning".
 * Press A for a hit, B for a miss after each shot; telemetry shows
 * shots/hits/misses and hit rate for the current cell. Pressing
 * dpad or X resets the tally for the next cell.
 *
 * <p>Procedure (cells, sweep order, what to record):
 * sotm-tuning-procedure.md in the workspace / repo docs.
 */
@Utility(name = "SOTM Tuning", description = "Shoot-on-the-move calibration: hold Y to align+fire, dpad sweeps gain/delay, A/B tally hit/miss")
public class SotmTuningOpMode extends LinearOpMode {
    private Robot robot;
    private int shots;
    private int hits;
    private int misses;
    private boolean wasFeeding;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        if (!OpModeStorage.initialized.get()) {
            OpModeStorage.resetToDefault();
        }
        robot = new Robot(telemetry, hardwareMap, OpModeStorage.allianceColor.get(),
                RobotMode.TELEOP, OpModeStorage.pose.get());
        robot.debug = false;
        robot.setSmartIntakeControl(false);
        robot.setSmartShooterControl(false);
        SotmTuning.uploadAll();

        telemetry.addLine("Hold Y: auto-align + auto-fire. Left stick drive, right stick turn.");
        telemetry.addLine("Dpad up/down: gain +/-0.05. Dpad right/left: delay +/-0.025s. X: toggle USE SOTM.");
        telemetry.addLine("A: hit. B: miss. Dpad/X resets the tally for the next cell.");
        telemetry.addData("USE SOTM", Shooter.useSotm.get());
        telemetry.update();

        waitForStart();
        robot.start();

        while (opModeIsActive()) {
            boolean aligning = gamepad1.y;
            DriveVector drive = new DriveVector(
                    -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
            if (aligning) {
                drive.scale(SotmTuning.DRIVE_SPEED_CAP_WHILE_ALIGNING.get());
            }
            robot.setTeleOpDrive(drive, true, false);
            if (aligning) robot.setAutoAlign();

            robot.setSmartShooterControl(aligning);
            if (!aligning) robot.shooter.setVelocity(0, 0);

            boolean headingReady = Math.abs(Math.atan2(
                    Math.sin(robot.aimHeading() - robot.predictedHeadingAtRelease()),
                    Math.cos(robot.aimHeading() - robot.predictedHeadingAtRelease()))) <= Math.toRadians(3.0);
            boolean headingRateReady = Math.abs(Math.toDegrees(robot.getSotmVelocity().omega))
                    <= SotmTuning.HEADING_RATE_GATE_DEG_PER_SEC.get();
            boolean feeding = aligning && robot.shooter.upToSpeed()
                    && headingReady && headingRateReady;
            if (feeding) {
                robot.intake.setFullPower();
                robot.transfer.shootAll();
                if (!wasFeeding) {
                    shots++;
                    RobotLog.ii("SotmTuning", String.format(Locale.US,
                            "shot %d gain=%.3f delay=%.3f sotm=%s vel=(%.1f,%.1f) omega=%.1fdeg/s dist=%.1f",
                            shots, SotmTuning.INHERITANCE_GAIN.get(),
                            SotmTuning.RELEASE_DELAY_SEC.get(), Shooter.useSotm.get(),
                            robot.getSotmVelocity().vx, robot.getSotmVelocity().vy,
                            Math.toDegrees(robot.getSotmVelocity().omega),
                            robot.shooter.distToGoal));
                }
            } else {
                robot.intake.stop();
                robot.transfer.stop();
            }
            wasFeeding = feeding;

            if (gamepad1.dpadUpWasPressed()) stepGain(0.05);
            if (gamepad1.dpadDownWasPressed()) stepGain(-0.05);
            if (gamepad1.dpadRightWasPressed()) stepDelay(0.025);
            if (gamepad1.dpadLeftWasPressed()) stepDelay(-0.025);
            if (gamepad1.xWasPressed()) {
                Shooter.useSotm.set(!Shooter.useSotm.get());
                resetTally();
            }
            if (gamepad1.aWasPressed()) hits++;
            if (gamepad1.bWasPressed()) misses++;

            telemetry.addData("USE SOTM", Shooter.useSotm.get());
            telemetry.addData("Gain / delay (s)", "%.2f / %.3f",
                    SotmTuning.INHERITANCE_GAIN.get(), SotmTuning.RELEASE_DELAY_SEC.get());
            telemetry.addData("Velocity filtered (in/s)", "%.1f, %.1f  |v|=%.1f",
                    robot.getSotmVelocity().vx, robot.getSotmVelocity().vy,
                    Math.hypot(robot.getSotmVelocity().vx, robot.getSotmVelocity().vy));
            telemetry.addData("Velocity raw (in/s)", "%.1f, %.1f",
                    robot.getVelocity().vx, robot.getVelocity().vy);
            telemetry.addData("Heading rate (deg/s)", "%.1f (gate %.0f)",
                    Math.toDegrees(robot.getSotmVelocity().omega),
                    SotmTuning.HEADING_RATE_GATE_DEG_PER_SEC.get());
            telemetry.addData("Distance to goal (in)", "%.1f", robot.shooter.distToGoal);
            telemetry.addData("Heading error now/predicted (deg)", "%.1f / %.1f",
                    Math.toDegrees(Math.atan2(
                            Math.sin(robot.aimHeading() - robot.getHeading()),
                            Math.cos(robot.aimHeading() - robot.getHeading()))),
                    Math.toDegrees(Math.atan2(
                            Math.sin(robot.aimHeading() - robot.predictedHeadingAtRelease()),
                            Math.cos(robot.aimHeading() - robot.predictedHeadingAtRelease()))));
            if (robot.autoAimerCalculator.getLastSolution() != null) {
                org.firstinspires.ftc.teamcode.util.shotcalc.SotmSolver.Solution s =
                        robot.autoAimerCalculator.getLastSolution();
                telemetry.addData("SOTM radial/tangential (in/s)", "%.1f / %.1f",
                        s.radialVelocity, s.tangentialVelocity);
                telemetry.addData("SOTM ratio / tof (s) / feasible", "%.3f / %.3f / %s",
                        s.launchSpeedRatio, s.flightTimeSec, s.feasible);
            }
            telemetry.addData("Up to speed / feeding", robot.shooter.upToSpeed() + " / " + feeding);
            telemetry.addData("Shooter", robot.shooter.getDebugString());
            int decided = hits + misses;
            telemetry.addData("Cell tally", "shots=%d hits=%d misses=%d hitRate=%s",
                    shots, hits, misses,
                    decided == 0 ? "n/a" : String.format(Locale.US, "%.0f%%", 100.0 * hits / decided));
            telemetry.update();

            robot.update();
        }

        robot.stopEverything();
    }

    private void stepGain(double step) {
        double next = Math.round((SotmTuning.INHERITANCE_GAIN.get() + step) * 100.0) / 100.0;
        SotmTuning.INHERITANCE_GAIN.set(Math.max(0.0, Math.min(1.5, next)));
        resetTally();
    }

    private void stepDelay(double step) {
        double next = Math.round((SotmTuning.RELEASE_DELAY_SEC.get() + step) * 1000.0) / 1000.0;
        SotmTuning.RELEASE_DELAY_SEC.set(Math.max(0.0, Math.min(1.0, next)));
        resetTally();
    }

    private void resetTally() {
        shots = 0;
        hits = 0;
        misses = 0;
    }
}
