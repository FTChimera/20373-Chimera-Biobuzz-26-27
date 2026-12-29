package org.firstinspires.ftc.teamcode.robotDev.vision;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.rmsftc.utils.DriveVector;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.util.game.BallDetection;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController;
import org.firstinspires.ftc.teamcode.util.game.IntakeBallPath;

import java.util.List;
import java.util.Locale;

/**
 * Automated ball detection + intake path test, rebuilt 2026-12-23
 * after Shlok's robot test of the strafe version: no strafing, no
 * manual turn servo — the follower handles heading. {@link org.firstinspires.ftc.teamcode.util.game.IntakeBallPath}
 * (ported from the old branch) plans one path through the most
 * yellow_pollen balls; the Pedro follower drives it, intake on,
 * deployer UP (down pushes balls away, flower only), and the test
 * stops when the follower reaches the end pose. No pollen passing
 * IntakeBallPath's gates: sit still.
 *
 * <p>B aborts, A resets for another run. Shooter never spins,
 * transfer never feeds.
 *
 * <p>Driving is locked by default. Measure the camera mount or set
 * AREA_DISTANCE_SCALE = distanceInches * sqrt(areaPercent/100), verify
 * ranging previews at multiple known distances, then confirm DISTANCE_CALIBRATED
 * and press A. Zero lens height disables ty ranging; zero area scale
 * disables area ranging. Defaults allow one ball, 2–12 in forward,
 * at most 3 in lateral, and a 5-second timeout. These are test limits,
 * not a measured calibration or a follower speed limit.
 *
 * <p>Pipeline note (detector moved to pipeline 0, 2026-12-28): the
 * detector model lives in pipeline 0, the boot-default slot, so active
 * should read 0/0. Vision still issues the switch at start and retries
 * /pipeline-switch?index=0 every 750 ms while active != desired — the
 * endpoint itself sets user-switching (ignoreNT) mode in the web UI —
 * but only up to Vision.PIPELINE_SWITCH_MAX_ATTEMPTS, then it stops
 * POSTing (the uncapped retry was TeleOp loop lag), so after the cap a
 * manual web switch sticks and the toggle no longer re-enables itself.
 * Telemetry shows attempts/lastPost/capped; see
 * Vision.ensureDetectorPipeline.
 */
@Config
@Utility(name = "Ball Follow Test",
        description = "IntakeBallPath through most yellow_pollen, follower drives, deployer up. B aborts, A resets.")
public class BallFollowTestOpMode extends LinearOpMode {
    /** Confirm only after measured ranging calibration. A resets the safety latch. */
    public static boolean DISTANCE_CALIBRATED = false;
    public static int NUM_BALLS = 1;
    /** 0 = unmeasured; do not substitute a guessed smaller scale. */
    public static double AREA_DISTANCE_SCALE = 0.0;
    /** Percent of frame; the captured real detection was about 0.0267%. */
    public static double MIN_TARGET_AREA_PERCENT = 0.01;
    public static double MIN_CONFIDENCE = 0.70;
    public static double MIN_FORWARD_DISTANCE_INCHES = 2.0;
    public static double MAX_FORWARD_DISTANCE_INCHES = 12.0;
    public static double MAX_LATERAL_OFFSET_INCHES = 3.0;
    /** 0 = unmeasured, area fallback only. */
    public static double LENS_HEIGHT_INCHES = 0.0;
    public static double MOUNT_ANGLE_DEGREES = 0.0;
    /** Distance to end pose (in) that counts as reached. */
    public static double REACHED_TOLERANCE_INCHES = 1.0;
    public static double TIMEOUT_SECONDS = 5.0;
    /** Intake run-on after reaching the pose, seconds. */
    public static double INTAKE_HOLD_AFTER_STOP_SECONDS = 0.25;

    private Robot robot;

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

        telemetry.addLine("Ball Follow Test: IntakeBallPath through most yellow_pollen.");
        telemetry.addLine("Deployer UP. B: abort. A: reset.");
        telemetry.addLine("Pipeline must read active/desired "
                + robot.vision.getDesiredPipelineIndex() + "/"
                + robot.vision.getDesiredPipelineIndex()
                + " before it can see balls.");
        telemetry.addLine("Driving locked until measured distance calibration is confirmed.");
        telemetry.update();

        waitForStart();
        robot.start();
        robot.intake.setDeployed(false);
        robot.shooter.setVelocity(0, 0);
        robot.transfer.stop();

        BallFollowController.Config config = new BallFollowController.Config();
        config.targetLabel = Vision.POLLEN_CLASS;
        BallFollowController controller = new BallFollowController(config);
        ElapsedTime clock = new ElapsedTime();
        double stoppedAtSeconds = Double.NaN;

        try {
            while (opModeIsActive()) {
                if (gamepad1.aWasPressed()) {
                    controller.reset();
                    robot.breakFollowing();
                    clock.reset();
                    stoppedAtSeconds = Double.NaN;
                }
                copyTunables(config);

                List<BallDetection> detections = robot.vision.getBallDetections();
                boolean followerBusy = robot.follower.following();
                double distanceToEnd = robot.follower.distanceToEndpoint();
                BallFollowController.Output out = controller.update(
                        detections, robot.follower.localizer.pose(),
                        clock.seconds(), gamepad1.b,
                        followerBusy, distanceToEnd);

                if (out.startPath != null) {
                    robot.follower.follow(out.startPath);
                }
                if (out.state == BallFollowController.State.STOPPED) {
                    robot.breakFollowing();
                }
                if (out.state != BallFollowController.State.FOLLOWING) {
                    robot.setTeleOpDrive(new DriveVector(0.0, 0.0, 0.0), false, false);
                }

                // Deployer up always: down pushes balls away (flower only).
                robot.intake.setDeployed(!out.deployerUp);

                if (out.state == BallFollowController.State.STOPPED
                        && Double.isNaN(stoppedAtSeconds)) {
                    stoppedAtSeconds = clock.seconds();
                }
                boolean intakeHoldExpired = !Double.isNaN(stoppedAtSeconds)
                        && clock.seconds() - stoppedAtSeconds
                                >= INTAKE_HOLD_AFTER_STOP_SECONDS;
                if (out.intakeOn && !intakeHoldExpired) {
                    robot.intake.setFullPower();
                } else {
                    robot.intake.stop();
                }

                telemetry.addData("State", out.state
                        + (out.stopReason == BallFollowController.StopReason.NONE
                                ? "" : " (" + out.stopReason + ")"));
                telemetry.addData("Pipeline (active/desired)",
                        robot.vision.getActivePipelineIndex() + "/"
                                + robot.vision.getDesiredPipelineIndex());
                telemetry.addData("Pipeline switch", robot.vision.getPipelineSwitchState()
                        + " attempts=" + robot.vision.getPipelineSwitchAttempts()
                        + " (POSTs cap out; then manual web switch sticks)");
                telemetry.addData("Detections", out.detectionCount);
                if (!detections.isEmpty()) {
                    BallDetection first = detections.get(0);
                    telemetry.addData("First detection", first);
                    telemetry.addData("Range preview (in; NaN = uncalibrated)", "%.2f",
                            IntakeBallPath.estimateForwardDistanceInches(
                                    first.targetYDegrees, first.targetAreaPercent / 100.0,
                                    config.path));
                }
                telemetry.addData("Distance calibration", DISTANCE_CALIBRATED ? "confirmed" : "LOCKED");
                telemetry.addData("Planning", out.planningStatus);
                telemetry.addData("Planned balls", out.plannedBalls);
                telemetry.addData("End pose", out.endPose == null ? "none"
                        : String.format(Locale.US, "(%.1f, %.1f)",
                                out.endPose.x(), out.endPose.y()));
                telemetry.addData("Distance to end (in)", "%.1f", distanceToEnd);
                telemetry.addData("Intake", out.intakeOn && !intakeHoldExpired ? "on" : "off");
                telemetry.addData("Deployer", out.deployerUp ? "up" : "down");
                telemetry.addData("Elapsed (s)", "%.1f / %.0f",
                        clock.seconds(), TIMEOUT_SECONDS);
                telemetry.update();

                robot.update();
            }
        } finally {
            robot.stopEverything();
        }
    }

    private void copyTunables(BallFollowController.Config config) {
        if (!Double.isFinite(INTAKE_HOLD_AFTER_STOP_SECONDS) || INTAKE_HOLD_AFTER_STOP_SECONDS < 0) {
            throw new IllegalArgumentException("Intake run-on must be finite and nonnegative");
        }
        config.reachedToleranceInches = REACHED_TOLERANCE_INCHES;
        config.timeoutSeconds = TIMEOUT_SECONDS;
        config.path.numBalls = NUM_BALLS;
        config.path.distanceCalibrated = DISTANCE_CALIBRATED;
        config.path.areaDistanceScale = AREA_DISTANCE_SCALE;
        config.path.minTargetArea = MIN_TARGET_AREA_PERCENT / 100.0;
        config.path.minConfidence = MIN_CONFIDENCE;
        config.path.minForwardDistanceInches = MIN_FORWARD_DISTANCE_INCHES;
        config.path.maxForwardDistanceInches = MAX_FORWARD_DISTANCE_INCHES;
        config.path.maxLateralOffsetInches = MAX_LATERAL_OFFSET_INCHES;
        config.path.lensHeightInches = LENS_HEIGHT_INCHES;
        config.path.mountAngleDegrees = MOUNT_ANGLE_DEGREES;
    }
}
