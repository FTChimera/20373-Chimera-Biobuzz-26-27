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
 * <p>Calibration warning: IntakeBallPath constants are v1 unmeasured
 * values, exposed below as dashboard tunables. AREA_DISTANCE_SCALE
 * 18 was flagged ~6x too large (derived ~3.1) and MIN_TARGET_AREA
 * 15% likely rejects real balls beyond ~8 in. Watch Detections /
 * Planned balls / End pose in telemetry and calibrate: ball at known
 * distances, record area, scale = distance * sqrt(areaPercent/100);
 * set MIN_TARGET_AREA_PERCENT below the farthest working area;
 * measure LENS_HEIGHT_INCHES / MOUNT_ANGLE_DEGREES (0/0 = area-only).
 *
 * <p>Pipeline flag (2026-12-23, not fixed): init/start re-enable the
 * Limelight web UI user-pipeline-switch (ignoreNT) toggle and active
 * pipeline can sit at 0 until switched manually in the web UI;
 * disabling the toggle re-enables itself while code runs. That is
 * Vision's retry POSTing /pipeline-switch?index=1 every 750 ms while
 * active != desired — the endpoint itself sets user-switching mode.
 * Telemetry shows attempts/lastPost so the state is visible; see
 * Vision.ensureDetectorPipeline.
 */
@Config
@Utility(name = "Ball Follow Test",
        description = "IntakeBallPath through most yellow_pollen, follower drives, deployer up. B aborts, A resets.")
public class BallFollowTestOpMode extends LinearOpMode {
    /** Balls to collect in one path. */
    public static int NUM_BALLS = 4;
    /** UNMEASURED v1 value, derived estimate ~3.1. Calibrate. */
    public static double AREA_DISTANCE_SCALE = 18.0;
    /** UNMEASURED v1 gate, percent of frame. Likely far too high. */
    public static double MIN_TARGET_AREA_PERCENT = 15.0;
    public static double MIN_CONFIDENCE = 0.35;
    /** 0 = unmeasured, area fallback only. */
    public static double LENS_HEIGHT_INCHES = 0.0;
    public static double MOUNT_ANGLE_DEGREES = 0.0;
    /** Distance to end pose (in) that counts as reached. */
    public static double REACHED_TOLERANCE_INCHES = 2.0;
    public static double TIMEOUT_SECONDS = 20.0;
    /** Intake run-on after reaching the pose, seconds. */
    public static double INTAKE_HOLD_AFTER_STOP_SECONDS = 1.0;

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
        telemetry.addLine("Pipeline must read active/desired 1/1 before it can see balls.");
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
                if (out.state == BallFollowController.State.STOPPED
                        && out.stopReason == BallFollowController.StopReason.ABORT) {
                    robot.breakFollowing();
                }
                if (out.state == BallFollowController.State.SEARCHING) {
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
                        + " (user-switch toggle re-enables by design, flagged)");
                telemetry.addData("Detections", out.detectionCount);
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
        config.reachedToleranceInches = REACHED_TOLERANCE_INCHES;
        config.timeoutSeconds = TIMEOUT_SECONDS;
        config.path.numBalls = NUM_BALLS;
        config.path.areaDistanceScale = AREA_DISTANCE_SCALE;
        config.path.minTargetArea = MIN_TARGET_AREA_PERCENT / 100.0;
        config.path.minConfidence = MIN_CONFIDENCE;
        config.path.lensHeightInches = LENS_HEIGHT_INCHES;
        config.path.mountAngleDegrees = MOUNT_ANGLE_DEGREES;
    }
}
