package org.firstinspires.ftc.teamcode.robotDev.vision;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.util.game.BallDetection;
import org.firstinspires.ftc.teamcode.util.game.BallFollowController;
import com.rmsftc.utils.DriveVector;
import com.rmsftc.utils.RobotMode;

import java.util.List;
import java.util.Locale;

/**
 * Automated ball detection + follow test: the Limelight detector
 * (pipeline 1) finds {@code yellow_pollen}, the robot drives at the
 * largest one intake-first, strafing to centre it, intake running,
 * and stops when the ball reaches the intake.
 *
 * <p>All selection/servo/stop logic lives in
 * {@link BallFollowController}; this shell owns the Robot, gamepad,
 * telemetry, and dashboard tunables, and reuses the production
 * drive/intake paths ({@code Robot.setTeleOpDrive} robot-centric,
 * {@code intake.setFullPower/stop}) — no parallel drivetrain logic.
 * Note setTeleOpDrive also applies Constants.Robot.Drive.SCALE
 * (0.7), so MAX_DRIVE_POWER 0.4 commands at most 0.28 at the motors.
 *
 * <p>Behaviour: no qualifying ball = sit still, intake off (no
 * search spin). Tracking = intake on, forward scaled down as the
 * ball's area grows, strafe centres tx. Stop on area threshold,
 * lost-at-close, timeout, or gamepad1 B (abort, everything off).
 * After an area/lost-at-close stop the intake keeps running for
 * INTAKE_HOLD_AFTER_STOP_SECONDS so the ball finishes entering.
 * Gamepad1 A resets for another run without restarting the OpMode.
 * The shooter is never spun up and the transfer never feeds.
 *
 * <p>Before running: pipeline 1 must actually be active — telemetry
 * shows active/desired and the switch state. If it reads "stuck",
 * check the Limelight web UI ignore/user-switching toggle and close
 * UI tabs first (see Vision Test). STOP_AREA_PERCENT /
 * LOST_CLOSE_AREA_PERCENT defaults are starting points: watch the
 * target area in telemetry as a ball reaches the intake and set the
 * thresholds from that.
 */
@Config
@Utility(name = "Ball Follow Test",
        description = "Limelight yellow_pollen follow: drive intake-first at largest ball, strafe to centre, stop at intake. B aborts, A resets.")
public class BallFollowTestOpMode extends LinearOpMode {
    /** Minimum detector confidence, fraction (0.5 = 50%). Strictly greater-than. */
    public static double MIN_CONFIDENCE = 0.5;
    /** Cap on commanded forward/strafe before Robot's 0.7 drive scale. */
    public static double MAX_DRIVE_POWER = 0.4;
    /** Target area percent that counts as "at the intake": stop. Tune from telemetry. */
    public static double STOP_AREA_PERCENT = 8.0;
    /** Last-seen area percent above which losing the ball means it was taken in. */
    public static double LOST_CLOSE_AREA_PERCENT = 4.0;
    /** Seconds a close target must stay missing before lost-at-close stops. */
    public static double LOST_GRACE_SECONDS = 0.3;
    /** Strafe power per degree of tx past the deadband. */
    public static double STRAFE_GAIN_PER_DEGREE = 0.02;
    /** |tx| degrees at or below which no strafe is commanded. */
    public static double TX_DEADBAND_DEGREES = 1.5;
    /** Forward floor as a fraction of MAX_DRIVE_POWER for the final creep. */
    public static double MIN_FORWARD_FRACTION = 0.25;
    /** Self-stop this many seconds after start/reset. */
    public static double TIMEOUT_SECONDS = 20.0;
    /** Intake run-on after an area/lost-at-close stop, seconds. */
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

        telemetry.addLine("Ball Follow Test: drives at the largest yellow_pollen, intake on.");
        telemetry.addLine("B: abort (everything off). A: reset for another run.");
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
                    clock.reset();
                    stoppedAtSeconds = Double.NaN;
                }
                copyTunables(config);

                // Detections are from Robot.update()'s vision poll last
                // loop; one loop of latency, no double-polling.
                List<BallDetection> detections = robot.vision.getBallDetections();
                BallFollowController.Output out = controller.update(
                        detections, clock.seconds(), gamepad1.b);

                robot.setTeleOpDrive(
                        new DriveVector(out.forward, out.strafe, 0.0), false, false);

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
                telemetry.addData("Pipeline switch", robot.vision.getPipelineSwitchState());
                telemetry.addData("Detections", out.detectionCount);
                if (out.target != null) {
                    telemetry.addData("Target", String.format(Locale.US,
                            "%s conf=%.0f%% area=%.2f%% tx=%.1fdeg ty=%.1fdeg",
                            out.target.label, out.target.confidencePercent,
                            out.target.targetAreaPercent, out.target.targetXDegrees,
                            out.target.targetYDegrees));
                } else {
                    telemetry.addData("Target", "none");
                }
                telemetry.addData("Drive fwd/strafe", "%.2f / %.2f", out.forward, out.strafe);
                telemetry.addData("Intake", out.intakeOn && !intakeHoldExpired ? "on" : "off");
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
        config.minConfidence = MIN_CONFIDENCE;
        config.maxDrivePower = MAX_DRIVE_POWER;
        config.stopAreaPercent = STOP_AREA_PERCENT;
        config.lostCloseAreaPercent = LOST_CLOSE_AREA_PERCENT;
        config.lostGraceSeconds = LOST_GRACE_SECONDS;
        config.strafeGainPerDegree = STRAFE_GAIN_PER_DEGREE;
        config.txDeadbandDegrees = TX_DEADBAND_DEGREES;
        config.minForwardFraction = MIN_FORWARD_FRACTION;
        config.timeoutSeconds = TIMEOUT_SECONDS;
    }
}
