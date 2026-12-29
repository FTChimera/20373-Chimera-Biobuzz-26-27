package org.firstinspires.ftc.teamcode.robotDev.localization;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Follower;
import org.firstinspires.ftc.teamcode.planners.CommonKt;
import com.rmsftc.utils.AllianceColor;
import org.firstinspires.ftc.teamcode.util.Timer;
import org.firstinspires.ftc.teamcode.util.game.BallDetection;
import org.firstinspires.ftc.teamcode.util.game.Field;

import java.util.List;
import java.util.concurrent.TimeUnit;

@Config
@Utility(name = "Vision Test", description = "ArduCam tag + Limelight detector diagnostics")
public class VisionTest extends LinearOpMode {
    public static boolean RED_ALLIANCE = true;
    public static double DRIVE_SCALE = 0.6;
    public static boolean HOLD_STILL = false;

    @Override
    public void runOpMode() {
        AllianceColor allianceColor = RED_ALLIANCE ? AllianceColor.RED : AllianceColor.BLUE;
        CommonKt.init(allianceColor);
        Constants.PINPOINT_CONFIG.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);

        Follower follower = Constants.createFollower(hardwareMap);
        follower.localizer.setPose(org.firstinspires.ftc.teamcode.planners.Constants.StartPoses.gardenArea);
        Vision vision = new Vision(hardwareMap, allianceColor);
        Field field = new Field(allianceColor, 13.835, 17.008);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Alliance", allianceColor);
        telemetry.addLine("Drive robot while watching ArduCam tags and Limelight detector balls");
        telemetry.addLine("No relocalization: the pose below is Pinpoint only");
        telemetry.update();

        waitForStart();
        // Test OpMode: always stream the ArduCam (production demand-gates
        // it to hive lineup only).
        vision.setArducamStreamingNeeded(true);
        vision.start();
        // Vision.start() issues the pipeline switch and update() retries
        // it until active == desired; no extra switch call here.
        Timer timer = new Timer(TimeUnit.SECONDS);

        while (opModeIsActive()) {
            double dt = timer.dt(TimeUnit.SECONDS);
            if (HOLD_STILL) {
                follower.hold(follower.localizer.pose(), true);
            } else {
                follower.manual(
                        -gamepad1.left_stick_y * DRIVE_SCALE,
                        -gamepad1.left_stick_x * DRIVE_SCALE,
                        -gamepad1.right_stick_x * DRIVE_SCALE,
                        true
                );
            }
            follower.update(dt);

            vision.update();
            vision.applyInferredHiveState(field);

            telemetry.addData("Follower pose (Pinpoint)", follower.localizer.pose());
            telemetry.addData("Visible tag IDs (ArduCam)", vision.visibleTagIds());
            telemetry.addData("Any alliance tag", vision.anyAllianceFiducial());
            telemetry.addData("Best tx (deg)", vision.getBestTx(field.getHiveState()));
            telemetry.addData("Averaged tx (deg)", vision.getAveragedTx(field.getHiveState()));
            telemetry.addData("Inferred hive state", vision.getInferredHiveState());
            telemetry.addData("Field hive state", field.getHiveState());
            List<BallDetection> balls = vision.getBallDetections();
            telemetry.addData("Balls seen (Limelight pipeline "
                        + vision.getDesiredPipelineIndex() + ")", balls.size());
            for (BallDetection ball : balls) {
                telemetry.addData("Ball " + ball.label,
                        "conf=%.0f%% area=%.1f%% tx=%.1fdeg ty=%.1fdeg",
                        ball.confidencePercent, ball.targetAreaPercent,
                        ball.targetXDegrees, ball.targetYDegrees);
            }
            telemetry.addData("Pipeline (active/desired)", vision.getActivePipelineIndex() + "/" + vision.getDesiredPipelineIndex());
            telemetry.addData("Limelight connected", vision.limelight3A.isConnected());
            telemetry.addData("Pipeline switch", vision.getPipelineSwitchState());
            telemetry.update();
        }

        vision.stop();
    }
}
