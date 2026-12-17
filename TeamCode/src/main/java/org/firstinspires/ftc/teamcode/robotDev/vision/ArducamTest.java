package org.firstinspires.ftc.teamcode.robotDev.vision;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraIntrinsics;
import org.firstinspires.ftc.teamcode.mechanisms.Vision;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.util.hardware.sensors.Arducam;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.stream.Collectors;

import kotlin.Unit;

@Utility
public class ArducamTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Intrinsics from Vision: the 3DF Zephyr calibration at 2362x1574,
        // scaled linearly to the running 640x480 mode (see Vision's comment).
        // The 640x480 mode is used because the 2362x1574 resolution is not
        // supported by the camera. If 640x480 turns out to be a crop rather
        // than a scale, these scaled values are wrong — recalibrate at
        // 640x480. Vision.ARDUCAM_* is the single source of truth; this test
        // reads the same constants as the production Vision.
        CameraIntrinsics intrinsics = new CameraIntrinsics(
                (float) Vision.ARDUCAM_FX, (float) Vision.ARDUCAM_FY,
                (float) Vision.ARDUCAM_CX, (float) Vision.ARDUCAM_CY, new float[8]);
        // Shared processor config + decimation with production Vision:
        // this test must run exactly what the robot runs, or it cannot
        // catch config bugs like the SDK cluster tag library swallowing
        // hive tags (see Vision.hiveTagLibrary).
        Arducam arducam = Vision.finishArducamSetup(new Arducam(
                intrinsics,
                (c) -> {
                    Vision.configureArducamProcessor(c);
                    return Unit.INSTANCE;
                },
                (c) -> {
                    c.setCamera(hardwareMap.get(WebcamName.class, Constants.Hardware.ARDUCAM_NAME));
                    c.setCameraResolution(new Size(Vision.ARDUCAM_IMAGE_WIDTH, Vision.ARDUCAM_IMAGE_HEIGHT));
                    c.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
                    return Unit.INSTANCE;
                }
        ));
        // Portal streams from build; stop until start, like production
        // Vision's demand gating. This test then streams throughout.
        arducam.stopStreaming();

        try {
            waitForStart();
            arducam.resumeStreaming();

            while (opModeIsActive()) {
                ArrayList<AprilTagDetection> detections = arducam.getDetections();
                telemetry.addData("Tag Count", detections == null ? 0 : detections.size());
                ArrayList<AprilTagSingleDetection> singles = arducam.getSingleDetections();
                telemetry.addData("Single Det IDs", singles.stream()
                        .map(d -> String.valueOf(d.id))
                        .collect(Collectors.joining(", ")));
                for (AprilTagSingleDetection d : singles) {
                    if (d.ftcPose != null) {
                        telemetry.addData("Tag " + d.id,
                                "x=%.1f y=%.1f z=%.1f in  range=%.1f in  bearing=%.1f deg",
                                d.ftcPose.x, d.ftcPose.y, d.ftcPose.z,
                                d.ftcPose.range, Math.toDegrees(d.ftcPose.bearing));
                    } else {
                        telemetry.addData("Tag " + d.id, "no pose");
                    }
                }
                telemetry.addData("Cluster Detections Count", arducam.getClusters().size());
                telemetry.update();
            }
        } finally {
            arducam.close();
        }
    }
}
