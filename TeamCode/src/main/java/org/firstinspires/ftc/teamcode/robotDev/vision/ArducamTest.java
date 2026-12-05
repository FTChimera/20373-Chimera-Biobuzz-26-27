package org.firstinspires.ftc.teamcode.robotDev.vision;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraIntrinsics;
import org.firstinspires.ftc.teamcode.util.hardware.sensors.Arducam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.stream.Collectors;

import kotlin.Unit;

@Utility
public class ArducamTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Placeholder intrinsics until the camera is calibrated (all zeros
        // = "not calibrated yet"; Arducam skips the override and the
        // processor uses the camera/SDK defaults). Replace with the
        // calibrated fx, fy, cx, cy at 640x480 once calibrated.
        CameraIntrinsics intrinsics = new CameraIntrinsics(6483.28F, 6473.28F, 723.549F, 822.405F, new float[8]);
        Arducam arducam = new Arducam(
                intrinsics,
                (c) -> {
                    c.setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS);
                    c.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11);
                    return Unit.INSTANCE;
                },
                (c) -> {
                    c.setCamera(hardwareMap.get(WebcamName.class, "Arducam"));
                    c.setCameraResolution(new Size(2362, 1574));
                    return Unit.INSTANCE;
                }
        );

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
