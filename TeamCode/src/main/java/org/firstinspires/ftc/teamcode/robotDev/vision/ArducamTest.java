package org.firstinspires.ftc.teamcode.robotDev.vision;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraIntrinsics;
import org.firstinspires.ftc.teamcode.util.hardware.sensors.Arducam;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Objects;
import java.util.stream.IntStream;

import kotlin.Unit;

@Utility
public class ArducamTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        CameraIntrinsics intrinsics = new CameraIntrinsics(0.0F,0.0F,0.0F,0.0F, new float[8]);
        Arducam arducam = new Arducam(
                intrinsics,
                (c) -> {
                    c.setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS);
                    c.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11);
                    return Unit.INSTANCE;
                },
                (c) -> {
                    c.setCamera(hardwareMap.get(WebcamName.class, "Arducam"));
                    c.setCameraResolution(new Size(640, 480));
                    return Unit.INSTANCE;
                }
        );

        waitForStart();
        arducam.resumeStreaming();

        while (opModeIsActive()) {
            telemetry.addData("Tag Count", Objects.requireNonNull(arducam.getDetections()).size());
            telemetry.addData("Single Detections Count", arducam.getSingleDetections().size());
            telemetry.addData("Single Det CSV", arducam.getSingleDetections().stream().flatMapToInt(d -> IntStream.of(d.id)).collect(StringBuilder::new, StringBuilder::appendCodePoint, StringBuilder::append).toString());
            telemetry.addData("Cluster Detections Count", arducam.getClusters().size());
            telemetry.update();
        }
        arducam.close();
    }
}
