package org.firstinspires.ftc.teamcode.util.hardware.sensors

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraIntrinsics
import org.firstinspires.ftc.vision.VisionPortal
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection

class Arducam(lensIntrinsics: CameraIntrinsics,
              processorConfig: AprilTagProcessor.Builder.() -> Unit = {},
              portalConfig: VisionPortal.Builder.() -> Unit = {}): AutoCloseable {

    private val helper = Helper()

    // The supplied intrinsics are only applied once the camera is
    // calibrated (non-zero focal lengths). All zeros mean "not calibrated
    // yet": skip the override so the processor keeps the camera/SDK
    // defaults instead of dividing by zero in the pose math. Pass
    // calibrated values here once the camera is calibrated.
    val aprilTagProcessor: AprilTagProcessor = helper.apply(processorConfig, AprilTagProcessor.Builder()
        .also { builder ->
            if (lensIntrinsics.focalLengthX != 0.0F && lensIntrinsics.focalLengthY != 0.0F) {
                builder.setLensIntrinsics(
                    lensIntrinsics.focalLengthX.toDouble(),
                    lensIntrinsics.focalLengthY.toDouble(),
                    lensIntrinsics.principalPointX.toDouble(),
                    lensIntrinsics.principalPointY.toDouble()
                )
            }
        }).build()

    val visionPortal: VisionPortal = helper.apply(portalConfig, VisionPortal.Builder())
        .addProcessor(aprilTagProcessor)
        .build()

    // The portal starts streaming on build; hold it stopped until the
    // caller resumes it (e.g. after waitForStart). This init block must
    // stay after visionPortal above: init blocks and property
    // initializers run in the order they appear, and calling
    // stopStreaming() before the portal exists crashes construction.
    init { stopStreaming() }

    fun stopStreaming() = visionPortal.stopStreaming()
    fun resumeStreaming() = visionPortal.resumeStreaming()


    override fun close() {
        visionPortal.close()
    }

    fun getDetections(): ArrayList<AprilTagDetection>? {
        return aprilTagProcessor.detections
    }

    fun getFreshDetections(): ArrayList<AprilTagDetection>? {
        return aprilTagProcessor.freshDetections
    }

    fun getSingleDetections(): ArrayList<AprilTagSingleDetection> {
        return getDetections()?.filterIsInstanceTo(ArrayList<AprilTagSingleDetection>()) ?: ArrayList()
    }

    fun getClusters(): ArrayList<AprilTagClusterDetection> {
        return getDetections()?.filterIsInstanceTo(ArrayList<AprilTagClusterDetection>()) ?: ArrayList()
    }

    private class Helper {
        fun <T> apply(consumer: ((T) -> Unit?)?, t: T): T {
            consumer?.invoke(t)
            return t
        }
    }
}