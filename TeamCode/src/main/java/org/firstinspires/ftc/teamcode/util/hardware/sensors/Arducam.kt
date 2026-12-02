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

    init { stopStreaming() }
    val aprilTagProcessor: AprilTagProcessor = helper.apply(processorConfig, AprilTagProcessor.Builder()
        .setLensIntrinsics(
            lensIntrinsics.focalLengthX.toDouble(),
            lensIntrinsics.focalLengthY.toDouble(),
            lensIntrinsics.principalPointX.toDouble(),
            lensIntrinsics.principalPointY.toDouble()
        )).build()

    val visionPortal: VisionPortal = helper.apply(portalConfig, VisionPortal.Builder())
        .addProcessor(aprilTagProcessor)
        .build()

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