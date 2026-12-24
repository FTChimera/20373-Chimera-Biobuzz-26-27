package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.Clock;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.util.game.BallDetection;
import org.firstinspires.ftc.teamcode.util.game.BiobuzzAprilTags;
import org.firstinspires.ftc.teamcode.util.game.Field;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.json.JSONObject;
import org.junit.Test;
import org.opencv.core.Point;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Unit tests for Vision's ArduCam-side pure logic: bearing from the center
 * pixel, tag quad area, cluster hive-state inference, tx selection, and the
 * Limelight detector-result mapping. Detections are injected through
 * Vision's test seam; no hardware is touched.
 */
public class VisionArducamTest {
    private static final double EPS = 1e-9;

    private static AprilTagSingleDetection tag(int id, double centerX, double halfSide) {
        return tag(id, centerX, halfSide, null);
    }

    private static AprilTagSingleDetection tag(int id, double centerX, double halfSide,
                                               AprilTagPoseFtc ftcPose) {
        double centerY = 240.0;
        Point center = new Point(centerX, centerY);
        Point[] corners = new Point[]{
                new Point(centerX - halfSide, centerY - halfSide),
                new Point(centerX + halfSide, centerY - halfSide),
                new Point(centerX + halfSide, centerY + halfSide),
                new Point(centerX - halfSide, centerY + halfSide)
        };
        return new AprilTagSingleDetection(id, 0, 0f, center, corners, null,
                ftcPose, null, null, 0L, DistanceUnit.INCH);
    }

    private static AprilTagPoseFtc poseWithRange(double rangeIn) {
        return new AprilTagPoseFtc(0, 0, 0, 0, 0, 0, rangeIn, 0, 0);
    }

    private static Vision redVision() {
        return new Vision(null, AllianceColor.RED);
    }

    private static List<AprilTagDetection> detections(AprilTagDetection... detections) {
        return Arrays.asList(detections);
    }

    @Test
    public void bearingIsZeroAtPrincipalPoint() {
        assertEquals(0.0,
                Vision.bearingDegFromCenter(Vision.ARDUCAM_CX, Vision.ARDUCAM_FX, Vision.ARDUCAM_CX),
                EPS);
    }

    @Test
    public void bearingIs45DegreesOneFocalLengthRight() {
        assertEquals(45.0,
                Vision.bearingDegFromCenter(
                        Vision.ARDUCAM_CX + Vision.ARDUCAM_FX, Vision.ARDUCAM_FX, Vision.ARDUCAM_CX),
                EPS);
    }

    @Test
    public void bearingIsNegativeLeftOfCenter() {
        assertEquals(-45.0,
                Vision.bearingDegFromCenter(
                        Vision.ARDUCAM_CX - Vision.ARDUCAM_FX, Vision.ARDUCAM_FX, Vision.ARDUCAM_CX),
                EPS);
    }

    @Test
    public void quadAreaOfSquareIsSideSquared() {
        Point[] corners = new Point[]{
                new Point(0, 0), new Point(10, 0), new Point(10, 10), new Point(0, 10)
        };
        assertEquals(100.0, Vision.quadAreaPixels(corners), EPS);
        // Reversed winding: same area.
        Point[] reversed = new Point[]{
                new Point(0, 0), new Point(0, 10), new Point(10, 10), new Point(10, 0)
        };
        assertEquals(100.0, Vision.quadAreaPixels(reversed), EPS);
        assertEquals(0.0, Vision.quadAreaPixels(null), EPS);
        assertEquals(0.0, Vision.quadAreaPixels(new Point[]{new Point(0, 0)}), EPS);
    }

    @Test
    public void normalizedAreaIsPercentOfFrame() {
        // 64x48 px quad on a 640x480 frame = 3072 / 307200 = 1.0%.
        Point[] corners = new Point[]{
                new Point(288, 216), new Point(352, 216), new Point(352, 264), new Point(288, 264)
        };
        AprilTagSingleDetection wide = new AprilTagSingleDetection(34, 0, 0f,
                new Point(320, 240), corners, null, null, null, null, 0L, DistanceUnit.INCH);
        assertEquals(1.0, Vision.normalizedTagAreaPercent(wide), EPS);
        assertEquals(0.0, Vision.normalizedTagAreaPercent(null), EPS);
    }

    @Test
    public void inferencePicksBiggerCluster() {
        Vision vision = redVision();
        long now = Clock.SYSTEM.nowNanos();
        int allianceTag = BiobuzzAprilTags.RED_AUDIENCE.getTag(0);
        int oppositeTag = BiobuzzAprilTags.RED_OPPOSITE.getTag(0);
        // Alliance tag 100x100 px, opposite tag 10x10 px: alliance wins -> UNTIPPED for RED.
        vision.injectDetections(detections(tag(allianceTag, 320, 50), tag(oppositeTag, 320, 5)), now);
        assertEquals(Field.HiveState.UNTIPPED, vision.getInferredHiveState());
        // Reversed: opposite wins -> TIPPED for RED.
        vision.injectDetections(detections(tag(allianceTag, 320, 5), tag(oppositeTag, 320, 50)), now);
        assertEquals(Field.HiveState.TIPPED, vision.getInferredHiveState());
    }

    @Test
    public void inferenceKeepsPreviousOnTie() {
        Vision vision = redVision();
        long now = Clock.SYSTEM.nowNanos();
        int allianceTag = BiobuzzAprilTags.RED_AUDIENCE.getTag(0);
        int oppositeTag = BiobuzzAprilTags.RED_OPPOSITE.getTag(0);
        vision.injectDetections(detections(tag(allianceTag, 320, 5), tag(oppositeTag, 320, 50)), now);
        assertEquals(Field.HiveState.TIPPED, vision.getInferredHiveState());
        // Equal areas: within the margin, so the previous state stands.
        vision.injectDetections(detections(tag(allianceTag, 320, 25), tag(oppositeTag, 320, 25)), now);
        assertEquals(Field.HiveState.TIPPED, vision.getInferredHiveState());
    }

    @Test
    public void inferenceIsNullWithNoTags() {
        Vision vision = redVision();
        assertNull(vision.getInferredHiveState());
        vision.injectDetections(Collections.emptyList(), Clock.SYSTEM.nowNanos());
        assertNull(vision.getInferredHiveState());
    }

    @Test
    public void tagSeenRequiresFreshObservation() {
        Vision vision = redVision();
        int allianceTag = BiobuzzAprilTags.RED_AUDIENCE.getTag(0);
        long now = Clock.SYSTEM.nowNanos();
        vision.injectDetections(detections(tag(allianceTag, 320, 25)), now);
        assertTrue(vision.anyAllianceFiducial());
        assertTrue(vision.anyAllianceFiducialLatest());
        // Same detections observed 1000 ms ago: stale for the fresh check,
        // but the latest list still contains the tag.
        vision.injectDetections(detections(tag(allianceTag, 320, 25)), now - 1_000_000_000L);
        assertFalse(vision.anyAllianceFiducial());
        assertTrue(vision.anyAllianceFiducialLatest());
    }

    @Test
    public void tagSeenAfterBoundary() {
        Vision vision = redVision();
        int allianceTag = BiobuzzAprilTags.RED_AUDIENCE.getTag(0);
        long now = Clock.SYSTEM.nowNanos();
        vision.injectDetections(detections(tag(allianceTag, 320, 25)), now);
        assertTrue(vision.anyAllianceFiducialAfter(now - 1_000_000_000L));
        assertFalse(vision.anyAllianceFiducialAfter(now + 1_000_000_000L));
    }

    @Test
    public void otherAllianceTagsDoNotCount() {
        Vision vision = redVision();
        int blueTag = BiobuzzAprilTags.BLUE_AUDIENCE.getTag(0);
        vision.injectDetections(detections(tag(blueTag, 320, 50)), Clock.SYSTEM.nowNanos());
        assertFalse(vision.anyAllianceFiducial());
        assertFalse(vision.anyAllianceFiducialLatest());
        // The tag IS visible, just not ours.
        assertTrue(vision.anyFiducial());
        assertEquals(String.valueOf(blueTag), vision.visibleTagIds());
    }

    @Test
    public void bestTxPicksNearestCenterTagByRange() {
        Vision vision = redVision();
        int[] midTwo = BiobuzzAprilTags.RED_AUDIENCE.getMidTwoTags();
        double nearCenterX = Vision.ARDUCAM_CX + 200.0;
        double farCenterX = Vision.ARDUCAM_CX + 100.0;
        vision.injectDetections(detections(
                tag(midTwo[0], farCenterX, 25, poseWithRange(30.0)),
                tag(midTwo[1], nearCenterX, 25, poseWithRange(20.0))),
                Clock.SYSTEM.nowNanos());
        assertEquals(Vision.bearingDegFromCenter(nearCenterX, Vision.ARDUCAM_FX, Vision.ARDUCAM_CX),
                vision.getBestTx(Field.HiveState.UNTIPPED), EPS);
    }

    @Test
    public void bestTxFallsBackToBiggestTagWithoutPose() {
        Vision vision = redVision();
        int[] midTwo = BiobuzzAprilTags.RED_AUDIENCE.getMidTwoTags();
        double bigCenterX = Vision.ARDUCAM_CX + 150.0;
        double smallCenterX = Vision.ARDUCAM_CX + 50.0;
        vision.injectDetections(detections(
                tag(midTwo[0], smallCenterX, 5),
                tag(midTwo[1], bigCenterX, 20)),
                Clock.SYSTEM.nowNanos());
        assertEquals(Vision.bearingDegFromCenter(bigCenterX, Vision.ARDUCAM_FX, Vision.ARDUCAM_CX),
                vision.getBestTx(Field.HiveState.UNTIPPED), EPS);
    }

    @Test
    public void bestTxIsNaNWithNoCenterTag() {
        Vision vision = redVision();
        int edgeTag = BiobuzzAprilTags.RED_AUDIENCE.getTag(0);
        vision.injectDetections(detections(tag(edgeTag, 320, 25)), Clock.SYSTEM.nowNanos());
        assertTrue(Double.isNaN(vision.getBestTx(Field.HiveState.UNTIPPED)));
        assertFalse(vision.isLineupWithinTolerance(Field.HiveState.UNTIPPED, 5.0));
    }

    @Test
    public void averagedTxMeansClusterBearingsAndHolds() {
        Vision vision = redVision();
        int[] cluster = BiobuzzAprilTags.RED_AUDIENCE.getTags();
        vision.injectDetections(detections(
                tag(cluster[0], Vision.ARDUCAM_CX + Vision.ARDUCAM_FX, 25),
                tag(cluster[1], Vision.ARDUCAM_CX, 25)),
                Clock.SYSTEM.nowNanos());
        assertEquals(22.5, vision.getAveragedTx(Field.HiveState.UNTIPPED), EPS);
        // No tags now: the last average holds.
        vision.injectDetections(Collections.emptyList(), Clock.SYSTEM.nowNanos());
        assertEquals(22.5, vision.getAveragedTx(Field.HiveState.UNTIPPED), EPS);
    }

    @Test
    public void distanceUsesBestTagRange() {
        Vision vision = redVision();
        int[] midTwo = BiobuzzAprilTags.RED_AUDIENCE.getMidTwoTags();
        vision.injectDetections(detections(
                tag(midTwo[0], 320, 25, poseWithRange(42.0))),
                Clock.SYSTEM.nowNanos());
        assertEquals(42.0, vision.getDistance(), EPS);
        vision.injectDetections(detections(tag(midTwo[0], 320, 25)), Clock.SYSTEM.nowNanos());
        assertEquals(-1.0, vision.getDistance(), EPS);
    }

    /**
     * Regression guard for the cluster-library bug: the SDK default
     * BIOBUZZ library registers hive tags as clusters, and the processor
     * emits cluster members only as cluster detections, which Vision
     * discards. Every hive ID must resolve as an individual tag and must
     * NOT resolve as a cluster member.
     */
    @Test
    public void hiveTagsAreRegisteredAsSinglesNotClusters() {
        AprilTagLibrary library = Vision.hiveTagLibrary();
        assertEquals(16, library.getAllTags().length);
        assertEquals(0, library.getAllClusters().length);
        for (int id = 30; id <= 45; id++) {
            AprilTagMetadata metadata = library.lookupTag(id);
            assertTrue("tag " + id + " must be registered", metadata != null);
            assertEquals(id, metadata.id);
            assertEquals(Vision.ARDUCAM_TAG_SIZE_IN, metadata.tagsize, EPS);
            assertNull("tag " + id + " must not be a cluster member",
                    library.lookupCluster(id));
        }
    }

    @Test
    public void desiredPipelineIsTheDetectorPipeline() {
        assertEquals(Vision.DETECTOR_PIPELINE_INDEX,
                new Vision(null, AllianceColor.RED).getDesiredPipelineIndex());
        assertEquals(Vision.DETECTOR_PIPELINE_INDEX,
                new Vision(null, AllianceColor.BLUE).getDesiredPipelineIndex());
    }

    /**
     * DetectorResult's only constructor is protected and takes a JSONObject —
     * the adapter is tested against a real DetectorResult built from a real
     * JSON object. The keys are the ones its constructor reads (verified
     * from the bytecode): class, conf, ta, tx, ty.
     */
    private static final class TestDetectorResult extends LLResultTypes.DetectorResult {
        TestDetectorResult(JSONObject json) {
            super(json);
        }
    }

    @Test
    public void detectorResultAdapterMapsTheFourReportedNumbers() throws Exception {
        JSONObject json = new JSONObject();
        json.put("class", "yellow_pollen");
        json.put("conf", 0.87);
        json.put("ta", 22.5);
        json.put("tx", -4.0);
        json.put("ty", 9.0);

        BallDetection detection = Vision.fromDetectorResult(new TestDetectorResult(json));
        assertEquals(87.0, detection.confidencePercent, EPS);
        assertEquals(22.5, detection.targetAreaPercent, EPS);
        assertEquals(-4.0, detection.targetXDegrees, EPS);
        assertEquals(9.0, detection.targetYDegrees, EPS);
        assertEquals("yellow_pollen", detection.label);
        assertEquals(Vision.POLLEN_CLASS, detection.label);
    }

    @Test
    public void capturedDetectorConfidenceIsNotDividedByOneHundredTwice() throws Exception {
        JSONObject json = new JSONObject();
        json.put("class", "yellow_pollen");
        json.put("conf", 0.85546875);
        json.put("ta", 0.02669452130794525);
        json.put("tx", 14.942802623431305);
        json.put("ty", -15.471894453614524);

        BallDetection detection = Vision.fromDetectorResult(new TestDetectorResult(json));
        assertEquals(85.546875, detection.confidencePercent, EPS);
        assertTrue(detection.confidencePercent / 100.0 >= 0.70);
        assertEquals(0.02669452130794525, detection.targetAreaPercent, EPS);
    }
}
