package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.Clock;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.planners.Constants;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.util.hardware.sensors.Arducam;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.junit.Rule;
import org.junit.Test;
import org.mockito.MockedConstruction;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

public class VisionLifecycleTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    private HardwareMap hardware() {
        HardwareMap map = mock(HardwareMap.class);
        when(map.get(Limelight3A.class, Constants.Hardware.LIMELIGHT_NAME))
                .thenReturn(mock(Limelight3A.class));
        return map;
    }

    private MockedConstruction<Arducam> cameras() {
        return mockConstruction(Arducam.class, (camera, context) ->
                when(camera.getAprilTagProcessor()).thenReturn(mock(AprilTagProcessor.class)));
    }

    private AprilTagSingleDetection tag(int id, long captureNanos) {
        return new AprilTagSingleDetection(id, 0, 0f,
                null, null, null, null, null, null, captureNanos, DistanceUnit.INCH);
    }

    /** Start + demand streaming, with the resume backdated so frames
     * captured up to 10 s ago count as post-resume (continuous streaming). */
    private void stream(Vision vision) {
        vision.start();
        vision.setArducamStreamingNeeded(true);
        vision.setArducamResumeNanosForTest(
                Clock.SYSTEM.nowNanos() - 10_000_000_000L);
    }

    private void deliver(Vision vision, AprilTagDetection... detections) {
        if (!vision.isArducamStreaming()) {
            stream(vision);
        }
        when(vision.arducam.getFreshDetections()).thenReturn(
                new ArrayList<AprilTagDetection>(Arrays.asList(detections)));
        vision.update();
    }

    @Test public void delayedStopDoesNotDoubleCloseRecoveredPortals() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision first = new Vision(hardware(), AllianceColor.RED);
            Vision second = new Vision(hardware(), AllianceColor.RED);
            Vision third = new Vision(hardware(), AllianceColor.RED);
            try {
                first.stop();
                second.stop();
                third.stop();
                for (Arducam camera : cameras.constructed()) verify(camera, times(1)).close();
                assertTrue(Vision.portalGuardStatus().contains("closed"));
            } finally {
                first.stop();
                second.stop();
                third.stop();
            }
        }
    }

    @Test public void setupFailureClosesTheAlreadyConstructedPortal() {
        Arducam camera = mock(Arducam.class);
        AprilTagProcessor processor = mock(AprilTagProcessor.class);
        when(camera.getAprilTagProcessor()).thenReturn(processor);
        IllegalStateException failure = new IllegalStateException("Decimation rejected");
        doThrow(failure).when(processor).setDecimation(Vision.ARDUCAM_DECIMATION);
        assertSame(failure, assertThrows(IllegalStateException.class,
                () -> Vision.finishArducamSetup(camera)));
        verify(camera).close();
    }

    @Test public void pollingAnOldCapturedFrameDoesNotMakeItFresh() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                stream(vision);
                long capture = Clock.SYSTEM.nowNanos() - 1_000_000_000L;
                AprilTagSingleDetection tag = new AprilTagSingleDetection(34, 0, 0f,
                        null, null, null, null, null, null, capture, DistanceUnit.INCH);
                when(vision.arducam.getFreshDetections()).thenReturn(
                        new ArrayList<AprilTagDetection>(Collections.singletonList(tag)));
                vision.update();
                assertFalse(vision.anyAllianceFiducial());
                assertFalse(vision.anyAllianceFiducialAfter(capture + 1));
                assertTrue("The deliberate latest-result rule remains unchanged",
                        vision.anyAllianceFiducialLatest());
                // 1 s old is plausible, so the capture stamp stands (and
                // reads stale) instead of falling back to delivery.
                assertTrue(vision.getDebugString().contains("StampSource=capture"));
                assertTrue(vision.getDebugString().contains("Fresh=false"));
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void aFrameCapturedBeforeArrivalCannotPassThePostArrivalGate() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.BLUE);
            try {
                stream(vision);
                long capture = Clock.SYSTEM.nowNanos() - 20_000_000L;
                AprilTagSingleDetection tag = new AprilTagSingleDetection(38, 0, 0f,
                        null, null, null, null, null, null, capture, DistanceUnit.INCH);
                when(vision.arducam.getFreshDetections()).thenReturn(
                        new ArrayList<AprilTagDetection>(Collections.singletonList(tag)));
                vision.update();
                assertTrue(vision.anyAllianceFiducial());
                assertFalse(vision.anyAllianceFiducialAfter(capture + 1));
                assertTrue(vision.anyAllianceFiducialAfter(capture - 1));
                assertTrue(vision.getDebugString().contains("StampSource=capture"));
                assertTrue(vision.getDebugString().contains("Fresh=true"));
            } finally {
                vision.stop();
            }
        }

    }

    @Test public void implausibleCaptureTimestampFallsBackToDeliveryTime() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                // Capture stamps an hour off the nanoTime domain in either
                // direction (camera/epoch clock): trusting either would pin
                // tag-seen false, so both frames stamp at delivery instead.
                long beforeDelivery = Clock.SYSTEM.nowNanos();
                deliver(vision, tag(34,
                        Clock.SYSTEM.nowNanos() + 3_600_000_000_000L));
                assertTrue(vision.anyAllianceFiducial());
                assertTrue(vision.anyAllianceFiducialAfter(beforeDelivery));
                assertTrue(vision.getDebugString()
                        .contains("StampSource=delivery-fallback"));
                assertTrue(vision.getDebugString().contains("Fresh=true"));

                deliver(vision, tag(34,
                        Clock.SYSTEM.nowNanos() - 3_600_000_000_000L));
                assertTrue(vision.anyAllianceFiducial());
                assertTrue(vision.getDebugString()
                        .contains("StampSource=delivery-fallback"));
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void emptyFrameStampsLikeTheDeliveryFallback() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                deliver(vision, tag(34, Clock.SYSTEM.nowNanos() - 20_000_000L));
                assertTrue(vision.anyAllianceFiducial());
                assertTrue(vision.getDebugString().contains("StampSource=capture"));

                // An empty frame carries no capture stamp, so it takes the
                // same delivery fallback: fresh as a frame, no tag seen,
                // and the debug string says there was no capture age.
                deliver(vision);
                assertFalse(vision.anyAllianceFiducial());
                assertFalse(vision.anyAllianceFiducialLatest());
                assertTrue(vision.getDebugString().contains("Fresh=true"));
                assertTrue(vision.getDebugString()
                        .contains("StampSource=delivery-fallback"));
                assertTrue(vision.getDebugString()
                        .contains("CaptureAgeAtDelivery(ms)=n/a"));
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void failedPipelineSwitchAtStartKeepsVisionAliveAndRetries() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                when(vision.limelight3A.pipelineSwitch(anyInt())).thenReturn(false);
                vision.start();
                // One failed POST no longer stops polling or closes the portal.
                verify(vision.limelight3A, never()).stop();
                verify(vision.arducam, never()).close();
                assertEquals(1, vision.getPipelineSwitchAttempts());
                assertTrue(vision.getPipelineSwitchState().contains("stuck"));
                assertTrue(vision.getPipelineSwitchState().contains("lastPost=failed"));

                // Retry is rate-bounded, not every loop.
                long t0 = Clock.SYSTEM.nowNanos();
                vision.ensureDetectorPipeline(t0);
                assertEquals(1, vision.getPipelineSwitchAttempts());
                vision.ensureDetectorPipeline(
                        t0 + (long) (Vision.PIPELINE_SWITCH_RETRY_MS * 1_000_000) + 1);
                assertEquals(2, vision.getPipelineSwitchAttempts());
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void startSetsPollRateAndSwitchesBeforePolling() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                when(vision.limelight3A.pipelineSwitch(anyInt())).thenReturn(true);
                vision.start();
                // Limelight FTC docs order: setPollRateHz and
                // pipelineSwitch both before start() begins polling.
                org.mockito.InOrder order = inOrder(vision.limelight3A);
                order.verify(vision.limelight3A).setPollRateHz(100);
                order.verify(vision.limelight3A)
                        .pipelineSwitch(Vision.DETECTOR_PIPELINE_INDEX);
                order.verify(vision.limelight3A).start();
                assertEquals(0, Vision.DETECTOR_PIPELINE_INDEX);
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void pipelineRetryStopsOnceActiveMatchesDesired() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                com.qualcomm.hardware.limelightvision.LLResult result =
                        mock(com.qualcomm.hardware.limelightvision.LLResult.class);
                when(result.getPipelineIndex())
                        .thenReturn(Vision.DETECTOR_PIPELINE_INDEX);
                when(vision.limelight3A.getLatestResult()).thenReturn(result);
                when(vision.limelight3A.pipelineSwitch(anyInt())).thenReturn(true);
                vision.start();
                assertEquals(1, vision.getPipelineSwitchAttempts());
                vision.update();
                vision.ensureDetectorPipeline(
                        Clock.SYSTEM.nowNanos() + 60_000_000_000L);
                assertEquals("no more POSTs once active == desired",
                        1, vision.getPipelineSwitchAttempts());
                assertEquals("ok", vision.getPipelineSwitchState());
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void stuckPipelineWithOkPostReportsStuckForConfigCheck() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                com.qualcomm.hardware.limelightvision.LLResult result =
                        mock(com.qualcomm.hardware.limelightvision.LLResult.class);
                when(result.getPipelineIndex()).thenReturn(1);
                when(vision.limelight3A.getLatestResult()).thenReturn(result);
                when(vision.limelight3A.pipelineSwitch(anyInt())).thenReturn(true);
                when(vision.limelight3A.isConnected()).thenReturn(true);
                vision.start();
                vision.update();
                // POST succeeds but active stays 1: pipeline 0 missing or
                // not a detector pipeline in the Limelight config.
                assertTrue(vision.getPipelineSwitchState().contains("stuck"));
                assertTrue(vision.getPipelineSwitchState().contains("lastPost=ok"));
                assertTrue(vision.getDebugString().contains("PipelineSwitch=stuck"));
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void arducamStreamsOnlyOnDemand() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                // Construction stops the portal: no AprilTag processing
                // during init.
                verify(vision.arducam, times(1)).stopStreaming();
                verify(vision.arducam, never()).resumeStreaming();
                assertEquals("stopped", vision.getArducamStreamingState());
                assertFalse(vision.isArducamStreaming());

                // start() alone (teleop) does not resume it.
                vision.start();
                verify(vision.arducam, never()).resumeStreaming();
                assertEquals("stopped", vision.getArducamStreamingState());
                assertTrue(vision.getDebugString().contains("ArduCam=stopped"));

                // While stopped, update() does not poll the ArduCam and
                // tag-seen reads false.
                vision.update();
                verify(vision.arducam, never()).getFreshDetections();
                assertFalse(vision.anyAllianceFiducial());
                assertFalse(vision.anyAllianceFiducialLatest());

                // Demand resumes; idempotent while demanded.
                vision.setArducamStreamingNeeded(true);
                vision.setArducamStreamingNeeded(true);
                verify(vision.arducam, times(1)).resumeStreaming();
                assertTrue(vision.isArducamStreaming());
                assertEquals("warming", vision.getArducamStreamingState());

                // First post-resume frame: warming -> streaming.
                deliver(vision, tag(34, Clock.SYSTEM.nowNanos() + 1_000_000L));
                assertEquals("streaming", vision.getArducamStreamingState());
                assertTrue(vision.anyAllianceFiducialLatest());

                // Release stops and invalidates: no stale tag-seen.
                vision.setArducamStreamingNeeded(false);
                vision.setArducamStreamingNeeded(false);
                verify(vision.arducam, times(2)).stopStreaming();
                assertEquals("stopped", vision.getArducamStreamingState());
                assertFalse(vision.anyAllianceFiducial());
                assertFalse(vision.anyAllianceFiducialLatest());
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void demandBeforeStartResumesAtStartAndAfterStopIsNoOp() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            vision.setArducamStreamingNeeded(true);
            verify(vision.arducam, never()).resumeStreaming();
            vision.start();
            verify(vision.arducam, times(1)).resumeStreaming();
            vision.stop();
            vision.setArducamStreamingNeeded(true);
            verify(vision.arducam, times(1)).resumeStreaming();
            assertEquals("closed", vision.getArducamStreamingState());
        }
    }

    @Test public void bufferedPreResumeFrameCannotFireTagSeen() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                vision.start();
                vision.setArducamStreamingNeeded(true);
                // Frame captured before the resume (buffered while
                // stopped): discarded even though delivered now.
                long preResumeCapture = Clock.SYSTEM.nowNanos() - 500_000_000L;
                when(vision.arducam.getFreshDetections()).thenReturn(
                        new ArrayList<AprilTagDetection>(
                                Collections.singletonList(tag(34, preResumeCapture))));
                vision.update();
                assertFalse(vision.anyAllianceFiducial());
                assertFalse(vision.anyAllianceFiducialLatest());
                assertEquals("warming", vision.getArducamStreamingState());

                // A genuinely post-resume frame counts.
                when(vision.arducam.getFreshDetections()).thenReturn(
                        new ArrayList<AprilTagDetection>(Collections.singletonList(
                                tag(34, Clock.SYSTEM.nowNanos() + 1_000_000L))));
                vision.update();
                assertTrue(vision.anyAllianceFiducialLatest());
                assertEquals("streaming", vision.getArducamStreamingState());

                // Release + re-demand (next shot cycle): the previous
                // cycle's tag must not leak into the new lineup.
                vision.setArducamStreamingNeeded(false);
                vision.setArducamStreamingNeeded(true);
                assertFalse(vision.anyAllianceFiducialLatest());
                assertEquals("warming", vision.getArducamStreamingState());
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void implausibleStampTagFramesCountAfterTheFirstSacrificedFrame() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                vision.start();
                vision.setArducamStreamingNeeded(true);
                // Capture stamp in a wrong clock domain (tiny camera-clock
                // value): the first tag-bearing frame after resume is
                // sacrificed as possibly buffered, but the sacrifice must
                // be recorded. If it is not, every later tag frame is
                // also "the first" and tag-seen never fires while tags
                // stay in view -- the Garden Solo other-side no-shoot.
                when(vision.arducam.getFreshDetections()).thenReturn(
                        new ArrayList<AprilTagDetection>(
                                Collections.singletonList(tag(34, 1_000_000L))));
                vision.update();
                assertFalse(vision.anyAllianceFiducialLatest());
                assertEquals("warming", vision.getArducamStreamingState());

                // The next processed frame counts, one frame period later.
                when(vision.arducam.getFreshDetections()).thenReturn(
                        new ArrayList<AprilTagDetection>(
                                Collections.singletonList(tag(34, 2_000_000L))));
                vision.update();
                assertTrue(vision.anyAllianceFiducialLatest());
                assertEquals("streaming", vision.getArducamStreamingState());
            } finally {
                vision.stop();
            }
        }
    }

    @Test public void pipelineRetryCapsOutInsteadOfPostingAllMatch() {
        int savedCap = Vision.PIPELINE_SWITCH_MAX_ATTEMPTS;
        Vision.PIPELINE_SWITCH_MAX_ATTEMPTS = 3;
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                when(vision.limelight3A.pipelineSwitch(anyInt())).thenReturn(true);
                vision.start(); // attempt 1, active still unknown (-1)
                long step = (long) (Vision.PIPELINE_SWITCH_RETRY_MS * 1_000_000) + 1;
                long t0 = Clock.SYSTEM.nowNanos();
                vision.ensureDetectorPipeline(t0 + step);
                vision.ensureDetectorPipeline(t0 + 2 * step);
                assertEquals(3, vision.getPipelineSwitchAttempts());
                // Capped: further retries never POST again this episode,
                // so TeleOp does not stall on a blocking POST all match.
                vision.ensureDetectorPipeline(t0 + 100 * step);
                vision.ensureDetectorPipeline(t0 + 200 * step);
                assertEquals(3, vision.getPipelineSwitchAttempts());
                assertTrue(vision.getPipelineSwitchState().contains("capped"));

                // Manual web switch lands: match resets the budget, so a
                // later drop to the wrong pipeline retries again.
                com.qualcomm.hardware.limelightvision.LLResult good =
                        mock(com.qualcomm.hardware.limelightvision.LLResult.class);
                when(good.getPipelineIndex())
                        .thenReturn(Vision.DETECTOR_PIPELINE_INDEX);
                when(vision.limelight3A.getLatestResult()).thenReturn(good);
                vision.update();
                assertEquals("ok", vision.getPipelineSwitchState());
                com.qualcomm.hardware.limelightvision.LLResult bad =
                        mock(com.qualcomm.hardware.limelightvision.LLResult.class);
                when(bad.getPipelineIndex()).thenReturn(1);
                when(vision.limelight3A.getLatestResult()).thenReturn(bad);
                vision.update(); // polls bad result; retry interval not yet met
                vision.ensureDetectorPipeline(t0 + 300 * step);
                assertEquals(4, vision.getPipelineSwitchAttempts());
            } finally {
                vision.stop();
            }
        } finally {
            Vision.PIPELINE_SWITCH_MAX_ATTEMPTS = savedCap;
        }
    }
}
