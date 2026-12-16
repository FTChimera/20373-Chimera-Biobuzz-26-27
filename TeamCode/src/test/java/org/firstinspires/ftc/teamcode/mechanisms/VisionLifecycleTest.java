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

    private void deliver(Vision vision, AprilTagDetection... detections) {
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
                when(result.getPipelineIndex()).thenReturn(0);
                when(vision.limelight3A.getLatestResult()).thenReturn(result);
                when(vision.limelight3A.pipelineSwitch(anyInt())).thenReturn(true);
                when(vision.limelight3A.isConnected()).thenReturn(true);
                vision.start();
                vision.update();
                // POST succeeds but active stays 0: pipeline 1 missing or
                // not a detector pipeline in the Limelight config.
                assertTrue(vision.getPipelineSwitchState().contains("stuck"));
                assertTrue(vision.getPipelineSwitchState().contains("lastPost=ok"));
                assertTrue(vision.getDebugString().contains("PipelineSwitch=stuck"));
            } finally {
                vision.stop();
            }
        }
    }
}
