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
            } finally {
                vision.stop();
            }
        }

    }

    @Test public void failedPipelineStartupStopsTheLimelightAndClosesThePortal() {
        try (MockedConstruction<Arducam> cameras = cameras()) {
            Vision vision = new Vision(hardware(), AllianceColor.RED);
            try {
                when(vision.limelight3A.pipelineSwitch(anyInt())).thenReturn(false);
                assertThrows(IllegalStateException.class, vision::start);
                verify(vision.limelight3A).stop();
                verify(vision.arducam).close();
                assertThrows(IllegalStateException.class, vision::start);
            } finally {
                vision.stop();
            }
        }
    }
}
