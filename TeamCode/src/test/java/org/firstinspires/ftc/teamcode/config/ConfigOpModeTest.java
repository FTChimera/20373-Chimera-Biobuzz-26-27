package org.firstinspires.ftc.teamcode.config;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.math.Pose;

import org.firstinspires.ftc.teamcode.fakeHw.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.planners.ParkPosition;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.junit.Rule;
import org.junit.Test;

import static org.junit.Assert.*;

public class ConfigOpModeTest {
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    @Test public void stopOrPlayBeforeAnsweringDoesNotCrashOrOverwriteSavedConfiguration() throws Exception {
        for (boolean play : new boolean[]{false, true}) {
            OpModeStorage.allianceColor.set(AllianceColor.RED);
            OpModeStorage.matchMode.set(MatchMode.PLAYOFFS);
            OpModeStorage.parkPosition.set(ParkPosition.LOWER);
            OpModeStorage.pose.set(new Pose(65, 65, 1));
            OpModeRunner<ConfigOpMode> runner = new OpModeRunner<>(new ConfigOpMode(),
                    new FakeHardwareMap(), new RecordingTelemetry(), simulation.clock, 20_000_000, 20)
                    .startAfterTicks(play ? 0 : 10).stopAfterTicks(play ? 5 : 0);
            assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, runner.run().outcome);
            assertEquals(AllianceColor.RED, OpModeStorage.allianceColor.get());
            assertEquals(MatchMode.PLAYOFFS, OpModeStorage.matchMode.get());
            assertEquals(ParkPosition.LOWER, OpModeStorage.parkPosition.get());
            assertEquals(65, OpModeStorage.pose.get().x(), 0);
            assertEquals(1, OpModeStorage.pose.get().heading(), 0);
        }
    }

    @Test public void stoppingDuringAnUnansweredMenuYieldsAndDoesNotSave() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.RED);
        OpModeRunner<ConfigOpMode> runner = new OpModeRunner<>(new ConfigOpMode(),
                new FakeHardwareMap(), new RecordingTelemetry(), simulation.clock, 20_000_000, 20)
                .startAfterTicks(10).stopAfterTicks(3);
        assertEquals(OpModeRunner.Outcome.STOP_REQUESTED, runner.run().outcome);
        assertEquals(AllianceColor.RED, OpModeStorage.allianceColor.get());
    }
}
