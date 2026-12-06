package org.firstinspires.ftc.teamcode.sim.solversscope;

import com.rmsftc.utils.AllianceColor;
import com.rmsftc.utils.MatchMode;
import com.rmsftc.utils.RobotMode;

import org.firstinspires.ftc.teamcode.config.OpModeStorage;
import org.firstinspires.ftc.teamcode.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.opmodes.auto.GardenSoloAuto;
import org.firstinspires.ftc.teamcode.testing.FtcSimulationRule;
import org.firstinspires.ftc.teamcode.testing.OpModeRunner;
import org.firstinspires.ftc.teamcode.testing.RecordingTelemetry;
import org.firstinspires.ftc.teamcode.testing.RobotTestRig;
import org.junit.Rule;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.Assert.*;

/**
 * Slice 1 of the SolversScope simAuto port: run the real Garden Solo
 * auto (Plan version) headlessly in the JUnit rig and write the run
 * as a PsiKit .rlog SolversScope can open, at
 * {@code TeamCode/build/sim/GardenSoloAuto.rlog} -- the same layout
 * 23511's {@code simAuto} uses ({@code <Class>.rlog}).
 *
 * <p>Why Garden Solo: single robot, no partner, and the rig already
 * runs it end to end ({@code GardenSoloAutoSimulationTest}); the
 * slice only adds pose sampling, so a failure here means the log is
 * wrong, not the auto. No production code is touched: the OpMode
 * runs unmodified through the existing {@link RobotTestRig} /
 * {@link OpModeRunner}, and the log is written from the test's
 * beforeTick hook.
 *
 * <p>Slice 1 logs only the two keys SolversScope needs to draw the
 * run: {@code RealOutputs/Field/Robot} (true pose) and
 * {@code RealOutputs/Auto/leg} (INIT/START). Shots, POLLEN, HIVE
 * poses and components are later slices.
 */
public class GardenSoloSimAutoTest {
    private static final long STEP_NS = 20_000_000;
    private static final double STEP_SEC = STEP_NS / 1e9;
    @Rule public final FtcSimulationRule simulation = new FtcSimulationRule();

    /** Same rig hook as GardenSoloAutoSimulationTest: only createRobot is overridden. */
    public static final class GardenSoloExample extends GardenSoloAuto {
        private final RobotTestRig rig;
        public GardenSoloExample(RobotTestRig rig) { this.rig = rig; }
        @Override protected Robot createRobot() {
            return rig.createRobot(telemetry, OpModeStorage.allianceColor.get(),
                    RobotMode.AUTONOMOUS, OpModeStorage.pose.get());
        }
    }

    @Test public void gardenSoloAutoWritesSolversScopeLog() throws Exception {
        OpModeStorage.allianceColor.set(AllianceColor.BLUE);
        OpModeStorage.matchMode.set(MatchMode.QUALIFICATIONS);
        OpModeStorage.initialized.set(false);
        Shooter.useSotm.set(false);
        File logFile = SimAutoLog.resolveOutputFile("GardenSoloAuto");
        try (RobotTestRig rig = new RobotTestRig(simulation.clock);
             SimAutoLog log = new SimAutoLog(logFile)) {
            RecordingTelemetry telemetry = new RecordingTelemetry();
            GardenSoloExample mode = new GardenSoloExample(rig);
            OpModeRunner<GardenSoloExample> runner = new OpModeRunner<>(
                    mode, rig.hardwareMap, telemetry, simulation.clock,
                    STEP_NS, 1800).startAfterTicks(5).beforeTick(r -> {
                rig.advance(STEP_SEC);
                log.cycle(simulation.clock.nowSeconds());
                log.leg(r.started() ? "START" : "INIT");
                if (rig.robot != null) {
                    log.robotPose(rig.localizer.pose());
                }
            });
            OpModeRunner.Result result = runner.run();
            rig.observe();
            assertEquals("The OpMode, not the safety tick cap, must end the match",
                    OpModeRunner.Outcome.STOP_REQUESTED, result.outcome);
            assertTrue("Park-stop must end the match in the park zone", rig.robot.inParkZone());
            assertTrue("Measured drive motion must cover the legs", rig.distanceTravelled() > 40);
        }
        System.out.println("SolversScope sim log: " + logFile.getAbsolutePath());
        assertTrue("Log file must exist", logFile.isFile());
        assertTrue("Log file must be non-empty", logFile.length() > 0);

        LogReadback readback = LogReadback.parse(logFile);
        assertEquals("struct:Pose2d", readback.keys.get(SimAutoLog.ROBOT_KEY));
        assertEquals("string", readback.keys.get(SimAutoLog.LEG_KEY));
        assertEquals("structschema", readback.keys.get("/.schema/struct:Pose2d"));
        assertEquals("structschema", readback.keys.get("/.schema/struct:Translation2d"));
        assertEquals("structschema", readback.keys.get("/.schema/struct:Rotation2d"));
        assertTrue("Leg must reach START", readback.legs.contains("START"));
        assertTrue("Leg must start at INIT", readback.legs.contains("INIT"));
        assertTrue("Must sample the pose for most of the run: " + readback.robotPoses.size(),
                readback.robotPoses.size() >= 100);
        assertEquals("One pose sample per cycle",
                readback.timestamps.size(), readback.robotPoses.size());
        for (int i = 1; i < readback.timestamps.size(); i++) {
            assertEquals("20 ms ticks", 0.02, readback.timestamps.get(i) - readback.timestamps.get(i - 1), 1e-9);
        }
        // First sample: the BLUE garden start, converted to the FTC frame.
        // A wrong frame, mirror or axis shows up here as meters of error.
        double[] first = readback.robotPoses.get(0);
        assertEquals(-45.75 / 39.3700787, first[0], 0.1);
        assertEquals(61.75 / 39.3700787, first[1], 0.1);
        assertEquals(-Math.PI / 2, first[2], 0.05);
        // Every sample must stay in a sane range around the field.
        // The bound is deliberately loose (2.5 m vs the 1.80 m
        // half-field): the rig has no walls, and the auto really does
        // overshoot the far edge by ~7 in around t = 15 s on the
        // garden leg (smooth drive, not a glitch -- the first-pose
        // check above is the one that pins the frame/mirror).
        for (double[] pose : readback.robotPoses) {
            assertTrue("x sane: " + pose[0], Math.abs(pose[0]) < 2.5);
            assertTrue("y sane: " + pose[1], Math.abs(pose[1]) < 2.5);
        }
    }

    /**
     * Minimal RLOG rev 2 reader, just enough to check the file this
     * slice writes: keys, types, timestamps, pose samples, leg values.
     * It parses the same way SolversScope's RLOGDecoder does (revision
     * byte, then [0x00][double] cycles with [0x01] key defs and [0x02]
     * value updates, all big-endian).
     */
    static final class LogReadback {
        final Map<String, String> keys = new HashMap<>();
        final List<Double> timestamps = new ArrayList<>();
        final List<double[]> robotPoses = new ArrayList<>();
        final Set<String> legs = new HashSet<>();

        static LogReadback parse(File file) throws IOException {
            LogReadback readback = new LogReadback();
            byte[] bytes = Files.readAllBytes(file.toPath());
            ByteBuffer buffer = ByteBuffer.wrap(bytes);
            assertEquals("revision", 2, buffer.get());
            Map<Short, String> ids = new HashMap<>();
            while (buffer.hasRemaining()) {
                byte record = buffer.get();
                if (record == 0) {
                    readback.timestamps.add(buffer.getDouble());
                } else if (record == 1) {
                    short id = buffer.getShort();
                    int keyLen = buffer.getShort() & 0xFFFF;
                    byte[] keyBytes = new byte[keyLen];
                    buffer.get(keyBytes);
                    String key = new String(keyBytes, StandardCharsets.UTF_8);
                    int typeLen = buffer.getShort() & 0xFFFF;
                    byte[] typeBytes = new byte[typeLen];
                    buffer.get(typeBytes);
                    String type = new String(typeBytes, StandardCharsets.UTF_8);
                    ids.put(id, key);
                    readback.keys.put(key, type);
                } else if (record == 2) {
                    short id = buffer.getShort();
                    int payloadLen = buffer.getShort() & 0xFFFF;
                    byte[] payload = new byte[payloadLen];
                    buffer.get(payload);
                    String key = ids.get(id);
                    if (SimAutoLog.ROBOT_KEY.equals(key)) {
                        ByteBuffer pose = ByteBuffer.wrap(payload);
                        readback.robotPoses.add(new double[]{
                                pose.getDouble(), pose.getDouble(), pose.getDouble()});
                    } else if (SimAutoLog.LEG_KEY.equals(key)) {
                        readback.legs.add(new String(payload, StandardCharsets.UTF_8));
                    }
                } else {
                    fail("Unknown record type " + record + " at byte " + (buffer.position() - 1));
                }
            }
            return readback;
        }
    }
}
