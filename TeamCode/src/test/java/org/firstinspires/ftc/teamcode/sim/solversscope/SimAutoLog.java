package org.firstinspires.ftc.teamcode.sim.solversscope;

import com.pedropathing.math.Pose;

import java.io.Closeable;
import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;

/**
 * One auto run as a PsiKit .rlog SolversScope can open, via
 * {@link RlogWriter}. Test-only: the simAuto slice logs from the
 * JUnit rig, never from production code.
 *
 * <p>The keys are SolversScope's sim contract (setup.md part 5A,
 * src/hub/simLayout.ts, src/hub/autoShotExtract.ts):
 *
 * <ul>
 *   <li>{@code RealOutputs/Field/Robot} -- Pose2d struct, meters, FTC
 *       frame. This one key is what makes SolversScope treat the log
 *       as a robot-code sim run: it applies the sim layout (3D + 2D
 *       field with the robot) and plays from START. It carries the
 *       TRUE pose (the rig's simulated localizer), which is what
 *       23511's sim logs there.</li>
 *   <li>{@code RealOutputs/Auto/leg} -- string, "INIT" then "START".
 *       SolversScope plays from the first START.</li>
 * </ul>
 *
 * <p>Struct schemas are written as PsiKit writes them, as raw fields
 * under {@code /.schema/struct:&lt;Type&gt;} with type "structschema",
 * before the first pose value. IO failures surface as
 * {@link UncheckedIOException} so the log can be sampled from a
 * test's beforeTick callback, which cannot throw checked exceptions.
 */
public final class SimAutoLog implements Closeable {
    public static final String ROBOT_KEY = "RealOutputs/Field/Robot";
    public static final String LEG_KEY = "RealOutputs/Auto/leg";

    private static final String POSE_SCHEMA = "Translation2d translation;Rotation2d rotation";
    private static final String TRANSLATION_SCHEMA = "double x;double y";
    private static final String ROTATION_SCHEMA = "double value";

    private final RlogWriter writer;
    private final File file;
    private String lastLeg;
    private boolean schemasWritten;
    private boolean closed;

    public SimAutoLog(File file) {
        this.file = file;
        try {
            writer = new RlogWriter(file);
        } catch (IOException e) {
            throw new UncheckedIOException("Could not open sim log " + file, e);
        }
    }

    /** Starts a cycle at the given timestamp (seconds, must increase). */
    public void cycle(double timeSec) {
        try {
            writer.cycle(timeSec);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    /** Logs the true robot pose (Pedro frame, inches, radians). */
    public void robotPose(Pose pedroPose) {
        try {
            ensureSchemas();
            PedroToFtc.FtcPose pose = PedroToFtc.convert(pedroPose);
            writer.putPose2d(ROBOT_KEY, pose.xMeters, pose.yMeters, pose.headingRadians);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    /** Logs the auto leg; only written when it changes. */
    public void leg(String leg) {
        if (leg.equals(lastLeg)) {
            return;
        }
        lastLeg = leg;
        try {
            writer.putString(LEG_KEY, leg);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    public File file() {
        return file;
    }

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        try {
            writer.close();
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    private void ensureSchemas() throws IOException {
        if (schemasWritten) {
            return;
        }
        schemasWritten = true;
        writer.putRaw("/.schema/struct:Pose2d", "structschema",
                POSE_SCHEMA.getBytes(StandardCharsets.UTF_8));
        writer.putRaw("/.schema/struct:Translation2d", "structschema",
                TRANSLATION_SCHEMA.getBytes(StandardCharsets.UTF_8));
        writer.putRaw("/.schema/struct:Rotation2d", "structschema",
                ROTATION_SCHEMA.getBytes(StandardCharsets.UTF_8));
    }

    /**
     * Where a simAuto run writes, mirroring 23511's layout:
     * {@code &lt;repo&gt;/TeamCode/build/sim/&lt;auto&gt;.rlog}. The repo
     * root is found by walking up from the working directory for a
     * folder containing {@code TeamCode/src/main}; the directory can
     * be overridden with the {@code solversscope.sim.logDir} system
     * property. Falls back to the JVM temp dir when no repo is found
     * (so the test still produces a file instead of failing on path).
     */
    public static File resolveOutputFile(String autoName) {
        String override = System.getProperty("solversscope.sim.logDir");
        if (override != null && !override.isEmpty()) {
            return new File(override, autoName + ".rlog");
        }
        File dir = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (dir != null) {
            if (new File(dir, "TeamCode/src/main").isDirectory()) {
                return new File(dir, "TeamCode/build/sim/" + autoName + ".rlog");
            }
            dir = dir.getParentFile();
        }
        return new File(System.getProperty("java.io.tmpdir"), "sim/" + autoName + ".rlog");
    }
}
